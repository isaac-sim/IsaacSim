// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "isaacsim/usd/ovstage/RunCommands.hpp"

#include "details/UsdHelpers.hpp"

#include <isaacsim/usd/ovstage/RunAccess.hpp>

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
namespace details
{

namespace
{

constexpr size_t g_kNone = static_cast<size_t>(-1);

} // namespace

struct RunCommands::Impl
{
    /** @brief A pending command; a superseded one has given up its payload and is skipped at drain. */
    struct Entry
    {
        RunCommand command;
        bool superseded = false;
    };

    mutable std::mutex mutex;
    bool open = true;
    bool bound = false;
    bool everBound = false;
    bool refused = false;
    const void* owner = nullptr;
    uint64_t generation = 0;
    uint64_t simulationId = 0;
    std::string engine;
    std::vector<Entry> pending;
    /** @brief Commands that are not superseded. */
    size_t live = 0;
    /** @brief Index of the latest pending command of each key. */
    std::unordered_map<std::string, size_t> latest;
    /** @brief Index of the latest pending force or barrier, and of the latest pending barrier. */
    size_t lastForce = g_kNone;
    size_t lastBarrier = g_kNone;
    std::vector<RunCommand> retired;
    RunCommandsStatistics statistics;

    /**
     * @brief Drops the superseded entries once they outnumber the live ones, keeping the order. Caller holds the mutex.
     * @details The latest entry of each key, the last force and the last barrier are live, so their indices move.
     */
    void compact()
    {
        if (pending.size() < 2 * live + 32)
        {
            return;
        }
        std::vector<size_t> moved(pending.size(), g_kNone);
        size_t kept = 0;
        for (size_t index = 0; index < pending.size(); ++index)
        {
            if (!pending[index].superseded)
            {
                if (kept != index)
                {
                    pending[kept] = std::move(pending[index]);
                }
                moved[index] = kept++;
            }
        }
        pending.erase(pending.begin() + static_cast<std::ptrdiff_t>(kept), pending.end());
        for (auto& entry : latest)
        {
            entry.second = moved[entry.second];
        }
        lastForce = lastForce == g_kNone ? g_kNone : moved[lastForce];
        lastBarrier = lastBarrier == g_kNone ? g_kNone : moved[lastBarrier];
    }

    /** @brief Moves the live pending commands out and empties the journal. Caller holds the mutex. */
    std::vector<RunCommand> takePending()
    {
        std::vector<RunCommand> taken;
        taken.reserve(live);
        for (auto& entry : pending)
        {
            if (!entry.superseded)
            {
                taken.push_back(std::move(entry.command));
            }
        }
        pending.clear();
        latest.clear();
        live = 0;
        lastForce = lastBarrier = g_kNone;
        return taken;
    }
};

RunCommands::RunCommands() : m_impl(std::make_unique<Impl>())
{
}

RunCommands::~RunCommands() = default;

RunCommandsBinding RunCommands::binding() const
{
    std::lock_guard lock(m_impl->mutex);
    return { m_impl->open, m_impl->bound, m_impl->refused, m_impl->generation, m_impl->simulationId, m_impl->engine };
}

RunCommandAppend RunCommands::tryAppend(RunCommand& command, uint64_t generation, std::shared_ptr<void>& released)
{
    auto& impl = *m_impl;
    std::lock_guard lock(impl.mutex);
    if (!impl.open)
    {
        return RunCommandAppend::eClosed;
    }
    if (!impl.bound)
    {
        return RunCommandAppend::eUnbound;
    }
    if (generation != impl.generation)
    {
        return RunCommandAppend::eStale;
    }
    ++impl.statistics.filed;
    command.generation = generation;
    if (!command.key.empty())
    {
        if (const auto found = impl.latest.find(command.key);
            found != impl.latest.end() &&
            (!command.sameKey || command.sameKey(impl.pending[found->second].command.payload.get())))
        {
            const size_t index = found->second;
            auto& entry = impl.pending[index];
            // A barrier in between changed how the engine takes the writes after it, and a force in between used the
            // state at its point, so a pending state command stays; a pending force is read by nothing filed after it.
            const auto after = [index](size_t last) { return last != g_kNone && last > index; };
            if (!after(impl.lastBarrier) && (entry.command.force || !after(impl.lastForce)))
            {
                // The new command moves to the end, so commands filed in between, such as an alias of the same field,
                // keep the order of the live sequence.
                released = std::move(entry.command.payload);
                entry.superseded = true;
                --impl.live;
                ++impl.statistics.coalesced;
            }
        }
    }
    impl.compact();
    const size_t index = impl.pending.size();
    if (!command.key.empty())
    {
        impl.latest.insert_or_assign(command.key, index);
    }
    if (command.force || command.barrier)
    {
        impl.lastForce = index;
    }
    if (command.barrier)
    {
        impl.lastBarrier = index;
    }
    impl.pending.push_back({ std::move(command), false });
    ++impl.live;
    return RunCommandAppend::eAppended;
}

bool RunCommands::bind(const void* owner, uint64_t generation, uint64_t simulationId, std::string engine)
{
    auto& impl = *m_impl;
    std::lock_guard lock(impl.mutex);
    if (impl.bound)
    {
        return false;
    }
    if (!impl.open || impl.everBound)
    {
        impl.refused = impl.open;
        return false;
    }
    impl.bound = impl.everBound = true;
    impl.owner = owner;
    impl.generation = generation;
    impl.simulationId = simulationId;
    impl.engine = std::move(engine);
    return true;
}

void RunCommands::refuseBinding()
{
    std::lock_guard lock(m_impl->mutex);
    if (!m_impl->bound)
    {
        m_impl->refused = true;
    }
}

std::vector<RunCommand> RunCommands::drain(const void* owner)
{
    auto& impl = *m_impl;
    std::lock_guard lock(impl.mutex);
    if (!impl.bound || impl.owner != owner || impl.live == 0)
    {
        return {};
    }
    return impl.takePending();
}

void RunCommands::recordApplied(uint64_t applied, uint64_t stale)
{
    std::lock_guard lock(m_impl->mutex);
    m_impl->statistics.applied += applied;
    m_impl->statistics.droppedAtDetach += stale;
}

bool RunCommands::recordFailure(const std::string& name, int code, bool possiblyPartial)
{
    std::lock_guard lock(m_impl->mutex);
    auto& statistics = m_impl->statistics;
    ++statistics.failed;
    if (possiblyPartial)
    {
        ++statistics.failedPossiblyPartial;
    }
    return ++statistics.failures[{ name, code }] == 1;
}

void RunCommands::close()
{
    auto& impl = *m_impl;
    std::lock_guard lock(impl.mutex);
    if (!impl.open)
    {
        return;
    }
    impl.open = false;
    impl.statistics.droppedAtRunEnd += impl.live;
    auto taken = impl.takePending();
    impl.retired.insert(impl.retired.end(), std::make_move_iterator(taken.begin()), std::make_move_iterator(taken.end()));
}

std::vector<RunCommand> RunCommands::detach(const void* owner)
{
    auto& impl = *m_impl;
    std::lock_guard lock(impl.mutex);
    if (!impl.bound || impl.owner != owner)
    {
        return {};
    }
    impl.bound = false;
    impl.owner = nullptr;
    impl.statistics.droppedAtDetach += impl.live;
    return impl.takePending();
}

std::vector<RunCommand> RunCommands::releaseRetired()
{
    std::lock_guard lock(m_impl->mutex);
    return std::exchange(m_impl->retired, {});
}

RunCommandsStatistics RunCommands::statistics() const
{
    std::lock_guard lock(m_impl->mutex);
    auto statistics = m_impl->statistics;
    statistics.pending = m_impl->live;
    return statistics;
}

size_t RunCommands::heldEntries() const
{
    std::lock_guard lock(m_impl->mutex);
    return m_impl->pending.size();
}

std::shared_ptr<RunCommands> findRunCommands(int64_t stageId)
{
    const auto access = std::get<0>(getRunAccessAndOwner(stageId));
    return access ? access->runCommands() : nullptr;
}

} // namespace details
} // namespace ovstage
} // namespace usd
} // namespace isaacsim
