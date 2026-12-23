// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "isaacsim/viewports/visualizers/CommandLedger.hpp"

#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace isaacsim
{
namespace viewports
{
namespace visualizers
{
namespace
{
constexpr size_t g_kMaxCommandIdBytes = 128;
}
class CommandReceipt::State
{
public:
    mutable std::mutex lock;
    mutable std::condition_variable changed;
    manager::Metadata outcome{ { "state", "pending" } };
};
CommandReceipt::CommandReceipt() : m_state(std::make_unique<State>())
{
}
CommandReceipt::~CommandReceipt() = default;
void CommandReceipt::resolve(manager::Metadata result)
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    if (m_state->outcome.at("state") != "pending")
    {
        throw std::logic_error("Command receipt is already complete");
    }
    m_state->outcome = { { "state", "applied" }, { "result", std::move(result) } };
    m_state->changed.notify_all();
}
void CommandReceipt::reject(std::string error)
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    if (m_state->outcome.at("state") != "pending")
    {
        throw std::logic_error("Command receipt is already complete");
    }
    m_state->outcome = { { "state", "failed" }, { "error", std::move(error) } };
    m_state->changed.notify_all();
}
manager::Metadata CommandReceipt::status() const
{
    std::lock_guard<std::mutex> guard(m_state->lock);
    return m_state->outcome;
}
bool CommandReceipt::wait(std::chrono::milliseconds timeout) const
{
    std::unique_lock<std::mutex> guard(m_state->lock);
    return m_state->changed.wait_for(guard, timeout, [&] { return m_state->outcome.at("state") != "pending"; });
}
class CommandLedger::State
{
public:
    struct Entry
    {
        std::string id, signature;
        std::shared_ptr<CommandReceipt> receipt;
    };
    size_t capacity;
    mutable std::mutex lock;
    std::list<Entry> entries;
};
CommandLedger::CommandLedger(size_t capacity) : m_state(std::make_unique<State>())
{
    if (!capacity)
    {
        throw std::invalid_argument("Command capacity must be at least 1, got 0");
    }
    m_state->capacity = capacity;
}
CommandLedger::~CommandLedger() = default;
CommandReservation CommandLedger::reserve(const std::string& id, const std::string& signature)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.viewports.visualizers");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CommandLedger.reserve");

    if (id.empty() || id.size() > g_kMaxCommandIdBytes)
    {
        throw std::invalid_argument("Command identifiers must have 1 to " + std::to_string(g_kMaxCommandIdBytes) +
                                    " bytes, got " + std::to_string(id.size()));
    }
    std::lock_guard<std::mutex> guard(m_state->lock);
    for (const auto& entry : m_state->entries)
    {
        if (entry.id != id)
        {
            continue;
        }
        if (entry.signature != signature)
        {
            throw std::invalid_argument("Command identifier '" + id + "' was already used with different arguments");
        }
        return { entry.receipt, false, std::nullopt };
    }
    std::optional<std::string> evicted;
    if (m_state->entries.size() >= m_state->capacity)
    {
        auto completed =
            std::find_if(m_state->entries.begin(), m_state->entries.end(),
                         [](const State::Entry& entry) { return entry.receipt->status().at("state") != "pending"; });
        if (completed == m_state->entries.end())
        {
            throw std::invalid_argument("Too many pending scene commands: all " + std::to_string(m_state->capacity) +
                                        " retained commands are pending");
        }
        evicted = std::move(completed->id);
        m_state->entries.erase(completed);
    }
    auto receipt = std::make_shared<CommandReceipt>();
    m_state->entries.push_back({ id, signature, receipt });
    return { std::move(receipt), true, std::move(evicted) };
}
manager::Metadata CommandLedger::status(const std::string& id) const
{
    std::shared_ptr<CommandReceipt> receipt;
    {
        std::lock_guard<std::mutex> guard(m_state->lock);
        for (const auto& entry : m_state->entries)
        {
            if (entry.id == id)
            {
                receipt = entry.receipt;
                break;
            }
        }
    }
    return receipt ? receipt->status() : manager::Metadata{ { "state", "unknown" } };
}

}
}
}
