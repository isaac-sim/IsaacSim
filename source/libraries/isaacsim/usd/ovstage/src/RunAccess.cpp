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

#include "isaacsim/usd/ovstage/RunAccess.hpp"

#include "details/UsdHelpers.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{

namespace interfaces = isaacsim::common::interfaces;

namespace
{

/** @brief One activation the calling thread is in. */
struct Activation
{
    int64_t stageId;
    const void* owner;
    ActivationKind kind;
    /** @brief Set for a mark that lasts until the token expires, at most. */
    std::optional<std::weak_ptr<const void>> token;
    /** @brief The ActivationScope that added the mark, or zero for markActivation(). */
    uint64_t scope;
};

/** @brief Activations of the calling thread, innermost last. Defined here, so every library shares one per thread. */
thread_local std::vector<Activation> g_activations;

/**
 * @brief Identifier of the last ActivationScope made, unique in the process so a scope released on another thread
 * than its own removes nothing there; zero is markActivation()'s.
 */
std::atomic<uint64_t> g_lastScope{ 0 };

std::atomic<BlockingWaitHook> g_blockingWaitHook{ nullptr };

/** @brief Drops marks whose activation has ended. */
void pruneEnded()
{
    g_activations.erase(
        std::remove_if(g_activations.begin(), g_activations.end(),
                       [](const Activation& activation) { return activation.token && activation.token->expired(); }),
        g_activations.end());
}

template <class Matches>
std::optional<ActivationKind> findInnermost(const Matches& matches) noexcept
{
    pruneEnded();
    for (auto it = g_activations.rbegin(); it != g_activations.rend(); ++it)
    {
        if (matches(*it))
        {
            return it->kind;
        }
    }
    return std::nullopt;
}

} // namespace

ActivationScope::ActivationScope(int64_t stageId, const void* owner, ActivationKind kind) : m_id(++g_lastScope)
{
    g_activations.push_back({ stageId, owner, kind, std::nullopt, m_id });
}

ActivationScope::~ActivationScope()
{
    const auto found = std::find_if(g_activations.begin(), g_activations.end(),
                                    [&](const Activation& activation) { return activation.scope == m_id; });
    if (found != g_activations.end())
    {
        g_activations.erase(found);
    }
}

void markActivation(int64_t stageId, const void* owner, std::weak_ptr<const void> token)
{
    // Scopes keep their marks: only an earlier markActivation() of the owner, or an ended one, is replaced.
    g_activations.erase(
        std::remove_if(g_activations.begin(), g_activations.end(),
                       [&](const Activation& activation)
                       { return activation.scope == 0 && (activation.token->expired() || activation.owner == owner); }),
        g_activations.end());
    g_activations.push_back({ stageId, owner, ActivationKind::eShared, std::move(token), 0 });
}

std::optional<ActivationKind> findActivationOf(const void* owner) noexcept
{
    if (owner == nullptr)
    {
        return std::nullopt;
    }
    return findInnermost([&](const Activation& activation) { return activation.owner == owner; });
}

RunAccessLookup lookupRunAccess(int64_t stageId)
{
    if (stageId < 0)
    {
        return {};
    }
    auto [access, owner, publication] = details::getRunAccessAndOwner(stageId);
    RunAccessLookup lookup{ std::move(access), std::nullopt, publication };
    if (owner != nullptr)
    {
        lookup.activation = findInnermost([&](const Activation& activation)
                                          { return activation.stageId == stageId && activation.owner == owner; });
    }
    return lookup;
}

bool exchangeBlockingWaitHook(BlockingWaitHook expected, BlockingWaitHook hook) noexcept
{
    return g_blockingWaitHook.compare_exchange_strong(expected, hook);
}

void runBlockingWait(void* state, void (*wait)(void* state))
{
    if (const auto hook = g_blockingWaitHook.load())
    {
        hook(state, wait);
        return;
    }
    wait(state);
}

RunAccessRegistration::RunAccessRegistration(int64_t stageId, uint64_t token) noexcept
    : m_stageId(stageId), m_token(token)
{
}

RunAccessRegistration::~RunAccessRegistration()
{
    reset();
}

RunAccessRegistration::RunAccessRegistration(RunAccessRegistration&& other) noexcept
    : m_stageId(other.m_stageId), m_token(std::exchange(other.m_token, 0))
{
}

RunAccessRegistration& RunAccessRegistration::operator=(RunAccessRegistration&& other) noexcept
{
    if (this != &other)
    {
        reset();
        m_stageId = other.m_stageId;
        m_token = std::exchange(other.m_token, 0);
    }
    return *this;
}

void RunAccessRegistration::reset() noexcept
{
    if (m_token != 0)
    {
        details::unregisterRunAccess(m_stageId, std::exchange(m_token, 0));
    }
}

interfaces::Result<RunAccessRegistration> registerRunAccess(const WorldState& owner,
                                                            std::shared_ptr<IRunAccess> access,
                                                            const void* activationOwner,
                                                            RunPublication publication)
{
    if (!access)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The run access must not be null", {} });
    }
    const int64_t stageId = owner.getStageId();
    auto token = details::registerRunAccess(stageId, &owner, std::move(access), activationOwner, publication);
    if (!token)
    {
        return interfaces::Unexpected(std::move(token.getError()));
    }
    return RunAccessRegistration(stageId, token.getValue());
}


namespace
{

using TimeMapping = std::vector<RunTimeSegment>;

interfaces::Unexpected failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/** @brief The simulation time at which @p ordinal was published: zero for the initial world or without a mapping. */
interfaces::Timestamp publicationTime(const TimeMapping* mapping, uint64_t ordinal)
{
    const auto point = mapping ? getRunTimePoint(*mapping, static_cast<int64_t>(ordinal)) : std::nullopt;
    return point ? point->time : 0;
}

} // namespace

interfaces::Result<void> checkTimeMapping(const std::vector<RunTimeSegment>& mapping)
{
    const auto invalid = [](const std::string& message) -> interfaces::Result<void>
    { return failure(interfaces::StatusCode::eInvalidArgument, "Invalid time mapping: " + message); };
    if (mapping.empty())
    {
        return invalid("it has no segment");
    }
    if (mapping.front().firstTime != 0)
    {
        return invalid("its first segment does not start at time zero");
    }
    // The first segment is the run's `/__sp` mapping, whose first cycle must fit.
    if (!interfaces::details::progression::TimeMapping{ mapping.front().firstOrdinal, mapping.front().roleCount }.isValid())
    {
        return invalid("its first segment is not a valid progression mapping");
    }
    for (size_t index = 0; index < mapping.size(); ++index)
    {
        const auto& segment = mapping[index];
        if (segment.roleCount == 0)
        {
            return invalid("segment " + std::to_string(index) + " has no position");
        }
        if (index == 0)
        {
            continue;
        }
        const auto& previous = mapping[index - 1];
        if (segment.firstTime <= previous.firstTime)
        {
            return invalid("segment " + std::to_string(index) + " does not start after the one before it");
        }
        // Where the segment before it puts position zero at the segment's first time.
        if (getSegmentOrdinal(previous, { segment.firstTime, 0 }) != segment.firstOrdinal)
        {
            return invalid("segment " + std::to_string(index) +
                           " does not start at the ordinal that the segment before it reaches");
        }
    }
    return {};
}

interfaces::Result<void> RunAccessRegistration::recordTimeMapping(std::shared_ptr<const std::vector<RunTimeSegment>> mapping)
{
    if (!mapping)
    {
        return failure(interfaces::StatusCode::eInvalidArgument, "Invalid time mapping: it is null");
    }
    if (auto checked = checkTimeMapping(*mapping); !checked)
    {
        return checked;
    }
    if (m_token == 0 || !details::recordTimeMapping(m_stageId, m_token, std::move(mapping)))
    {
        return failure(interfaces::StatusCode::ePreconditionFailed, "The run access is no longer registered");
    }
    return {};
}

namespace
{

/**
 * @brief Serves the progression values of `/__sp` from the recorded mapping.
 * @return No value for a read that does not touch `/__sp`; otherwise the time-zero ordinal or the role count, an
 * absence for another `/__sp` read, or StatusCode::eOutOfRange before a mapping is recorded.
 */
std::optional<interfaces::Result<interfaces::Values>> serveProgression(const details::PublishedRecord& record,
                                                                       const interfaces::Query& paths,
                                                                       std::string_view attribute)
{
    namespace progression = interfaces::details::progression;
    if (!progression::selectsReservedPrim(paths))
    {
        return std::nullopt;
    }
    const auto* list = interfaces::details::QueryAccess::pathList(paths);
    const auto schema = progression::findAttributeSchema(attribute);
    if (list->size() != 1 || list->front() != progression::g_kRootPrimPath || !schema ||
        (schema->attribute != progression::Attribute::eTimeZeroOrdinal &&
         schema->attribute != progression::Attribute::eRoleCount))
    {
        // The other progression values are not published: the path-list read finds them absent.
        const auto& first = list->front();
        return interfaces::Result<interfaces::Values>(interfaces::Unexpected(interfaces::details::makeAbsent(
            first,
            progression::isReservedPrimPath(first) ? interfaces::details::Absence::eAttribute :
                                                     interfaces::details::Absence::ePrim,
            "Only '__sp:timeZeroOrdinal' and '__sp:roleCount' of '/__sp' can be read")));
    }
    const auto mapping = std::atomic_load(&record.timeMapping);
    if (!mapping)
    {
        return interfaces::Result<interfaces::Values>(failure(
            interfaces::StatusCode::eOutOfRange, "The simulation fixes its time-to-ordinal mapping at its first start"));
    }
    const auto& first = mapping->front();
    const int64_t value = schema->attribute == progression::Attribute::eTimeZeroOrdinal ?
                              first.firstOrdinal :
                              static_cast<int64_t>(first.roleCount);
    return interfaces::Result<interfaces::Values>(interfaces::Values(common::array::Array(std::vector<int64_t>{ value })));
}

/**
 * @brief The stage's structure watermark, loaded after the caller read the write floor.
 * @details A tracked writer raises it before its native write (details::raiseStructureWatermark()), so a load that
 * finds it at or below that floor found no such write raised earlier still unsealed.
 */
uint64_t loadStructureWatermark(const details::PublishedRecord& record)
{
    return record.buffers ? record.buffers->structureWatermark.load(std::memory_order_relaxed) :
                            std::numeric_limits<uint64_t>::max();
}

/** @brief The refusal of a read of a stage whose simulation publishes elsewhere. */
interfaces::Unexpected publishedElsewhere()
{
    return failure(interfaces::StatusCode::ePreconditionFailed,
                   "The stage's simulation publishes its data elsewhere, such as a joined participant's host; this "
                   "stage answers only untimed reads of its structure. Read the data where it is published, such as "
                   "through a RemoteContext");
}

/**
 * @brief Calls @p read with the world state that the stage's simulation publishes through, its recorded time mapping
 * and the ordinal to read at, keeping the registration from ending meanwhile.
 * @param[in] record The stage's record, or null without a simulation.
 * @param[in] stageId Stage identifier, which the refusal without a simulation names.
 * @param[in] time Simulation time to read the state after, or no value for the latest published state.
 * @param[in] structureRead Whether the read is an untimed read of structural attributes without publication times,
 * which a stage whose simulation publishes elsewhere answers.
 * @param[in] read Takes (const WorldState&, const TimeMapping*, uint64_t ordinal, uint64_t floor), where @p floor is
 * the write floor read to choose the ordinal, and returns the result.
 */
template <class Value, class Read>
interfaces::Result<Value> withPublishedState(const std::shared_ptr<details::PublishedRecord>& record,
                                             int64_t stageId,
                                             std::optional<interfaces::Timestamp> time,
                                             bool structureRead,
                                             const Read& read)
{
    if (!record)
    {
        return failure(interfaces::StatusCode::ePreconditionFailed,
                       "No simulation is registered for stage " + std::to_string(stageId));
    }
    const bool elsewhere = record->publication == RunPublication::eElsewhere;
    if (elsewhere && !structureRead)
    {
        return publishedElsewhere();
    }
    // The native participant holds the stage's exclusive use during its call, and may be writing it. A copy whose
    // simulation publishes elsewhere answers its structure, which is not versioned, on any thread.
    if (!elsewhere && findActivationOf(record->activationOwner) == ActivationKind::eExclusive)
    {
        return failure(interfaces::StatusCode::ePreconditionFailed,
                       "A native participant cannot read published data during its native call");
    }
    std::shared_lock<std::shared_mutex> lock(record->mutex);
    if (!record->owner)
    {
        return elsewhere ? publishedElsewhere() :
                           failure(interfaces::StatusCode::ePreconditionFailed, "The simulation is closed");
    }
    auto floor = record->owner->getWriteFloor();
    if (!floor)
    {
        return interfaces::Unexpected(std::move(floor.getError()));
    }
    // Loaded after the floor: a mapping recorded meanwhile only adds segments past it.
    const auto mapping = elsewhere ? nullptr : std::atomic_load(&record->timeMapping);
    uint64_t ordinal = floor.getValue();
    if (time)
    {
        if (!mapping)
        {
            return failure(interfaces::StatusCode::eOutOfRange, "No simulation time has been sealed");
        }
        const auto end = getRunCycleEnd(*mapping, *time);
        if (!end || static_cast<uint64_t>(*end) > ordinal)
        {
            return failure(interfaces::StatusCode::eOutOfRange, "Read time is beyond sealed progress");
        }
        ordinal = static_cast<uint64_t>(*end);
    }
    return read(*record->owner, mapping.get(), ordinal, floor.getValue());
}

/**
 * @brief readPublished() with the stage's record already looked up, reporting in @p state, when not null, the
 * published state the read was made at, and answering from @p kept, when set, as details::readPublished() does.
 */
interfaces::Result<interfaces::Values> readPublishedWith(
    const std::shared_ptr<details::PublishedRecord>& record,
    int64_t stageId,
    const interfaces::Query& paths,
    std::string_view attribute,
    std::optional<interfaces::Timestamp> time,
    std::vector<interfaces::Timestamp>* timestamps,
    std::optional<details::PublishedState>* state = nullptr,
    const std::function<std::optional<interfaces::Values>(const details::PublishedState&)>* kept = nullptr)
{
    if (record && record->publication == RunPublication::eStage)
    {
        if (auto progression = serveProgression(*record, paths, attribute))
        {
            if (*progression && timestamps)
            {
                // Fixed with the initial world, before time zero.
                *timestamps = { 0 };
            }
            return std::move(*progression);
        }
    }
    const bool structureRead = !time && !timestamps && interfaces::details::isStructuralAttribute(attribute);
    return withPublishedState<interfaces::Values>(
        record, stageId, time, structureRead,
        [&](const WorldState& world, const TimeMapping* mapping, uint64_t ordinal,
            uint64_t floor) -> interfaces::Result<interfaces::Values>
        {
            if (state)
            {
                *state = details::PublishedState{ ordinal, floor, loadStructureWatermark(*record) };
                if (kept && *kept)
                {
                    if (auto values = (*kept)(**state))
                    {
                        return std::move(*values);
                    }
                }
            }
            if (!timestamps)
            {
                return world.read(paths, attribute, ordinal);
            }
            std::vector<uint64_t> ordinals;
            auto values = world.read(paths, attribute, ordinal, &ordinals);
            if (!values)
            {
                return values;
            }
            timestamps->clear();
            timestamps->reserve(ordinals.size());
            for (const auto published : ordinals)
            {
                timestamps->push_back(publicationTime(mapping, published));
            }
            return values;
        });
}

} // namespace

interfaces::Result<interfaces::Values> readPublished(int64_t stageId,
                                                     const interfaces::Query& paths,
                                                     std::string_view attribute,
                                                     std::optional<interfaces::Timestamp> time,
                                                     std::vector<interfaces::Timestamp>* timestamps)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "readPublished");
    return readPublishedWith(details::getPublishedRecord(stageId), stageId, paths, attribute, time, timestamps);
}

std::optional<interfaces::Result<interfaces::Values>> readProgression(int64_t stageId,
                                                                      const interfaces::Query& paths,
                                                                      std::string_view attribute,
                                                                      std::optional<interfaces::Timestamp> time)
{
    if (!interfaces::details::progression::selectsReservedPrim(paths))
    {
        return std::nullopt;
    }
    // A copy whose simulation publishes elsewhere keeps no progression values; its caller reads it as without one.
    const auto record = details::getPublishedRecord(stageId);
    if (!record || record->publication != RunPublication::eStage)
    {
        return std::nullopt;
    }
    return readPublishedWith(record, stageId, paths, attribute, time, nullptr);
}

interfaces::Result<interfaces::AttributeTable> readPublishedAttributes(int64_t stageId,
                                                                       const interfaces::Query& paths,
                                                                       const std::vector<std::string>& attributes,
                                                                       std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "readPublishedAttributes");
    // A stage whose simulation publishes elsewhere answers no table.
    return withPublishedState<interfaces::AttributeTable>(
        details::getPublishedRecord(stageId), stageId, time, false,
        [&](const WorldState& state, const TimeMapping* mapping, uint64_t ordinal,
            uint64_t /*floor*/) -> interfaces::Result<interfaces::AttributeTable>
        {
            auto table = state.readTable(paths, attributes, ordinal);
            if (table)
            {
                // The time of the state read, from its ordinal: the end of the requested time's cycle, or a floor
                // that can cover output sealed before the simulation records its time.
                table.getValue().time = publicationTime(mapping, ordinal);
            }
            return table;
        });
}

namespace details
{

interfaces::Result<interfaces::Values> readPublished(
    int64_t stageId,
    const interfaces::Query& paths,
    std::string_view attribute,
    std::optional<interfaces::Timestamp> time,
    std::optional<PublishedState>& state,
    const std::function<std::optional<interfaces::Values>(const PublishedState&)>& kept)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "readPublished");
    state.reset();
    const auto record = getPublishedRecord(stageId);
    // A stage whose simulation publishes elsewhere answers structure from its floor, which is not a published state.
    return readPublishedWith(record, stageId, paths, attribute, time, nullptr,
                             record && record->publication == RunPublication::eStage ? &state : nullptr, &kept);
}

interfaces::Result<interfaces::Values> readPublished(int64_t stageId,
                                                     const interfaces::Query& paths,
                                                     std::string_view attribute,
                                                     std::vector<uint64_t>& ordinals,
                                                     uint64_t& stateOrdinal)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.usd.ovstage");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "readPublished");
    return withPublishedState<interfaces::Values>(
        getPublishedRecord(stageId), stageId, std::nullopt, false,
        [&](const WorldState& world, const TimeMapping* /*mapping*/, uint64_t ordinal,
            uint64_t /*floor*/) -> interfaces::Result<interfaces::Values>
        {
            stateOrdinal = ordinal;
            return world.read(paths, attribute, ordinal, &ordinals);
        });
}

namespace
{
/// The owners whose engines compute the physics output names of each stage, under its mutex.
struct PhysicsOutputs
{
    std::mutex mutex;
    std::map<int64_t, std::set<const void*>> owners;
};

/// Never destroyed, so a participant destroyed during static destruction can still release its stage.
PhysicsOutputs& physicsOutputs()
{
    static auto* s_outputs = new PhysicsOutputs();
    return *s_outputs;
}
} // namespace

void setPhysicsOutputs(int64_t stageId, const void* owner, bool attached)
{
    auto& outputs = physicsOutputs();
    std::lock_guard<std::mutex> lock(outputs.mutex);
    if (attached)
    {
        outputs.owners[stageId].insert(owner);
        return;
    }
    const auto found = outputs.owners.find(stageId);
    if (found == outputs.owners.end())
    {
        return;
    }
    found->second.erase(owner);
    if (found->second.empty())
    {
        outputs.owners.erase(found);
    }
}

bool hasPhysicsOutputs(int64_t stageId)
{
    auto& outputs = physicsOutputs();
    std::lock_guard<std::mutex> lock(outputs.mutex);
    return outputs.owners.count(stageId) != 0;
}

} // namespace details

std::shared_ptr<IRunAccess> findRunInput(int64_t stageId)
{
    return details::getRunInput(stageId);
}

uint64_t runInputId(int64_t stageId)
{
    return details::getRunInputId(stageId);
}

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
