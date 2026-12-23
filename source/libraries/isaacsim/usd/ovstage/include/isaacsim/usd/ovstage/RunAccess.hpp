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

#pragma once
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/Export.h>

#include <algorithm>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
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

class WorldState;

/**
 * @brief Keeps a simulation from interfering with code that uses its stage outside it, until destroyed.
 * @details A lease taken with IRunAccess::acquire() excludes the simulation's publication. Taken while nothing runs, it
 * also holds off the start of a run, so the caller may use the stage and its engine as if no simulation existed; taken
 * during a run (isRunning()), the engine may step between the caller's calls, so only the data the simulation published
 * is consistent. One taken with IRunAccess::enterActivation() counts a call made inside an activation, so the
 * simulation's close() waits for it.
 */
class RunLease
{
public:
    /**
     * @brief Creates a lease.
     * @param[in] hold Whatever keeps the lease's effect; released when the last copy of the lease is destroyed.
     * @param[in] running True if a run was in progress when the lease was taken.
     */
    RunLease(std::shared_ptr<void> hold, bool running) noexcept : m_hold(std::move(hold)), m_running(running)
    {
    }

    /**
     * @brief Reports whether a run was in progress when the lease was taken.
     * @details A run is in progress from its start until it is paused, stopped or failed. A simulation reports a pause
     * only once no activation is open, so a run that is pausing is still in progress.
     * @return True for a lease that IRunAccess::acquire() took during a run: the engine may be stepping between the
     * caller's calls. False for one taken while nothing runs, which holds off the start of a run, and for one that
     * IRunAccess::enterActivation() took, as the activation excludes the simulation's step.
     */
    bool isRunning() const noexcept
    {
        return m_running;
    }

private:
    std::shared_ptr<void> m_hold;
    bool m_running;
};

/// @cond INTERNAL
namespace details
{
class RunCommands;
} // namespace details
/// @endcond

/**
 * @brief Access to the simulation that runs over a stage, for code that uses the stage outside that simulation.
 * @details A simulation registers one with registerRunAccess() until it is closed; lookupRunAccess() returns it in any
 * state. While the WorldState that registered it holds the stage's exclusive use, findRunInput() returns it as well, so
 * writers of attribute values, such as a USD context over the stage, hand their writes to the run instead of authoring
 * the stage. A context takes its lease, or enters an activation through it, for each call it makes over the stage.
 *
 * Its calls may wait for a publication in progress through runBlockingWait(), so the caller must hold no lock that a
 * thread holding the Python interpreter lock may wait for, such as a lock of its own that another thread takes while
 * holding the interpreter lock. An implementation that waits first copies the values it is given, since the hook may
 * let another Python thread change a Python-owned buffer meanwhile. Client prim methods, whose array arguments are
 * used in place across such waits, are a documented exception (see the isaacsim.client.prims documentation).
 */
class IRunAccess
{
public:
    virtual ~IRunAccess() = default;

    /**
     * @brief Takes an attribute write as input to the run.
     * @details It may be called from any thread, outside the stage registry's lock, so it may call into the running
     * simulation.
     * @param[in] paths Prims to write, as an explicit path list.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Simulation time at which the run takes the write, or no value for its next input. The time is
     * the library's choice, such as a context's time-zero input: a caller outside a participant has no participant
     * identity and must not pass one; it writes through a context, which refuses a time.
     * @return The outcome of queuing the write, such as StatusCode::eInvalidArgument for a local simulation's reserved
     * prims and attributes and for structural (`usd-`) names, which are read-only, or StatusCode::ePreconditionFailed
     * from an access that takes no writes.
     */
    virtual common::interfaces::Result<void> writeInput(const common::interfaces::Query& paths,
                                                        std::string_view attribute,
                                                        const common::interfaces::Values& values,
                                                        std::optional<common::interfaces::Timestamp> time) = 0;

    /**
     * @brief Takes several attribute writes as one input to the run, all or none.
     * @details As writeInput(): nothing is queued unless every write is.
     * @param[in] writes Writes, each with an explicit path list.
     * @param[in] time Simulation time at which the run takes the writes, or no value for its next input; as for
     * writeInput(), a caller outside a participant must not pass one.
     * @return The outcome of queuing the writes, as writeInput() reports it for any of them.
     */
    virtual common::interfaces::Result<void> writeInputBatch(const std::vector<common::interfaces::AttributeWrite>& writes,
                                                             std::optional<common::interfaces::Timestamp> time) = 0;

    /**
     * @brief Excludes the simulation's publication for the life of the returned lease, and, while nothing runs, the
     * start of a run.
     * @details Waits for a publication in progress, a start in progress and a close() in progress through
     * runBlockingWait(). On a thread that holds no other lease of the simulation it also waits for a publication that
     * is waiting for the leases held, such as a native participant's step, so that callers taking leases back to back
     * cannot hold the simulation off; a thread that already holds one does not, as that publication waits for its
     * lease. A lease counts for the thread that took it: one handed to another thread does not exempt that thread,
     * whose call then waits for a publication that waits for the lease. Release a lease on the thread that took it,
     * before that thread exits, as a later thread may reuse its identifier. Two threads that each hold a lease of one
     * simulation and then ask for one of another can therefore deadlock once both simulations have a waiting
     * publication. It never waits for an activation. The caller must release the lease before it waits for the
     * simulation in any other way, such as for a start, a pause or close(). An access that cannot hold off its
     * simulation, such as that of a joined participant's local copy of the host's stage, returns a lease that excludes
     * nothing.
     * @return The lease, which reports no run in progress (RunLease::isRunning()) when a run in progress when the call
     * came paused or ended before it was granted; StatusCode::ePreconditionFailed once the simulation is closed, or if
     * called on a thread that runs the simulation's native participant, which already excludes everything else.
     */
    virtual common::interfaces::Result<RunLease> acquire() = 0;

    /**
     * @brief Counts a call made inside an activation of the simulation, so that close() waits for it.
     * @details Call it on a thread that lookupRunAccess() reports inside an activation, and hold the returned lease for
     * the whole call. The activation already excludes publication, so the lease only keeps the simulation from closing
     * its participants meanwhile. An access whose simulation does not close participants under its callers returns a
     * lease that holds nothing.
     * @return The lease; StatusCode::ePreconditionFailed once close() has begun. The activation is then ending, so
     * serve the call as for a caller outside it, through acquire().
     */
    virtual common::interfaces::Result<RunLease> enterActivation()
    {
        return RunLease(nullptr, false);
    }

    /// @cond INTERNAL
    /**
     * @brief The command journal of the simulation's run in progress (details::findRunCommands()), from the run's first
     * start; null before it, or for a simulation that takes no engine writes as commands.
     */
    virtual std::shared_ptr<details::RunCommands> runCommands() const
    {
        return nullptr;
    }

    /**
     * @brief Whether a start can still make the simulation's first run: it has neither prepared one nor ended. True for
     * a simulation that does not tell.
     */
    virtual bool beforeFirstStart() const
    {
        return true;
    }
    /// @endcond
};


/**
 * @brief One interval of a run's mapping from simulation time to the ordinals its data is published at.
 * @details From firstTime on, simulation time `t` and pipeline position `p` map to
 * `firstOrdinal + (t - firstTime) * roleCount + p`, until the next segment's firstTime. The first segment starts at
 * time zero, and its firstOrdinal and roleCount are the `__sp:timeZeroOrdinal` and `__sp:roleCount` of the run.
 */
struct RunTimeSegment
{
    /** @brief First simulation time of the segment, in nanoseconds. */
    common::interfaces::Timestamp firstTime;
    /** @brief Ordinal of pipeline position zero at firstTime. */
    int64_t firstOrdinal;
    /** @brief Number of pipeline positions per nanosecond; at least one. */
    uint32_t roleCount;
};

/** @brief A simulation time and a pipeline position at it, which a run's mapping assigns an ordinal. */
struct RunTimePoint
{
    /** @brief Simulation time in nanoseconds. */
    common::interfaces::Timestamp time;
    /** @brief Zero-based pipeline position at time. */
    uint32_t position;
};

/**
 * @brief Checks that segments form a run's mapping from simulation time to ordinals.
 * @details A mapping has at least one segment. The first starts at time zero and is a valid `/__sp` mapping
 * (common::interfaces::details::progression::TimeMapping::isValid()): an ordinal of at least two, so the initial world
 * before it has an ordinal of at least one, and a first cycle that fits a signed 64-bit value. Every segment has at
 * least one position per nanosecond. Each later segment starts at a later time, at the ordinal that the segment before
 * it assigns to position zero at that time, so ordinals keep increasing with time and position.
 * @param[in] mapping Segments to check.
 * @return Success; StatusCode::eInvalidArgument naming the first rule the segments break.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<void> checkTimeMapping(const std::vector<RunTimeSegment>& mapping);

/**
 * @brief Gets the segment of a mapping that governs a time: the last one that starts at or before it.
 * @param[in] mapping A mapping that checkTimeMapping() accepts.
 * @param[in] time Simulation time; not negative.
 * @return The segment.
 */
inline const RunTimeSegment& findRunSegment(const std::vector<RunTimeSegment>& mapping,
                                            common::interfaces::Timestamp time) noexcept
{
    return *std::prev(std::upper_bound(mapping.begin(), mapping.end(), time,
                                       [](common::interfaces::Timestamp value, const RunTimeSegment& segment)
                                       { return value < segment.firstTime; }));
}

/**
 * @brief Maps a simulation time and a pipeline position to their ordinal in one segment of a mapping.
 * @param[in] segment Segment that governs @p point's time.
 * @param[in] point Time, not before the segment's first time, and position.
 * @return The ordinal; no value for a position outside the segment or an ordinal that does not fit a signed 64-bit
 * value.
 */
inline std::optional<int64_t> getSegmentOrdinal(const RunTimeSegment& segment, RunTimePoint point) noexcept
{
    if (point.position >= segment.roleCount)
    {
        return std::nullopt;
    }
    const int64_t position = point.position;
    const int64_t available = std::numeric_limits<int64_t>::max() - segment.firstOrdinal;
    const int64_t elapsed = point.time - segment.firstTime;
    if (position > available || elapsed > (available - position) / segment.roleCount)
    {
        return std::nullopt;
    }
    return segment.firstOrdinal + elapsed * segment.roleCount + position;
}

/**
 * @brief Gets the ordinal of the last position at a simulation time, through which the time's cycle is published.
 * @param[in] mapping A mapping that checkTimeMapping() accepts.
 * @param[in] time Simulation time.
 * @return The ordinal; no value for a negative time or one whose cycle does not fit a signed 64-bit value.
 */
inline std::optional<int64_t> getRunCycleEnd(const std::vector<RunTimeSegment>& mapping,
                                             common::interfaces::Timestamp time) noexcept
{
    if (time < 0)
    {
        return std::nullopt;
    }
    const auto& segment = findRunSegment(mapping, time);
    return getSegmentOrdinal(segment, { time, segment.roleCount - 1 });
}

/**
 * @brief Decodes an ordinal into the simulation time and position the segment that contains it assigns it.
 * @param[in] mapping A mapping that checkTimeMapping() accepts.
 * @param[in] ordinal Ordinal to decode.
 * @return The time and position; no value for an ordinal before the first segment, such as the initial world's.
 */
inline std::optional<RunTimePoint> getRunTimePoint(const std::vector<RunTimeSegment>& mapping, int64_t ordinal) noexcept
{
    if (ordinal < mapping.front().firstOrdinal)
    {
        return std::nullopt;
    }
    const auto& segment = *std::prev(std::upper_bound(mapping.begin(), mapping.end(), ordinal,
                                                      [](int64_t value, const RunTimeSegment& next)
                                                      { return value < next.firstOrdinal; }));
    const auto elapsed = ordinal - segment.firstOrdinal;
    return RunTimePoint{ segment.firstTime + elapsed / segment.roleCount,
                         static_cast<uint32_t>(elapsed % segment.roleCount) };
}

/**
 * @brief Where the simulation registered for a stage publishes its data.
 */
enum class RunPublication
{
    /** @brief Into the stage, through the world state that registered it: readPublished() serves the data. */
    eStage,
    /**
     * @brief Elsewhere, such as a joined participant's host, whose data a RemoteContext reads: the stage is a copy that
     * answers only untimed reads of its structure (the `usd-` attributes).
     */
    eElsewhere,
};

/**
 * @brief Keeps a stage's run access registered until it is destroyed or reset.
 */
class ISAACSIM_USD_OVSTAGE_API RunAccessRegistration
{
public:
    /** @brief Creates a handle that registers nothing. */
    RunAccessRegistration() noexcept = default;
    /** @brief Unregisters the run access, if this handle still holds its registration. */
    ~RunAccessRegistration();
    RunAccessRegistration(const RunAccessRegistration&) = delete;
    RunAccessRegistration& operator=(const RunAccessRegistration&) = delete;
    /** @brief Takes over the registration of @p other, which then registers nothing. */
    RunAccessRegistration(RunAccessRegistration&& other) noexcept;
    /** @brief Unregisters what this handle holds and takes over the registration of @p other. */
    RunAccessRegistration& operator=(RunAccessRegistration&& other) noexcept;

    /**
     * @brief Unregisters the run access now; does nothing if this handle registers nothing.
     * @details The access is released outside the stage registry's lock, so it may own anything its simulation holds.
     */
    void reset() noexcept;

    /**
     * @brief Records the run's mapping from simulation time to ordinals, which readPublished() uses for reads at a
     * time, for publication times and for the progression values of `/__sp`.
     * @details Record it when the run fixes the mapping, at its first start, and each time the mapping grows, before
     * any ordinal that only the new mapping covers is sealed. Until a mapping is recorded, readPublished() reads only
     * the latest published state and reports every publication time as zero.
     * @param[in] mapping The segments, which checkTimeMapping() must accept.
     * @return Success; StatusCode::eInvalidArgument for a null or invalid mapping, which is not recorded;
     * StatusCode::ePreconditionFailed if this handle registers nothing.
     */
    common::interfaces::Result<void> recordTimeMapping(std::shared_ptr<const std::vector<RunTimeSegment>> mapping);

private:
    // The factory is documented as a free function; Doxygen would also list it here, under a label exhale cannot link.
    /// @cond INTERNAL
    friend ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<RunAccessRegistration> registerRunAccess(
        const WorldState& owner,
        std::shared_ptr<IRunAccess> access,
        const void* activationOwner,
        RunPublication publication);
    /// @endcond

    RunAccessRegistration(int64_t stageId, uint64_t token) noexcept;

    int64_t m_stageId = 0;
    uint64_t m_token = 0;
};

/**
 * @brief Registers the access to the simulation that uses @p owner to run over its stage.
 * @details A stage has at most one run access, so a stage has at most one simulation. findRunInput() returns it only
 * while @p owner holds the stage's exclusive use (WorldState::beginExclusiveUse()), so other exclusive users, such as
 * WorldState::publishExclusive(), never route writes to it. The registration ends when the returned handle is reset or
 * destroyed, when @p owner is destroyed, or when the stage is closed.
 * @param[in] owner World state through which the simulation takes the stage's exclusive use.
 * @param[in] access Access to register.
 * @param[in] activationOwner Simulation that marks the threads of its activations over the stage (the owner passed to
 * ActivationScope and markActivation()); lookupRunAccess() ignores marks of any other owner. Null for a simulation
 * whose activations are not marked, which no mark matches.
 * @param[in] publication Where the simulation publishes its data: through @p owner, which readPublished() then reads
 * until the registration ends, or elsewhere.
 * @return A handle that keeps the access registered; StatusCode::eInvalidArgument if @p access is null or the stage
 * is not open; StatusCode::ePreconditionFailed if another simulation already registered a run access for the stage.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<RunAccessRegistration> registerRunAccess(
    const WorldState& owner,
    std::shared_ptr<IRunAccess> access,
    const void* activationOwner,
    RunPublication publication = RunPublication::eStage);

/**
 * @brief Gets the run access that takes a stage's attribute writes while its simulation runs.
 * @param[in] stageId Stage identifier.
 * @return The access, or null if the stage is not open, has no run access, or the world state that registered it does
 * not hold the stage's exclusive use.
 */
ISAACSIM_USD_OVSTAGE_API std::shared_ptr<IRunAccess> findRunInput(int64_t stageId);

/**
 * @brief Identifies the run that findRunInput() currently returns.
 * @details Each exclusive use taken by the world state that registered a run access gets a new id, so a caller can
 * tell one run from the next. USD authoring APIs reject edits while the id stays the same. Ordinal-addressed runtime
 * edits may still change prim membership or hierarchy.
 * @param[in] stageId Stage identifier.
 * @return The id, or zero whenever findRunInput() returns null.
 */
ISAACSIM_USD_OVSTAGE_API uint64_t runInputId(int64_t stageId);

/**
 * @brief Reads one attribute of the data that the simulation registered for a stage published.
 * @details Reads go through the world state that registered the simulation's run access, at its write floor, the
 * latest sealed state, or at the end of the cycle of @p time through the run's recorded time mapping
 * (RunAccessRegistration::recordTimeMapping()). The caller excludes the simulation's publication for the read: it holds
 * the lease of the stage's run access (IRunAccess::acquire()), or runs inside an activation of the simulation, which
 * excludes publication. Otherwise a native participant may write the stage meanwhile, outside the world state. The
 * progression values of the simulation's reserved root (`/__sp`), `__sp:timeZeroOrdinal`
 * and `__sp:roleCount`, come from the recorded mapping in every state and need no lease.
 *
 * For a simulation that publishes elsewhere (RunPublication::eElsewhere), only untimed reads of the structural `usd-`
 * attributes are served, without publication times, from the stage's write floor.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims to read.
 * @param[in] attribute Attribute name.
 * @param[in] time Simulation time to read the state after, or no value for the latest published state.
 * @param[out] timestamps Optional. When not null, it is replaced with one simulation time per returned row: the time
 * at which that prim's own value was published, from WorldState::read()'s publication ordinals and with their bound
 * for a value older than the history the stage retains, or zero for a value published before time zero or before a
 * mapping was recorded.
 * @return The values, as WorldState::read() returns them; StatusCode::eOutOfRange if @p time is beyond the published
 * state, no mapping is recorded yet, or its value is no longer retained; StatusCode::ePreconditionFailed if no
 * simulation is registered for the stage, it publishes elsewhere, its registration ended, or on the thread of one of
 * its native participants' calls, which holds the stage's exclusive use; or a failure of the world state.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<common::interfaces::Values> readPublished(
    int64_t stageId,
    const common::interfaces::Query& paths,
    std::string_view attribute,
    std::optional<common::interfaces::Timestamp> time,
    std::vector<common::interfaces::Timestamp>* timestamps = nullptr);

/**
 * @brief Reads a progression value of the simulation registered for a stage, with one lookup of its registration.
 * @details For a read that selects a reserved progression prim (`/__sp`) by path while a simulation that publishes
 * into the stage (RunPublication::eStage) is registered for it, the result of readPublished(), which needs no lease for
 * the values of `/__sp`; for any other read, no value, so the caller serves it as it would without a simulation, or
 * through its lease.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims to read.
 * @param[in] attribute Attribute name.
 * @param[in] time Simulation time, as readPublished() takes it.
 * @return No value without a registered simulation, for one that publishes elsewhere, or for a read of no progression
 * prim; otherwise readPublished()'s result.
 */
ISAACSIM_USD_OVSTAGE_API std::optional<common::interfaces::Result<common::interfaces::Values>> readProgression(
    int64_t stageId,
    const common::interfaces::Query& paths,
    std::string_view attribute,
    std::optional<common::interfaces::Timestamp> time);

/**
 * @brief Reads several attributes of the data that the simulation registered for a stage published, all from one
 * published state, as WorldState::readTable() reads them.
 * @details As readPublished(), whose conditions it shares, except that a simulation that publishes elsewhere
 * (RunPublication::eElsewhere) answers no table, structural attributes included. The table's time is @p time, or that
 * of the latest published state through the recorded mapping, or zero before time zero or without a mapping.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims to read.
 * @param[in] attributes Attribute names, one column each.
 * @param[in] time Simulation time to read the state after, or no value for the latest published state.
 * @return The table, with a row for each selected prim; failures as readPublished().
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<common::interfaces::AttributeTable> readPublishedAttributes(
    int64_t stageId,
    const common::interfaces::Query& paths,
    const std::vector<std::string>& attributes,
    std::optional<common::interfaces::Timestamp> time);

/// @cond INTERNAL
namespace details
{
/** @brief A published state of a stage, as a read of it selects it. */
struct PublishedState
{
    /** @brief Ordinal the read is made at. */
    uint64_t ordinal = 0;
    /** @brief Write floor read to select @ref ordinal. */
    uint64_t floor = 0;
    /**
     * @brief The stage's structure watermark, loaded after @ref floor: the highest ordinal at which a tracked writer
     * may have changed a prim's type or applied schemas, or removed it.
     */
    uint64_t structureWatermark = 0;
};

/**
 * @brief readPublished() without timestamps, also reporting the published state it read at, and answering from
 * @p kept where that can.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims to read.
 * @param[in] attribute Attribute name.
 * @param[in] time Simulation time, as readPublished() takes it.
 * @param[out] state The state selected for the read, or no value when none was: a failure before the read, a
 * progression value, or a simulation that publishes elsewhere.
 * @param[in] kept When set, called with the state selected for the read, before reading it; a value it returns is the
 * result, and nothing is read. It runs while the stage's registration is held shared, so it must not call into the
 * stage's run access or wait on anything that may be ending the registration.
 * @return readPublished()'s result, or the value @p kept returned.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<common::interfaces::Values> readPublished(
    int64_t stageId,
    const common::interfaces::Query& paths,
    std::string_view attribute,
    std::optional<common::interfaces::Timestamp> time,
    std::optional<PublishedState>& state,
    const std::function<std::optional<common::interfaces::Values>(const PublishedState&)>& kept = {});

/**
 * @brief Reads the latest state that the simulation registered for a stage published, as readPublished() without a
 * time does, reporting each row's exact publication ordinal rather than a time.
 * @details The progression values of `/__sp` are not served as readPublished() serves them. Each row's ordinal is
 * WorldState::read()'s publication ordinal: the ordinal a WorldState object of the stage stored that value at, or, for
 * a value that another writer may have overwritten before the history the stage retains, an upper bound.
 * @param[in] stageId Stage identifier.
 * @param[in] paths Prims to read.
 * @param[in] attribute Attribute name.
 * @param[out] ordinals One publication ordinal per returned row.
 * @param[out] stateOrdinal The ordinal of the state read.
 * @return readPublished()'s result for the latest published state.
 */
ISAACSIM_USD_OVSTAGE_API common::interfaces::Result<common::interfaces::Values> readPublished(
    int64_t stageId,
    const common::interfaces::Query& paths,
    std::string_view attribute,
    std::vector<uint64_t>& ordinals,
    uint64_t& stateOrdinal);

/**
 * @brief Records whether a physics engine attached in this process computes the physics output names of a stage
 * (isaacsim::common::interfaces::details::isPhysicsOutputName()), so the stage's run refuses them as input.
 * @details Each owner, such as a physics participant, sets it when its engine attaches and clears it when the engine
 * detaches; it holds while any owner has it set.
 * @param[in] stageId Stage identifier.
 * @param[in] owner The owner that attaches or detaches.
 * @param[in] attached True when the owner's engine attached; false when it detached.
 */
ISAACSIM_USD_OVSTAGE_API void setPhysicsOutputs(int64_t stageId, const void* owner, bool attached);

/**
 * @brief Reports whether an engine attached in this process computes the physics output names of a stage
 * (setPhysicsOutputs()).
 * @param[in] stageId Stage identifier.
 * @return True while an owner has it set for the stage.
 */
ISAACSIM_USD_OVSTAGE_API bool hasPhysicsOutputs(int64_t stageId);
} // namespace details
/// @endcond

/**
 * @brief A stage's run access and the calling thread's activation of its simulation.
 */
struct RunAccessLookup
{
    /** @brief The run access registered for the stage, or null. */
    std::shared_ptr<IRunAccess> access;
    /** @brief The innermost activation of the stage's simulation that the calling thread is in, if any. */
    std::optional<ActivationKind> activation;
    /** @brief Where the stage's simulation publishes its data; RunPublication::eStage without a simulation. */
    RunPublication publication = RunPublication::eStage;
};

/**
 * @brief Finds a stage's run access, in any state of its simulation, and the calling thread's activation of that
 * simulation, with one registry lookup.
 * @details Unlike findRunInput(), it does not depend on the stage's exclusive use, so a caller can tell that a
 * simulation exists over the stage before its first start and while it is paused. Only marks of the registered
 * activation owner on @p stageId count, so a mark left by a simulation that was closed or replaced never matches.
 * @param[in] stageId Stage identifier.
 * @return Both, or neither for a negative @p stageId or a stage without a registered simulation.
 */
ISAACSIM_USD_OVSTAGE_API RunAccessLookup lookupRunAccess(int64_t stageId);

} // namespace ovstage
} // namespace usd
} // namespace isaacsim
