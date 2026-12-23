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

#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/Export.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @class ControlRoute
 * @brief Serves the control participant's route (`participant_id` `__cp`) of the progression protocol: commands that
 * start, pause, step and stop the run, and change-wait reads of the run's state.
 * @details A write is one update keyed by `/__sp` that carries `__sp:requestedState` (`running`, `paused` or
 * `stopped`), `__sp:requestedRunUntilNs`, or both, applied to the served simulation before the write
 * returns, as the reference control participant enacts it, except that `failed` is refused:
 *
 * - `running` with no run-until time (`INT64_MAX`) plays: it starts a paused run and makes a bounded one continuous.
 * - `paused` pauses the run at the earliest time it can stop at. The run reads as paused once it gets there and no
 *   activation is open; until then it reads as `running`.
 * - `stopped` stops the run, for good; a run-until time with it is ignored.
 * - `failed`, which the server cannot enact, is refused with INVALID_ARGUMENT, as any other state is.
 * - A run-until time runs until that time: it starts a paused run, or moves the target of the one in progress,
 *   raised to the earliest time it can stop at. While paused, a time at or before the current time changes nothing,
 *   and counts as rejected (getRejectedRunUntilCount()); while a pause still waits, it is raised to the pause time
 *   and is not counted. With `paused`, the run pauses first and then runs to it.
 * - No run-until time (`INT64_MAX`) without a state plays only if the last requested state was `running`; with
 *   `paused` or `stopped` it changes nothing.
 *
 * A command that gives a column twice is refused. A command after the run's end answers FAILED_PRECONDITION with the
 * run's end in g_kRunStateMetadata, and g_kSimulationFailureMetadata for a failed run, as a read after it does.
 *
 * A read carries g_kChangeWaitMetadata, the change version the caller saw last, and selects `__sp:runState`,
 * `__sp:runUntilNs` and `__sp:failure` on `/__sp`; a filter, if any, selects `/__sp` alone. It answers once the values
 * have a later version, at once for the version `INT64_MAX` or a version the server never had (as after a restart), or
 * when its wait ends, with the version in g_kChangeVersionMetadata. `__sp:runUntilNs` is the target of a bounded run,
 * `INT64_MAX` for a continuous one, and the current time once the run has paused or ended, or while a pause waits for
 * an open activation. Commands are applied one at
 * a time in arrival order, so the last one wins, and each one taken is a new version. A waiting read sleeps on the
 * simulation's change signal (ISimulationControl::waitForRunChange()), and holds one of the server's threads while it
 * waits. Reads take their snapshots of the run one at a time, so a later version never answers an earlier run; for a
 * joined simulation each snapshot is a read of its host, so a read may answer after its wait by the time its last
 * snapshot takes, including time queued behind other reads. A server that is
 * shutting down answers reads UNAVAILABLE, and reads queued for a snapshot end without taking one.
 */
class ISAACSIM_SERVER_SIMULATION_API ControlRoute
{
public:
    /**
     * @brief Serve the control of a simulation.
     * @param[in] simulation Simulation to control. Must not be null.
     * @param[in] control Its control interface. Must not be null and must outlive the route.
     * @param[in] maximumWait Longest a change-wait read waits, however long the request allows.
     */
    ControlRoute(common::interfaces::ISimulation* simulation,
                 common::interfaces::ISimulationControl* control,
                 std::chrono::milliseconds maximumWait);

    /**
     * @brief Apply a command.
     * @param[in,out] call The call, whose trailing metadata carries the failure's StatusCode.
     * @param[in] request Write request.
     * @return The call's status.
     */
    protocol::ovsim::CallStatus write(protocol::ovsim::IServerCall& call,
                                      const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request);

    /**
     * @brief Answer a change-wait read.
     * @param[in,out] call The call: its request metadata, cancellation and trailing metadata.
     * @param[in] request Read request.
     * @param[out] response Read response: one result set of `/__sp`.
     * @return The call's status.
     */
    protocol::ovsim::CallStatus read(protocol::ovsim::IServerCall& call,
                                     const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                                     nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response);

    /**
     * @brief Answer a change-wait read whose g_kChangeWaitMetadata version was already read, as read() does.
     * @param[in,out] call The call: its cancellation, and its trailing metadata, which receives the answered version
     * or a failure's StatusCode.
     * @param[in] seen The change version the caller saw last.
     * @param[in] request Read request.
     * @param[out] response Read response: one result set of `/__sp`.
     * @param[out] answered Set to the version answered, when not null and the read succeeds.
     * @return The call's status.
     */
    protocol::ovsim::CallStatus answer(protocol::ovsim::IServerCall& call,
                                       int64_t seen,
                                       const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                                       nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response,
                                       int64_t* answered = nullptr);

    /** @brief End waiting reads; later reads answer at once. */
    void close();

    /**
     * @brief Get how many run-until times at or before the pause time changed nothing.
     * @return The count since the route was created.
     */
    uint64_t getRejectedRunUntilCount() const;

private:
    /** @brief The control values as published. */
    struct Values
    {
        std::string runState;
        int64_t runUntilNs = 0;
        std::string failure;

        bool operator==(const Values& other) const
        {
            return runState == other.runState && runUntilNs == other.runUntilNs && failure == other.failure;
        }
    };

    /**
     * @brief The simulation's current control values, and their version, bumped whenever they change.
     * @param[out] snapshot Set to the timing snapshot the values come from, read after the last command applied;
     * left as it was once the route is closed, when the values are the last published.
     */
    std::pair<Values, int64_t> _observe(
        std::optional<common::interfaces::Result<common::interfaces::SimulationTiming>>& snapshot);

    /** @brief Enact a command's state and run-until time, in write order. Caller holds m_commandMutex. */
    common::interfaces::Result<void> _enact(std::optional<common::interfaces::details::progression::RunState> state,
                                            std::optional<int64_t> runUntil);

    /** @brief The answer of a call after the run's end, or no value while the run has not ended. */
    std::optional<protocol::ovsim::CallStatus> _runEnd(protocol::ovsim::IServerCall& call);

    common::interfaces::ISimulation* m_simulation;
    common::interfaces::ISimulationControl* m_control;
    std::chrono::milliseconds m_maximumWait;
    /** @brief Serializes commands, so they apply in arrival order. */
    std::mutex m_commandMutex;
    /** @brief The state the last command requested; guarded by m_commandMutex. */
    std::optional<common::interfaces::details::progression::RunState> m_requestedState;
    /** @brief Run-until times at or before the pause time, which changed nothing. */
    std::atomic<uint64_t> m_rejectedRunUntil{ 0 };
    /** @brief Serializes readers' snapshots and publications, taken before m_mutex. */
    std::mutex m_observeMutex;
    std::mutex m_mutex;
    Values m_published;
    int64_t m_version = 0;
    /** @brief Commands taken, counted once each is applied, so a snapshot read across one is read again. */
    int64_t m_commands = 0;
    std::atomic<bool> m_closed{ false };
};

} // namespace simulation
} // namespace server
} // namespace isaacsim
