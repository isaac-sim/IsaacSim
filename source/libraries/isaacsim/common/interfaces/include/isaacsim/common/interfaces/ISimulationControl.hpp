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

#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <optional>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief One synchronized observation of simulation execution and the position open for external writes.
 */
struct SimulationTiming
{
    /**
     * @brief Observed execution lifecycle state.
     */
    SimulationState state = SimulationState::eCreated;

    /**
     * @brief Confirmed simulation progress in nanoseconds.
     */
    Timestamp currentTime = 0;

    /**
     * @brief Absolute target of an admitted bounded run, if any.
     */
    std::optional<Timestamp> activeTarget;

    /**
     * @brief Earliest currently open external input position; inspection does not reserve it.
     * @details Absent after termination or when no future input position is representable.
     */
    std::optional<Timestamp> nextInputTime;

    /**
     * @brief Terminal failure, if execution has failed.
     */
    std::optional<Status> failure;
};

namespace details
{

/**
 * @brief The steady-clock time a wait of a duration ends at, at most a century from now.
 * @details Adding Duration::max() to now overflows, and a libstdc++ without pthread_cond_clockwait converts a
 * steady-clock deadline to the system clock to wait on it, which overflows for a deadline more than about 234 years
 * away (less as the date advances): the wait then times out at once, and a waiting loop spins, starving whoever needs
 * its mutex. A century stays clear of both.
 * @param[in] timeout Duration of the wait; Duration::max() waits a century, and a negative one ends now.
 * @return The deadline.
 */
inline std::chrono::steady_clock::time_point saturatedDeadline(Duration timeout) noexcept
{
    constexpr auto century = std::chrono::duration_cast<Duration>(std::chrono::hours(24 * 365 * 100));
    return std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                                  std::clamp(timeout, Duration::zero(), century));
}

} // namespace details

/**
 * @brief Whether a run changed between two observations: its state, the target of its bounded run, whether it failed,
 * or, while it is not running, its time.
 * @details The time of a running simulation and the open input position change with every step, so they are not a
 * change of the run.
 * @param[in] before Earlier observation.
 * @param[in] after Later observation.
 * @return True when the run changed.
 */
inline bool isRunChange(const SimulationTiming& before, const SimulationTiming& after) noexcept
{
    return before.state != after.state || before.activeTarget != after.activeTarget ||
           before.failure.has_value() != after.failure.has_value() ||
           (after.state != SimulationState::eRunning && before.currentTime != after.currentTime);
}

/**
 * @class ISimulationControl
 * @brief Control of an existing simulation in absolute simulation-time coordinates, for transport adapters.
 * @details An observation does not reserve an input position or start a run.
 */
class ISimulationControl
{
public:
    /**
     * @brief Destroys the control interface.
     */
    virtual ~ISimulationControl() = default;

    /**
     * @brief Inspects the lifecycle state, current time, active target and next open input position.
     *
     * @return The synchronized observation, or the failure.
     */
    virtual Result<SimulationTiming> inspectTiming() const = 0;

    /**
     * @brief Admits and waits for a fresh bounded run to an absolute target.
     * @details Requires the ePaused state and a target in the future; an implementation may also accept a run that
     * is still pausing after pause(). Any other active run is rejected, including one with the same target. A normal
     * stop, or a pause() before the target, completes successfully at the progress actually reached.
     *
     * @param[in] target Absolute simulation time to run to.
     *
     * @return Success when the run completes, is paused, or the simulation stops normally, or the failure.
     */
    virtual Result<void> stepTo(Timestamp target) = 0;

    /**
     * @brief Admits a fresh absolute target and registers its completion callback.
     * @details Admission failures are returned directly. After admission, the callback receives success on
     * completion, pause or normal stop, or the runtime failure. When the run already ended, the callback may run
     * on the caller's thread before this returns, so it must not take a lock the caller holds. Cancelling the
     * returned handle never cancels or extends the run.
     *
     * @param[in] target Absolute simulation time to run to.
     * @param[in] completion Callback invoked with the outcome of the admitted run.
     *
     * @return A handle owning the registered callback, or the admission failure.
     */
    virtual Result<std::unique_ptr<IWaitHandle>> stepToAsync(Timestamp target,
                                                             std::function<void(Result<void>)> completion) = 0;

    /**
     * @brief Runs until an absolute time, or until stopped, without waiting.
     * @details While ePaused this starts a run. While eRunning it moves the target of the run in progress: a later
     * target extends it, no target makes it continuous, and an earlier one pulls it in, raised to the earliest time
     * the run can stop at. Bounded runs waiting for a later target complete when the run pauses before it.
     *
     * @param[in] target Absolute simulation time to run to, or no value to run until stopped.
     *
     * @return The time the run stops at, no value for continuous execution, or the failure; eInvalidArgument for a
     * target at or before the current time while ePaused.
     */
    virtual Result<std::optional<Timestamp>> runUntil(std::optional<Timestamp> target) = 0;

    /**
     * @brief Pauses the run in progress at the earliest time it can stop at, without waiting.
     * @details The state becomes ePaused once the run reaches that time and no activation of it is open; until then
     * it stays eRunning. Pausing while ePaused does nothing.
     *
     * @return Success, or the failure; ePreconditionFailed for a simulation that is neither ePaused nor eRunning.
     */
    virtual Result<void> pause() = 0;

    /**
     * @brief Waits until the run changes from an observation, or a timeout passes.
     * @details A change is one isRunChange() reports: a start, pause, stop or failure, a moved target, or a paused
     * run at another time. A local simulation's waiting thread sleeps until the simulation signals one. A joined
     * simulation without participants follows its host's run through change-wait reads; one with participants sleeps
     * on its own state; either checks again at least every poll interval.
     *
     * @param[in] seen The observation the caller last saw, as inspectTiming() returned it.
     * @param[in] timeout Longest wait.
     *
     * @return The current observation, changed or not once the timeout passed; or the failure to observe it.
     */
    virtual Result<SimulationTiming> waitForRunChange(const SimulationTiming& seen, Duration timeout) = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
