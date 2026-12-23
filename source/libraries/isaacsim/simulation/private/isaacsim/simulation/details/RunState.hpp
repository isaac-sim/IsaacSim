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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/Errors.hpp>

#include <cstddef>
#include <limits>
#include <optional>
#include <set>
#include <utility>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Lifecycle state, confirmed simulation time, and run target of one simulation.
 * @details The lifecycle is eCreated, then ePaused, eRunning, and the terminal states eCompleted and eFailed.
 * Callers must serialize access together with the participant roster. The object runs no callbacks and never
 * blocks. After a state change the owner is responsible for waking waiting callers.
 */
class RunState
{
public:
    /**
     * @brief Move from eCreated to ePaused. Creation can happen only once.
     * @return Success, or ePreconditionFailed if creation already finished or the state is terminal.
     */
    interfaces::Result<void> finishCreation()
    {
        if (m_state != interfaces::SimulationState::eCreated)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "Simulation creation already finished or the instance is terminal");
        }
        m_state = interfaces::SimulationState::ePaused;
        return {};
    }

    /**
     * @brief Check that start() would accept a run, without changing state.
     * @param[in] participantCount Number of explicitly attached participants.
     * @param[in] duration Length of a bounded run, or an empty optional for continuous execution.
     * @return The absolute target time of a bounded run, or an empty optional for continuous execution; or the
     * error start() would return.
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> checkStart(size_t participantCount,
                                                                        std::optional<interfaces::Duration> duration) const
    {
        // A participant can fail after the caller checks a start but before it starts the run.
        if (m_failure)
        {
            return interfaces::Unexpected(*m_failure);
        }
        if (m_state != interfaces::SimulationState::ePaused && !isPausing())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Simulation must be PAUSED before starting");
        }
        if (!participantCount)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "Starting requires at least one explicitly attached participant");
        }
        if (!duration)
        {
            return std::optional<interfaces::Timestamp>{};
        }
        if (duration->count() <= 0 || m_time > std::numeric_limits<interfaces::Timestamp>::max() - duration->count())
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                    "Step duration must be positive and its target representable" });
        }
        return std::optional<interfaces::Timestamp>{ m_time + duration->count() };
    }

    /**
     * @brief Start continuous execution, or a bounded run of a positive duration, from ePaused or while pausing.
     * @details On success the state becomes eRunning and configuration is frozen. A failed call changes
     * nothing. A start while pausing first settles the pause, as settlePause() would. The call returns immediately;
     * a bounded caller waits separately for the target time to be reached.
     * @param[in] participantCount Number of attached participants. Must be nonzero.
     * @param[in] duration Length of a bounded run in nanoseconds, or an empty optional to run until stopped.
     * @return Success on start. A failed simulation returns its retained failure. Other errors are ePreconditionFailed
     * if the state is neither ePaused nor pausing or participantCount is zero, and eInvalidArgument if the duration
     * is not positive or the target time overflows.
     */
    interfaces::Result<void> start(size_t participantCount, std::optional<interfaces::Duration> duration = {})
    {
        auto target = checkStart(participantCount, duration);
        if (!target)
        {
            return interfaces::Unexpected(target.getError());
        }
        settlePause();
        m_target = target.getValue();
        if (m_target)
        {
            // A waiter for this target waits for this run, even if an earlier run settled the same target.
            m_settledTargets.erase(*m_target);
        }
        m_frozen = true;
        m_state = interfaces::SimulationState::eRunning;
        return {};
    }

    /**
     * @brief Change the target of the run in progress: extend it, pull it in, or make the run continuous.
     * @details A target at the confirmed time leaves the run pausing, see isPausing(), until settlePause(). Another
     * target, later or none, resumes a pausing run, settling the pause's replaced targets as start() does. Bounded
     * runs waiting for a later target complete when the run pauses before reaching it, see getBoundedOutcome().
     * @param[in] target New absolute target time in nanoseconds, not before the confirmed time, or an empty optional
     * to run until stopped.
     * @return Success, the retained failure of a failed simulation, ePreconditionFailed if the state is not eRunning,
     * or eInvalidArgument for a target before the confirmed time.
     */
    interfaces::Result<void> setTarget(std::optional<interfaces::Timestamp> target)
    {
        if (m_failure)
        {
            return interfaces::Unexpected(*m_failure);
        }
        if (m_state != interfaces::SimulationState::eRunning)
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Only a RUNNING simulation can change its run target");
        }
        if (target && *target < m_time)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                                              "The run target precedes the confirmed time" });
        }
        if (isPausing() && target != m_target)
        {
            // The run had paused before its replaced targets; resuming does not take that back. A waiter for the new
            // target waits for this run, as after start().
            _settleReplacedTargets();
            m_target.reset();
            if (target)
            {
                m_settledTargets.erase(*target);
            }
        }
        if (m_target && target != m_target)
        {
            m_replacedTargets.insert(*m_target);
        }
        m_target = target;
        return {};
    }

    /**
     * @brief Pause a pausing run, see isPausing().
     * @return True if the run was pausing and is now ePaused.
     */
    bool settlePause()
    {
        if (!isPausing())
        {
            return false;
        }
        _pause();
        return true;
    }

    /**
     * @brief Record confirmed simulation time.
     * @details When time reaches the target of a bounded run, the state returns to ePaused and the target is
     * cleared. A confirmation after the simulation is terminal is ignored and the terminal time is kept. A
     * failed call does not change the time.
     * @param[in] time Confirmed simulation time in nanoseconds. Must not be less than the current time or
     * exceed the target of a bounded run.
     * @return Success, ePreconditionFailed if the state is neither eRunning nor terminal, or eInternalError if
     * time regresses or passes the target.
     */
    interfaces::Result<void> confirmProgress(interfaces::Timestamp time)
    {
        if (isTerminal())
        {
            return {};
        }
        if (m_state != interfaces::SimulationState::eRunning)
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Cannot advance a simulation that is not RUNNING");
        }
        if (time < m_time || (m_target && time > *m_target))
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError,
                                    "Confirmed progress regressed or passed the bounded run target" });
        }
        m_time = time;
        // Time has reached these targets, which completes their waiters.
        m_replacedTargets.erase(m_replacedTargets.begin(), m_replacedTargets.upper_bound(m_time));
        m_settledTargets.erase(m_settledTargets.begin(), m_settledTargets.upper_bound(m_time));
        if (m_target && m_time == *m_target)
        {
            _pause();
        }
        return {};
    }

    /**
     * @brief Enter the terminal eCompleted state and clear any target.
     * @details Has no effect if the state is already terminal, so eFailed stays eFailed.
     * @return True if this call changed the state, false if it was already terminal.
     */
    bool stop() noexcept
    {
        if (isTerminal())
        {
            return false;
        }
        m_state = interfaces::SimulationState::eCompleted;
        m_target.reset();
        return true;
    }

    /**
     * @brief Enter the terminal eFailed state, keep the error, and clear any target.
     * @details Has no effect if the state is already terminal. The confirmed time is unchanged.
     * @param[in] error Failure to retain.
     * @return True if this call changed the state, false if it was already terminal.
     */
    bool fail(interfaces::Status error)
    {
        if (isTerminal())
        {
            return false;
        }
        m_failure.emplace(std::move(error));
        m_state = interfaces::SimulationState::eFailed;
        m_target.reset();
        return true;
    }

    /**
     * @brief Report whether a bounded run to an absolute target has finished.
     * @details Reaching the target completes the run even if another run has started since. A normal stop, or a
     * pause before a target that setTarget() replaced, also completes it, at the progress actually reached, and stays
     * complete when a later run starts, even if that run then fails. A wait is known by its target alone, so a run
     * started later to the same target makes it wait for that run instead. A recorded failure is reported as an error.
     * A pause before any run completes no wait.
     * @param[in] target Absolute target time of the run in nanoseconds.
     * @return Success if the time has reached target, the state is eCompleted, or the run paused before target after
     * setTarget() replaced it; the retained failure if the simulation failed before reaching target; an empty
     * optional if the run is still in progress.
     */
    std::optional<interfaces::Result<void>> getBoundedOutcome(interfaces::Timestamp target) const
    {
        if (m_time >= target || m_state == interfaces::SimulationState::eCompleted || m_settledTargets.count(target))
        {
            return interfaces::Result<void>{};
        }
        if (m_failure)
        {
            return interfaces::Result<void>(interfaces::Unexpected(*m_failure));
        }
        return std::nullopt;
    }

    /**
     * @brief Get the lifecycle state.
     * @return The current state.
     */
    interfaces::SimulationState getState() const noexcept
    {
        return m_state;
    }
    /**
     * @brief Get the confirmed simulation time.
     * @return The time in nanoseconds.
     */
    interfaces::Timestamp getCurrentTime() const noexcept
    {
        return m_time;
    }
    /**
     * @brief Get the target time of the bounded run in progress.
     * @return The target in nanoseconds, or an empty optional if no bounded run is in progress.
     */
    std::optional<interfaces::Timestamp> getTarget() const noexcept
    {
        return m_target;
    }
    /**
     * @brief Get the latest target whose bounded run has not settled.
     * @details Includes targets replaced during a running run, whose waiters still await progress or a pause.
     * @return The latest outstanding target, or no value when none remains.
     */
    std::optional<interfaces::Timestamp> getLatestPendingTarget() const noexcept
    {
        auto latest = m_target;
        if (!m_replacedTargets.empty() && (!latest || *m_replacedTargets.rbegin() > *latest))
        {
            latest = *m_replacedTargets.rbegin();
        }
        return latest;
    }
    /**
     * @brief Report whether the run has a target at the confirmed time that setTarget() set: it is still eRunning,
     * and pauses at settlePause().
     * @details Confirmed progress that reaches the target pauses at once, so a run is pausing only after setTarget().
     * @return True while pausing.
     */
    bool isPausing() const noexcept
    {
        return m_state == interfaces::SimulationState::eRunning && m_target && *m_target == m_time;
    }
    /**
     * @brief Report whether execution has started, after which configuration can no longer change.
     * @return True once start() has succeeded.
     */
    bool isConfigurationFrozen() const noexcept
    {
        return m_frozen;
    }
    /**
     * @brief Report whether the simulation has ended.
     * @return True in eCompleted and eFailed.
     */
    bool isTerminal() const noexcept
    {
        return m_state == interfaces::SimulationState::eCompleted || m_state == interfaces::SimulationState::eFailed;
    }
    /**
     * @brief Get the retained execution failure.
     * @return The status passed to fail(), or an empty optional if the simulation has not failed.
     */
    const std::optional<interfaces::Status>& getFailure() const noexcept
    {
        return m_failure;
    }

private:
    /** @brief Pause at the confirmed time, which completes the waiters of every target setTarget() replaced. */
    void _pause()
    {
        m_state = interfaces::SimulationState::ePaused;
        m_target.reset();
        _settleReplacedTargets();
    }

    /** @brief Complete the waiters of every target setTarget() replaced in the current run. */
    void _settleReplacedTargets()
    {
        m_settledTargets.insert(m_replacedTargets.begin(), m_replacedTargets.end());
        m_replacedTargets.clear();
    }

    /** @brief Current lifecycle state. */
    interfaces::SimulationState m_state = interfaces::SimulationState::eCreated;
    /** @brief Confirmed simulation time in nanoseconds. */
    interfaces::Timestamp m_time = 0;
    /** @brief Target time of the current bounded run, or empty for continuous execution or when not running. */
    std::optional<interfaces::Timestamp> m_target;
    /** @brief Targets setTarget() replaced in the current run, not yet reached, which a pause settles. */
    std::set<interfaces::Timestamp> m_replacedTargets;
    /** @brief Targets the run paused before after setTarget() replaced them, whose waiters are complete. */
    std::set<interfaces::Timestamp> m_settledTargets;
    /** @brief Retained failure once the simulation has failed. */
    std::optional<interfaces::Status> m_failure;
    /** @brief True once the first start has frozen the configuration. */
    bool m_frozen = false;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
