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

#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/details/ActivationDeadline.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/PublicationGate.hpp>
#include <isaacsim/simulation/details/RunState.hpp>

#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Thread-safe lifecycle, startup barrier, and participant timeout coordination of one simulation.
 * @details Participants registered with attach() before the first start must declare their initial progress with
 * confirmInitialProgress() within the startup timeout. Participants registered later with attachDynamic() have their
 * own optional initialization allowance without reopening the global startup barrier. detach() removes a drained
 * participant's progress and timeout obligations. Afterwards the scheduler marks each activation ready with
 * activationReady() and completed with activationCompleted(); an activation that is not completed within the activation
 * timeout fails the simulation with eTimeout. Only time spent eRunning, pausing included, is charged to these timeouts.
 * A monitor thread owned by this object detects expiry, including during continuous runs.
 *
 * Stopping or failing wakes every waiter and closes the publication gate, but does not wait for native work.
 * No participant or application callback runs while the internal mutex is held. The owner must call stop()
 * when its own lifetime ends.
 */
class ExecutionControl
{
public:
    /**
     * @brief Construct the control object and start its timeout monitor thread.
     * @details closeBackendWaits is called outside the internal mutex on stop(), fail(), and timeout, and may
     * be called repeatedly. It must not throw, must be idempotent, and must not block on native work or run
     * participant or application callbacks.
     * @param[in] startupTimeout Positive startup allowance per participant.
     * @param[in] activationTimeout Positive allowance per activation.
     * @param[in] closeBackendWaits Function that cancels pending backend waits, or empty for none.
     * @param[in] onTerminal Function called at the terminal transition, under the internal mutex and before the
     * publication gate closes, on stop(), fail() and timeout; it may be called again on a simulation that is already
     * terminal. It must not throw, wait, take a lock other than a leaf, or run participant or application callbacks.
     * Empty for none.
     * @pre Both timeouts are greater than zero; this is asserted in debug builds only.
     */
    explicit ExecutionControl(interfaces::Duration startupTimeout = g_kDefaultStartupTimeout,
                              interfaces::Duration activationTimeout = g_kDefaultActivationTimeout,
                              std::function<void()> closeBackendWaits = {},
                              std::function<void()> onTerminal = {})
        : m_startupTimeout(startupTimeout),
          m_activationTimeout(activationTimeout),
          m_closeBackendWaits(std::move(closeBackendWaits)),
          m_onTerminal(std::move(onTerminal))
    {
        assert(startupTimeout > interfaces::Duration::zero());
        assert(activationTimeout > interfaces::Duration::zero());
        m_monitor = std::thread([this] { _monitor(); });
    }

    /** @brief Running wall time a participant has to complete one activation. */
    interfaces::Duration getActivationTimeout() const noexcept
    {
        return m_activationTimeout;
    }

    /** @brief The control object is not copyable. */
    ExecutionControl(const ExecutionControl&) = delete;
    /** @brief The control object is not copyable. */
    ExecutionControl& operator=(const ExecutionControl&) = delete;
    /** @brief Stop the simulation and join the monitor thread. */
    ~ExecutionControl()
    {
        stop();
        m_monitor.join();
    }

    /**
     * @brief Move from eCreated to ePaused. Creation can happen only once.
     * @return Success, or ePreconditionFailed if creation already finished or the simulation is terminal.
     */
    interfaces::Result<void> finishCreation()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        auto created = m_run.finishCreation();
        if (created)
        {
            m_changed.notify_all();
        }
        return created;
    }

    /**
     * @brief Report whether a participant identity follows the progression protocol's name grammar.
     * @details A name is `identifier ("/" identifier)*`, each identifier `[A-Za-z_][A-Za-z0-9_]*`, since it names the
     * endpoint prim `/__sp/<name>`. The names `__oip` and `__cp` are reserved for the outside-in endpoint and the
     * control participant.
     * @param[in] identity Participant identity.
     * @return True for a valid, unreserved name.
     */
    static bool isValidParticipantName(std::string_view identity) noexcept
    {
        namespace progression = interfaces::details::progression;
        if (identity == progression::g_kOutsideInEndpointName || identity == progression::g_kControlEndpointName)
        {
            return false;
        }
        bool start = true;
        for (const char character : identity)
        {
            const bool letter =
                (character >= 'A' && character <= 'Z') || (character >= 'a' && character <= 'z') || character == '_';
            const bool digit = character >= '0' && character <= '9';
            if (character == '/')
            {
                if (start)
                {
                    return false;
                }
                start = true;
            }
            else if (letter || (digit && !start))
            {
                start = false;
            }
            else
            {
                return false;
            }
        }
        return !start;
    }

    /**
     * @brief Register a participant identity before the first start.
     * @details The roster only tracks progress obligations; cadence and ordering are validated elsewhere.
     * These registrations participate in the first-start barrier.
     * @param[in] identity Unique participant identity, which follows isValidParticipantName().
     * @param[in] deferStartup If true, the participant's startup clock starts at beginStartup() instead of the
     * first start.
     * @return Success, ePreconditionFailed if the simulation is terminal or has already started,
     * eInvalidArgument if identity is not a valid participant name, or eAlreadyExists if it is already attached.
     */
    interfaces::Result<void> attach(std::string identity, bool deferStartup = false)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal() || m_run.isConfigurationFrozen())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Participant configuration is closed");
        }
        return _attach(std::move(identity), deferStartup, false);
    }

    /**
     * @brief Register a participant after the first start without reopening the startup barrier.
     * @details The participant must declare its own initial progress before activating. Pending registration has
     * no deadline; existing participants continue while it joins.
     * @param[in] identity Unique participant identity, which follows isValidParticipantName().
     * @param[in] deferStartup True to allow beginStartup() to start its initialization timeout when admitted.
     * @return Success; the retained failure or ePreconditionFailed if the simulation is terminal or has not started;
     * eInvalidArgument for an invalid identity; or eAlreadyExists if the identity is attached.
     */
    interfaces::Result<void> attachDynamic(std::string identity, bool deferStartup = false)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        if (!m_run.isConfigurationFrozen())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Dynamic registration requires a started simulation");
        }
        return _attach(std::move(identity), deferStartup, true);
    }

    /**
     * @brief Remove the progress and timeout obligations of a drained participant.
     * @param[in] identity Participant identity.
     * @return Success; the retained failure or ePreconditionFailed if the simulation is terminal; eNotFound if the
     * identity is unknown; or ePreconditionFailed if an activation is outstanding.
     */
    interfaces::Result<void> detach(const std::string& identity)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        const auto found = m_participants.find(identity);
        if (found == m_participants.end())
        {
            return _unknown(identity);
        }
        if (found->second.active)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Participant has an outstanding activation");
        }
        m_participants.erase(found);
        m_monitorDeadline.reset();
        m_deadlinesChanged.notify_one();
        m_changed.notify_all();
        m_progressChanged.notify_all();
        return {};
    }

    /**
     * @brief Start the startup clock of a participant attached with deferStartup, when its own initialization
     * begins.
     * @param[in] identity Participant identity.
     * @return Success, the retained failure or ePreconditionFailed if the simulation is terminal, eNotFound if
     * the identity is unknown, or ePreconditionFailed if its startup is not deferred or the run has not
     * started.
     */
    interfaces::Result<void> beginStartup(const std::string& identity)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        const auto found = m_participants.find(identity);
        if (found == m_participants.end())
        {
            return _unknown(identity);
        }
        if (!found->second.deferred || !m_run.isConfigurationFrozen())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Startup is not deferred or the run has not started");
        }
        found->second.deferred = false;
        const auto now = Clock::now();
        found->second.startup.begin(now);
        _notifyEarlierDeadline(found->second.startup, now);
        return {};
    }

    /**
     * @brief Check that startRun() would accept a run, without changing state.
     * @param[in] duration Length of a bounded run, or an empty optional for continuous execution.
     * @return The absolute target time of a bounded run, or an empty optional for continuous execution; or the
     * error startRun() would return.
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> checkStart(std::optional<interfaces::Duration> duration) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.checkStart(m_participants.size(), duration);
    }

    /**
     * @brief Start continuous or bounded execution from ePaused, or while pausing, see RunState::start().
     * @details Returns without waiting for participant startup or for the target to be reached. The first
     * successful call freezes configuration and starts the startup clocks. Bounded waiters are woken, since a start
     * while pausing settles the pause.
     * @param[in] duration Length of a bounded run in nanoseconds, or an empty optional to run until stopped.
     * @return The absolute target time of a bounded run, or an empty optional for continuous execution.
     * On failure, the error from RunState::start(), including any retained failure.
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> startRun(std::optional<interfaces::Duration> duration = {})
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        auto accepted = _start(duration);
        if (!accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
        return m_run.getTarget();
    }

    /**
     * @brief Start continuous execution and return without waiting for participant startup.
     * @return Success, or the error of startRun().
     */
    interfaces::Result<void> play()
    {
        auto accepted = startRun();
        if (!accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
        return {};
    }

    /**
     * @brief Change the target of the run in progress, see RunState::setTarget(), and wake waiting callers.
     * @details A target at the confirmed time leaves the run pausing until settlePause().
     * @param[in] target New absolute target time in nanoseconds, or an empty optional to run until stopped.
     * @return Success, or the error of RunState::setTarget().
     */
    interfaces::Result<void> setRunTarget(std::optional<interfaces::Timestamp> target)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        auto changed = m_run.setTarget(target);
        if (changed)
        {
            m_changed.notify_all();
            m_progressChanged.notify_all();
        }
        return changed;
    }

    /**
     * @brief Pause a pausing run, see RunState::settlePause(), stop the timeout clocks and wake waiting callers.
     * @return True if the run was pausing and is now ePaused.
     */
    bool settlePause()
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_run.settlePause())
        {
            return false;
        }
        _updateClocks();
        m_changed.notify_all();
        m_progressChanged.notify_all();
        return true;
    }

    /**
     * @brief Report whether activations may open: the run is eRunning and not pausing, see RunState::isPausing().
     * @return True while they may.
     */
    bool isAdmitting() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getState() == interfaces::SimulationState::eRunning && !m_run.isPausing();
    }

    /**
     * @brief Start a bounded run and wait until it reaches its target, fails, or is stopped.
     * @param[in] duration Positive length of the run in nanoseconds.
     * @return Success once the target is reached or the simulation is stopped normally; the retained failure if
     * the simulation fails; otherwise the error of startRun().
     */
    interfaces::Result<void> step(interfaces::Duration duration)
    {
        auto accepted = startRun(duration);
        if (!accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
        return waitForBounded(*accepted.getValue());
    }

    /**
     * @brief Report without waiting whether a bounded run has finished.
     * @param[in] target Absolute target time of the run in nanoseconds.
     * @return Success if the target was reached, the run paused before it after its target moved, or the simulation
     * completed normally; the retained failure if it failed; or an empty optional if the run is still in progress,
     * see RunState::getBoundedOutcome().
     */
    std::optional<interfaces::Result<void>> pollBounded(interfaces::Timestamp target) const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getBoundedOutcome(target);
    }

    /**
     * @brief Wait for a bounded run to finish.
     * @details Reaching the target completes the wait even if another run has started before the caller wakes.
     * @param[in] target Absolute target time of the run in nanoseconds.
     * @return Success if the target was reached, the run paused before it after its target moved, or the simulation
     * completed normally; or the retained failure, see RunState::getBoundedOutcome().
     */
    interfaces::Result<void> waitForBounded(interfaces::Timestamp target)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        for (;;)
        {
            auto result = m_run.getBoundedOutcome(target);
            if (result)
            {
                return std::move(*result);
            }
            m_progressChanged.wait(lock);
        }
    }

    /**
     * @brief Wait until the simulation has ended, after a normal stop or a failure.
     * @return Success after a normal stop, or the retained failure.
     */
    interfaces::Result<void> waitForEnd()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_changed.wait(lock, [&] { return m_run.isTerminal(); });
        if (m_run.getFailure())
        {
            return interfaces::Unexpected(*m_run.getFailure());
        }
        return {};
    }


    /**
     * @brief Get a consistent snapshot of state, time, target, and failure.
     * @return The snapshot.
     */
    interfaces::SimulationTiming inspectTiming() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return _timingLocked();
    }

    /**
     * @brief Wait until the run changes from an observation, as interfaces::isRunChange() reports it, or a timeout
     * passes.
     * @details Starts, target changes, pauses at a target, stops and failures wake the wait; steps of a running
     * simulation do not.
     * @param[in] seen The observation the caller last saw.
     * @param[in] timeout Longest wait.
     * @return The current snapshot.
     */
    interfaces::SimulationTiming waitForRunChange(const interfaces::SimulationTiming& seen, interfaces::Duration timeout)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_changed.wait_until(lock, interfaces::details::saturatedDeadline(timeout),
                             [&] { return interfaces::isRunChange(seen, _timingLocked()); });
        return _timingLocked();
    }

    /**
     * @brief Get the target time of the bounded run in progress.
     * @return The target in nanoseconds, or an empty optional if no bounded run is in progress.
     */
    std::optional<interfaces::Timestamp> getTarget() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getTarget();
    }

    /**
     * @brief Get the latest bounded target not yet reached or settled by a pause.
     * @return The latest current or replaced run target, or no value when none remains.
     */
    std::optional<interfaces::Timestamp> getLatestPendingTarget() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getLatestPendingTarget();
    }

    /**
     * @brief Record that a participant has declared its initial progress, completing its startup clock.
     * @details Call after the participant has initialized and before waiting in waitForStartup(). Repeating
     * the call has no further effect.
     * @param[in] identity Participant identity.
     * @return Success, the retained failure or ePreconditionFailed if the simulation is terminal, or eNotFound
     * if the identity is unknown.
     */
    interfaces::Result<void> confirmInitialProgress(const std::string& identity)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        const auto found = m_participants.find(identity);
        if (found == m_participants.end())
        {
            return _unknown(identity);
        }
        found->second.declared = true;
        found->second.startup.complete();
        m_changed.notify_all();
        return {};
    }

    /**
     * @brief Wait until the simulation has started and every participant registered before startup has declared
     * initial progress.
     * @return True once startup is complete, false after a normal stop, or the retained failure.
     */
    interfaces::Result<bool> waitForStartup()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_changed.wait(lock, [this] { return m_run.isTerminal() || _isStartupReady(); });
        if (m_run.getFailure())
        {
            return interfaces::Unexpected(*m_run.getFailure());
        }
        return !m_run.isTerminal();
    }

    /**
     * @brief Start the activation timeout of a participant whose activation may now run.
     * @details Idle reactive participants must not be marked ready. A participant with an outstanding
     * activation cannot be marked ready again, so its deadline is never renewed.
     * @param[in] identity Participant identity.
     * @return Success; the retained failure or ePreconditionFailed if the simulation is terminal;
     * ePreconditionFailed if it is not eRunning, startup is incomplete, or the participant already has an
     * outstanding activation; or eNotFound if the identity is unknown.
     */
    interfaces::Result<void> activationReady(const std::string& identity)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        if (m_run.getState() != interfaces::SimulationState::eRunning || !_isStartupReady())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Activation requires RUNNING state and completed startup");
        }
        const auto found = m_participants.find(identity);
        if (found == m_participants.end())
        {
            return _unknown(identity);
        }
        if (!found->second.declared)
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Participant has not declared initial progress");
        }
        if (found->second.active)
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Participant already has an outstanding activation");
        }
        found->second.active = true;
        const auto now = Clock::now();
        found->second.activation.begin(now);
        _notifyEarlierDeadline(found->second.activation, now);
        return {};
    }

    /**
     * @brief End a participant's outstanding activation and clear its timeout.
     * @param[in] identity Participant identity.
     * @return Success; the retained failure or ePreconditionFailed if the simulation is terminal;
     * ePreconditionFailed if the participant has no outstanding activation; or eNotFound if the identity is
     * unknown.
     */
    interfaces::Result<void> activationCompleted(const std::string& identity)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.isTerminal())
        {
            return _terminalError();
        }
        const auto found = m_participants.find(identity);
        if (found == m_participants.end())
        {
            return _unknown(identity);
        }
        if (!found->second.active)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Participant has no outstanding activation");
        }
        found->second.active = false;
        found->second.activation.complete();
        // A canceled deadline may wake the monitor early, but cannot make it miss a timeout.
        return {};
    }

    /**
     * @brief Record confirmed simulation time, pausing at the target of a bounded run.
     * @details See RunState::confirmProgress(). Timeout clocks are updated for the resulting state.
     * @param[in] time Confirmed simulation time in nanoseconds.
     * @return Success, ePreconditionFailed if startup is incomplete or the state is not eRunning, or
     * eInternalError if time regresses or passes the target.
     */
    interfaces::Result<void> confirmProgress(interfaces::Timestamp time)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_run.isTerminal() && !_isStartupReady())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "Initial participant progress declarations are incomplete");
        }
        const auto before = m_run.getState();
        auto result = m_run.confirmProgress(time);
        _updateClocks();
        m_progressChanged.notify_all();
        if (m_run.getState() != before)
        {
            // A bounded run paused at its target: a change of the run.
            m_changed.notify_all();
        }
        return result;
    }

    /**
     * @brief Stop the simulation normally, close the publication gate, and wake every waiter.
     * @details Has no effect on a simulation that is already terminal, apart from calling the backend wait
     * cancellation again. Does not wait for native work.
     */
    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_run.stop();
            _terminalTransition();
            m_publication.close();
            _notifyTerminal();
        }
        _closeBackendWaits();
    }

    /**
     * @brief Fail the simulation, keeping the error for blocked and subsequent callers.
     * @details Keeps the first terminal outcome: a simulation that is already terminal keeps its state and
     * error, but the publication gate is still closed, waiters are woken, and backend wait cancellation is
     * called again.
     * @param[in] error Failure to retain.
     */
    void fail(interfaces::Status error)
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            _failLocked(std::move(error));
        }
        _closeBackendWaits();
    }

    /**
     * @brief Get the lifecycle state.
     * @return The current state.
     */
    interfaces::SimulationState getState() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getState();
    }
    /**
     * @brief Get the confirmed simulation time.
     * @return The time in nanoseconds.
     */
    interfaces::Timestamp getCurrentTime() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_run.getCurrentTime();
    }

    /**
     * @brief Get the terminal outcome, if any.
     * @return The retained failure as an error, false after a normal stop, or an empty optional if the
     * simulation is not terminal.
     */
    std::optional<interfaces::Result<bool>> getTerminalOutcome() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_run.getFailure())
        {
            return interfaces::Result<bool>{ interfaces::Unexpected(*m_run.getFailure()) };
        }
        if (m_run.isTerminal())
        {
            return interfaces::Result<bool>{ false };
        }
        return std::nullopt;
    }

    /**
     * @brief Get the gate that excludes publication while inputs are in use.
     * @details Do not call a blocking gate method while holding a lock that stop(), activation completion, or
     * another lease holder needs.
     * @return The gate, owned by this object.
     */
    PublicationGate& getPublicationGate() noexcept
    {
        return m_publication;
    }

private:
    using Clock = ActivationDeadline::Clock;

    /** @brief Progress obligations of one attached participant. */
    class Participant
    {
    public:
        /**
         * @brief Construct the obligations of a participant.
         * @param[in] startupTimeout Startup allowance.
         * @param[in] activationTimeout Allowance per activation.
         */
        Participant(interfaces::Duration startupTimeout, interfaces::Duration activationTimeout)
            : startup(startupTimeout), activation(activationTimeout)
        {
        }
        /** @brief Clock for declaring initial progress. */
        ActivationDeadline startup;
        /** @brief Clock for the outstanding activation. */
        ActivationDeadline activation;
        /** @brief True once initial progress has been declared. */
        bool declared = false;
        /** @brief Participant registered after startup, outside the global startup barrier. */
        bool dynamic = false;
        /** @brief True while an activation is outstanding. */
        bool active = false;
        /** @brief Startup clock waits for beginStartup() instead of the first start. */
        bool deferred = false;
    };

    /** @brief Validate and register one participant after lifecycle checks. Caller holds m_mutex. */
    interfaces::Result<void> _attach(std::string identity, bool deferStartup, bool dynamic)
    {
        if (!isValidParticipantName(identity))
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument,
                "Participant identity '" + identity +
                    "' is not identifiers of [A-Za-z_][A-Za-z0-9_]* joined by '/', or is reserved ('__oip', '__cp')" });
        }
        auto added = m_participants.try_emplace(std::move(identity), m_startupTimeout, m_activationTimeout);
        if (!added.second)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eAlreadyExists, "Participant is already attached" });
        }
        auto& participant = added.first->second;
        participant.dynamic = dynamic;
        participant.deferred = deferStartup;
        if (dynamic)
        {
            const auto now = Clock::now();
            participant.startup.setRunning(m_clocksRunning, now);
            participant.activation.setRunning(m_clocksRunning, now);
        }
        return {};
    }

    interfaces::Result<void> _start(std::optional<interfaces::Duration> duration)
    {
        const bool first = !m_run.isConfigurationFrozen();
        auto result = m_run.start(m_participants.size(), duration);
        if (!result)
        {
            return result;
        }
        const auto now = Clock::now();
        if (first)
        {
            for (auto& item : m_participants)
            {
                if (!item.second.declared && !item.second.deferred)
                {
                    item.second.startup.begin(now);
                }
            }
        }
        _updateClocks(now);
        m_changed.notify_all();
        m_progressChanged.notify_all();
        return {};
    }

    /** @brief The snapshot inspectTiming() returns. Caller holds m_mutex. */
    interfaces::SimulationTiming _timingLocked() const
    {
        return { m_run.getState(), m_run.getCurrentTime(), m_run.getTarget(), {}, m_run.getFailure() };
    }

    bool _isStartupReady() const
    {
        if (!m_run.isConfigurationFrozen())
        {
            return false;
        }
        for (const auto& item : m_participants)
        {
            if (!item.second.declared && !item.second.dynamic)
            {
                return false;
            }
        }
        return true;
    }

    void _updateClocks(Clock::time_point now = Clock::now())
    {
        const bool running = m_run.getState() == interfaces::SimulationState::eRunning;
        if (running == m_clocksRunning)
        {
            return;
        }
        m_clocksRunning = running;
        for (auto& item : m_participants)
        {
            item.second.startup.setRunning(running, now);
            item.second.activation.setRunning(running, now);
        }
        // Pausing or resuming changes every outstanding deadline.
        m_monitorDeadline.reset();
        m_deadlinesChanged.notify_one();
    }

    /** @brief Wake the monitor only when a new obligation can expire before its planned wake. Caller holds m_mutex. */
    void _notifyEarlierDeadline(const ActivationDeadline& clock, Clock::time_point now)
    {
        const auto remaining = clock.remaining(now);
        if (!remaining)
        {
            return;
        }
        const auto deadline =
            interfaces::details::saturatedDeadline(std::chrono::duration_cast<interfaces::Duration>(*remaining));
        if (!m_monitorDeadline || deadline < *m_monitorDeadline)
        {
            m_monitorDeadline = deadline;
            m_deadlinesChanged.notify_one();
        }
    }

    /** @brief Calls the terminal-transition function, before the publication gate closes. Caller holds m_mutex. */
    void _terminalTransition() noexcept
    {
        if (m_onTerminal)
        {
            m_onTerminal();
        }
    }

    /** @brief Release all lifecycle, progress and deadline waiters after stop or failure. Caller holds m_mutex. */
    void _notifyTerminal()
    {
        m_changed.notify_all();
        m_progressChanged.notify_all();
        m_deadlinesChanged.notify_one();
    }

    void _failLocked(interfaces::Status error)
    {
        m_run.fail(std::move(error));
        _terminalTransition();
        m_publication.close();
        _notifyTerminal();
    }

    void _monitor()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        while (!m_run.isTerminal())
        {
            const auto now = Clock::now();
            std::optional<Clock::duration> next;
            for (const auto& item : m_participants)
            {
                const auto& participant = item.second;
                const bool startup = !participant.declared;
                const auto& clock = startup ? participant.startup : participant.activation;
                if (clock.isExpired(now))
                {
                    _failLocked(interfaces::Status{
                        interfaces::StatusCode::eTimeout,
                        "Participant '" + item.first +
                            (startup ? "' did not declare initial progress" : "' did not complete its activation"),
                        { { "participant", item.first },
                          { "phase", std::string(startup ? "startup" : "activation") },
                          { "timeout_ns", (startup ? m_startupTimeout : m_activationTimeout).count() } } });
                    lock.unlock();
                    _closeBackendWaits();
                    return;
                }
                const auto remaining = clock.remaining(now);
                if (remaining && (!next || *remaining < *next))
                {
                    next = remaining;
                }
            }
            m_monitorDeadline = next ? std::optional<Clock::time_point>(interfaces::details::saturatedDeadline(
                                           std::chrono::duration_cast<interfaces::Duration>(*next))) :
                                       std::nullopt;
            if (m_monitorDeadline)
            {
                const auto deadline = *m_monitorDeadline;
                m_deadlinesChanged.wait_until(lock, deadline);
            }
            else
            {
                m_deadlinesChanged.wait(lock);
            }
        }
    }

    void _closeBackendWaits() const
    {
        if (m_closeBackendWaits)
        {
            m_closeBackendWaits();
        }
    }

    static interfaces::Result<void> _unknown(const std::string& identity)
    {
        return makeError(interfaces::StatusCode::eNotFound, "Unknown participant '" + identity + "'");
    }
    interfaces::Result<void> _terminalError() const
    {
        if (m_run.getFailure())
        {
            return interfaces::Unexpected(*m_run.getFailure());
        }
        return makeError(interfaces::StatusCode::ePreconditionFailed, "Simulation stopped");
    }

    /** @brief Guards the run state, participant obligations, and monitor deadline. */
    mutable std::mutex m_mutex;
    /** @brief Lifecycle, run-change and startup waiters; activation bookkeeping does not wake them. */
    std::condition_variable m_changed;
    /** @brief Bounded callers waiting for confirmed simulation time. */
    std::condition_variable m_progressChanged;
    /** @brief The single timeout monitor waiting for a deadline or a lifecycle change. */
    std::condition_variable m_deadlinesChanged;
    /** @brief Earliest deadline the monitor is waiting for; guarded by m_mutex. */
    std::optional<Clock::time_point> m_monitorDeadline;
    /** @brief Running state most recently applied to every participant clock. */
    bool m_clocksRunning = false;
    /** @brief Lifecycle state, confirmed time, bounded target, and retained failure. */
    RunState m_run;
    /** @brief Progress obligations of each attached participant, by identity. */
    std::map<std::string, Participant> m_participants;
    /** @brief Gate that excludes publication while input leases are held; closed on stop and failure. */
    PublicationGate m_publication;
    /** @brief Startup allowance given to each participant. */
    interfaces::Duration m_startupTimeout;
    /** @brief Allowance given to each activation. */
    interfaces::Duration m_activationTimeout;
    /** @brief Function that cancels pending backend waits, or empty for none. */
    const std::function<void()> m_closeBackendWaits;
    const std::function<void()> m_onTerminal;
    /** @brief Timeout monitor thread. */
    std::thread m_monitor;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
