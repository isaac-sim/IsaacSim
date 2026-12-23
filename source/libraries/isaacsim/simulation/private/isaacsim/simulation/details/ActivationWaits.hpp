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
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Completes pending asynchronous waits from one dispatcher thread driven by notifications.
 * @details One dispatcher thread serves all registered waits. It sleeps until notify() is called or the nearest
 * wait deadline passes; it does not poll. Each wait is a probe
 * that returns an empty optional while pending and a result once complete. A wait whose budget expires
 * completes with eTimeout. A probe that throws completes with eInternalError. Probes must return immediately
 * and completion callbacks must be short. Neither runs while the internal registry mutex is held.
 */
class ActivationWaits
{
public:
    /** @brief Construct the waits registry and start its dispatcher thread. */
    ActivationWaits() : m_state(std::make_shared<State>()), m_worker([state = m_state] { _run(state); })
    {
    }
    /**
     * @brief Close the registry and join the dispatcher thread.
     * @details If destroyed from one of its own completion callbacks, the dispatcher is detached instead.
     */
    ~ActivationWaits()
    {
        close();
        if (m_worker.joinable())
        {
            m_worker.detach(); // Destruction from this dispatcher's own callback.
        }
    }
    /** @brief The registry is not copyable. */
    ActivationWaits(const ActivationWaits&) = delete;
    /** @brief The registry is not copyable. */
    ActivationWaits& operator=(const ActivationWaits&) = delete;

    /**
     * @brief Register a wait that completes when its probe yields a result.
     * @details The completion is called at most once, on the dispatcher thread, with the probe result, an
     * eTimeout failure when the budget expires, or the terminal result passed to close() once the registry is
     * closed. If the registry is already closed, the completion is called immediately on the calling thread
     * with the terminal result. Destroying the returned handle cancels the wait and blocks until a callback in
     * progress on another thread returns.
     * @param[in] probe Function polled on the dispatcher thread. It returns an empty optional while the wait is
     * pending, or the result that completes it.
     * @param[in] budget Maximum wall time the wait may remain pending, or an empty optional for no limit.
     * @param[in] completion Function called with the final result.
     * @param[in] finishAfterCancellation If true, cancelling the handle suppresses the completion callback but
     * the probe keeps running until it yields a result. If false, cancelling also discards the probe.
     * @return A handle that cancels the wait when cancelled or destroyed.
     */
    std::unique_ptr<interfaces::IWaitHandle> add(std::function<std::optional<interfaces::Result<bool>>()> probe,
                                                 std::optional<interfaces::Duration> budget,
                                                 std::function<void(interfaces::Result<bool>)> completion,
                                                 bool finishAfterCancellation = false)
    {
        auto entry = std::make_shared<Entry>();
        entry->finishAfterCancellation = finishAfterCancellation;
        entry->probe = std::move(probe);
        entry->completion = std::move(completion);
        entry->deadline = budget ? interfaces::details::saturatedDeadline(*budget) : Clock::time_point::max();
        auto registration = std::make_unique<Registration>(m_state, entry);
        std::unique_lock<std::mutex> lock(m_state->mutex);
        if (m_state->closed)
        {
            auto terminal = m_state->terminal;
            entry->cancelled = true;
            lock.unlock();
            entry->completion(std::move(terminal));
        }
        else
        {
            m_state->entries.push_back(entry);
            ++m_state->generation;
            m_state->changed.notify_all();
        }
        return registration;
    }

    /** @brief Wake the dispatcher to recheck pending waits after readiness has changed. */
    void notify()
    {
        std::lock_guard<std::mutex> lock(m_state->mutex);
        ++m_state->generation;
        m_state->changed.notify_all();
    }

    /**
     * @brief Complete all pending waits with a terminal result, stop dispatching, and join the dispatcher.
     * @details Only the first call sets the terminal result. A call from inside a completion callback does not
     * join, to avoid waiting on itself.
     * @param[in] terminal Result passed to the completion of every wait that is still pending.
     * @param[in] resolvePending Evaluate pending probes once before using the terminal fallback. When closing
     * from a callback, their results are captured before returning, so probes may borrow an owner destroyed by
     * that callback. Completions must then use only their supplied result, not that borrowed owner.
     */
    void close(interfaces::Result<bool> terminal = false, bool resolvePending = false)
    {
        {
            std::unique_lock<std::mutex> lock(m_state->mutex);
            if (!m_state->closed)
            {
                m_state->terminal = std::move(terminal);
                m_state->resolvePending = resolvePending;
            }
            m_state->closed = true;
            ++m_state->generation;
            if (m_state->dispatcher == std::this_thread::get_id())
            {
                if (m_state->resolvePending)
                {
                    // The current callback may destroy the probes' owner before this dispatcher resumes.
                    // Capture every remaining outcome now, without delivering another callback recursively.
                    const auto entries = m_state->entries;
                    for (const auto& entry : entries)
                    {
                        if (entry->cancelled || entry->busy || entry->closedOutcome)
                        {
                            continue;
                        }
                        auto probe = entry->probe;
                        lock.unlock();
                        auto outcome = _probe(probe);
                        lock.lock();
                        entry->closedOutcome = outcome ? std::move(*outcome) : m_state->terminal;
                    }
                }
                return;
            }
        }
        m_state->changed.notify_all();
        // Reentrant close from a completion must not wait on itself or on a
        // concurrent close that is already joining this dispatcher.
        std::lock_guard<std::mutex> join(m_joinMutex);
        if (m_worker.joinable())
        {
            m_worker.join();
        }
    }

private:
    using Clock = std::chrono::steady_clock;
    struct Entry
    {
        std::function<std::optional<interfaces::Result<bool>>()> probe;
        std::function<void(interfaces::Result<bool>)> completion;
        Clock::time_point deadline;
        bool cancelled = false;
        bool callbackCancelled = false;
        bool finishAfterCancellation = false;
        bool busy = false;
        std::optional<interfaces::Result<bool>> closedOutcome;
    };
    struct State
    {
        std::mutex mutex;
        std::condition_variable changed;
        std::vector<std::shared_ptr<Entry>> entries;
        uint64_t generation = 0;
        bool closed = false;
        bool resolvePending = false;
        interfaces::Result<bool> terminal = false;
        std::thread::id dispatcher;
    };

    // Cancels its entry on destruction, synchronizing with any callback in progress.
    class Registration final : public interfaces::IWaitHandle
    {
    public:
        Registration(std::shared_ptr<State> state, std::shared_ptr<Entry> entry)
            : m_state(std::move(state)), m_entry(std::move(entry))
        {
        }
        ~Registration() override
        {
            cancel();
        }
        void cancel() noexcept override
        {
            std::unique_lock<std::mutex> lock(m_state->mutex);
            m_entry->callbackCancelled = true;
            if (!m_entry->finishAfterCancellation)
            {
                m_entry->cancelled = true;
            }
            ++m_state->generation;
            m_state->changed.notify_all();
            if (m_state->dispatcher != std::this_thread::get_id())
            {
                m_state->changed.wait(lock, [&] { return !m_entry->busy; });
            }
            if (!m_entry->busy)
            {
                auto probe = m_entry->cancelled ? std::move(m_entry->probe) : decltype(m_entry->probe){};
                auto completion = std::move(m_entry->completion);
                lock.unlock();
                // Captured objects may cancel another registration on destruction.
                // Release them outside the registry mutex as well.
                probe = {};
                completion = {};
            }
        }

    private:
        std::shared_ptr<State> m_state;
        std::shared_ptr<Entry> m_entry;
    };

    /** @brief Evaluate a nonblocking probe and contain its standard exceptions. */
    static std::optional<interfaces::Result<bool>> _probe(
        const std::function<std::optional<interfaces::Result<bool>>()>& probe)
    {
        try
        {
            return probe();
        }
        catch (const std::exception& error)
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, error.what() });
        }
    }

    static void _run(const std::shared_ptr<State>& state)
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        state->dispatcher = std::this_thread::get_id();
        for (;;)
        {
            const auto generation = state->generation;
            const auto entries = state->entries;
            auto deadline = Clock::time_point::max();
            for (const auto& entry : entries)
            {
                if (entry->cancelled)
                {
                    continue;
                }
                entry->busy = true;
                const bool closed = state->closed;
                const bool evaluate = !closed || (state->resolvePending && !entry->closedOutcome);
                const auto terminal = state->terminal;
                std::optional<interfaces::Result<bool>> result = entry->closedOutcome ? entry->closedOutcome : terminal;
                lock.unlock();
                if (evaluate)
                {
                    result = _probe(entry->probe);
                    if (closed && !result)
                    {
                        result = terminal;
                    }
                }
                lock.lock();
                if (!result && Clock::now() >= entry->deadline)
                {
                    result = interfaces::Unexpected(
                        interfaces::Status{ interfaces::StatusCode::eTimeout, "Backend wait budget expired" });
                }
                if (!entry->cancelled && result)
                {
                    entry->cancelled = true;
                    auto completion = std::move(entry->completion);
                    const bool callbackCancelled = entry->callbackCancelled;
                    lock.unlock();
                    if (completion && !callbackCancelled)
                    {
                        completion(std::move(*result));
                    }
                    completion = {};
                    lock.lock();
                }
                if (entry->cancelled || entry->callbackCancelled)
                {
                    auto probe = entry->cancelled ? std::move(entry->probe) : decltype(entry->probe){};
                    auto completion = std::move(entry->completion);
                    lock.unlock();
                    probe = {};
                    completion = {};
                    lock.lock();
                }
                if (!entry->cancelled)
                {
                    deadline = std::min(deadline, entry->deadline);
                }
                entry->busy = false;
                state->changed.notify_all();
            }
            state->entries.erase(std::remove_if(state->entries.begin(), state->entries.end(),
                                                [](const auto& entry) { return entry->cancelled; }),
                                 state->entries.end());
            if (state->closed && state->entries.empty())
            {
                return;
            }
            const auto notified = [&] { return state->generation != generation; };
            // An infinite timed wait can overflow the standard library's
            // steady-to-system clock conversion. Use an untimed wait instead.
            if (deadline == Clock::time_point::max())
            {
                state->changed.wait(lock, notified);
            }
            else
            {
                state->changed.wait_until(lock, deadline, notified);
            }
        }
    }

    std::shared_ptr<State> m_state;
    std::thread m_worker;
    std::mutex m_joinMutex;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
