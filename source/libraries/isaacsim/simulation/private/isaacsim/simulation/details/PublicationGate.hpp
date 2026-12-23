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

#include <cassert>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>

namespace isaacsim
{
namespace simulation
{
namespace details
{

/** @brief Synchronization state shared by a PublicationGate and its leases. */
struct PublicationGateState
{
    /** @brief Guards every other member. */
    std::mutex mutex;
    /** @brief Signaled when a lease is released or the gate closes. */
    std::condition_variable changed;
    /** @brief Number of outstanding input leases. */
    size_t inputs = 0;
    /** @brief True while a publication lease is outstanding. */
    bool publishing = false;
    /** @brief Number of acquirePublication() calls waiting for their lease, which outside input leases yield to. */
    size_t waitingPublications = 0;
    /** @brief True once the gate has been closed to new leases. */
    bool closed = false;
};

/**
 * @brief Excludes publication while consumers still hold input leases, and the reverse.
 * @details Input leases are shared: any number may be outstanding while no publication lease is. A publication
 * lease is exclusive: it requires that no input lease and no other publication lease is outstanding. Callers
 * that hold an input lease must release it before waiting for a publication lease, or the wait never ends.
 * The gate does not decide which activation or publication is due. No caller code runs while the gate's mutex
 * is held. Closing the gate refuses all further leases but does not wait for outstanding ones.
 *
 * A waiting publication goes before new outside input leases (acquireOutsideInput(), tryAcquireOutsideInput()), the
 * leases of calls that use the stage outside the simulation's activations; it still waits for the input leases already
 * held. Other input leases (acquireInput(), tryAcquireInput()) enter while a publication waits: activation admission
 * takes them holding the scheduler's mutex, which a lease holder may need before it can release its lease, and a
 * caller that already holds an input lease must not wait for a publication that waits for that lease.
 */
class PublicationGate
{
public:
    /**
     * @brief Move-only token for either an input lease or the publication lease.
     * @details Releasing a lease more than once has no further effect. A lease is released on destruction and
     * remains valid after the gate is closed or destroyed.
     */
    class Lease
    {
    public:
        /** @brief Leases are not copyable. */
        Lease(const Lease&) = delete;
        /** @brief Leases are not copyable. */
        Lease& operator=(const Lease&) = delete;
        /**
         * @brief Take over another lease.
         * @param[in,out] other Lease to take over; it holds nothing afterwards.
         */
        Lease(Lease&& other) noexcept : m_state(std::move(other.m_state)), m_publication(other.m_publication)
        {
        }
        /**
         * @brief Release this lease, then take over another lease.
         * @param[in,out] other Lease to take over; it holds nothing afterwards.
         * @return This lease.
         */
        Lease& operator=(Lease&& other) noexcept
        {
            if (this != &other)
            {
                release();
                m_state = std::move(other.m_state);
                m_publication = other.m_publication;
            }
            return *this;
        }
        /** @brief Release the lease if it is still held. */
        ~Lease()
        {
            release();
        }

        /**
         * @brief Release the lease and wake waiting acquirers.
         * @details Does nothing if the lease was already released or moved from.
         */
        void release()
        {
            auto state = std::move(m_state);
            if (!state)
            {
                return;
            }
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                if (m_publication)
                {
                    assert(state->publishing);
                    state->publishing = false;
                }
                else
                {
                    assert(state->inputs > 0);
                    --state->inputs;
                }
            }
            state->changed.notify_all();
        }

    private:
        friend class PublicationGate;
        Lease(std::shared_ptr<PublicationGateState> state, bool publication)
            : m_state(std::move(state)), m_publication(publication)
        {
        }
        /** @brief State of the gate the lease is held on, or null once released or moved from. */
        std::shared_ptr<PublicationGateState> m_state;
        /** @brief True for a publication lease, false for an input lease. */
        bool m_publication;
    };

    /** @brief Construct an open gate with no outstanding leases. */
    PublicationGate() : m_state(std::make_shared<PublicationGateState>())
    {
    }
    /** @brief The gate is not copyable. */
    PublicationGate(const PublicationGate&) = delete;
    /** @brief The gate is not copyable. */
    PublicationGate& operator=(const PublicationGate&) = delete;
    /** @brief Close the gate. Outstanding leases remain valid. */
    ~PublicationGate()
    {
        close();
    }

    /**
     * @brief Acquire a shared input lease, waiting while a publication lease is outstanding.
     * @return The lease, or an empty optional if the gate is closed.
     */
    std::optional<Lease> acquireInput()
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        state->changed.wait(lock, [&] { return state->closed || !state->publishing; });
        if (state->closed)
        {
            return std::nullopt;
        }
        ++state->inputs;
        return Lease(std::move(state), false);
    }

    /**
     * @brief Acquire a shared input lease, waiting through @p wait while a publication lease is outstanding.
     * @tparam Wait Callable as `bool(std::condition_variable&, std::unique_lock<std::mutex>&, const Ready&)`.
     * @param[in,out] wait Waits on the gate's condition variable, with its lock held, until the given condition holds
     * and returns true, or gives up and returns false; it may release the lock meanwhile.
     * @return The lease, or an empty optional if the gate is closed or @p wait gave up.
     */
    template <class Wait>
    std::optional<Lease> acquireInput(Wait& wait)
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        if (!wait(state->changed, lock, [&] { return state->closed || !state->publishing; }) || state->closed)
        {
            return std::nullopt;
        }
        ++state->inputs;
        return Lease(std::move(state), false);
    }

    /**
     * @brief Acquire a shared input lease without waiting.
     * @return The lease, or an empty optional if a publication lease is outstanding or the gate is closed.
     */
    std::optional<Lease> tryAcquireInput()
    {
        auto state = m_state;
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->closed || state->publishing)
        {
            return std::nullopt;
        }
        ++state->inputs;
        return Lease(std::move(state), false);
    }

    /**
     * @brief Acquire a shared input lease for a call outside the simulation's activations, waiting through @p wait
     * while a publication lease is outstanding or waited for, so that callers taking leases back to back cannot hold a
     * publication off.
     * @tparam Wait Callable as for acquireInput(Wait&).
     * @param[in,out] wait Waits as for acquireInput(Wait&).
     * @return The lease, or an empty optional if the gate is closed or @p wait gave up.
     */
    template <class Wait>
    std::optional<Lease> acquireOutsideInput(Wait& wait)
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        if (!wait(state->changed, lock,
                  [&] { return state->closed || (!state->publishing && state->waitingPublications == 0); }) ||
            state->closed)
        {
            return std::nullopt;
        }
        ++state->inputs;
        return Lease(std::move(state), false);
    }

    /**
     * @brief Acquire a shared input lease for a call outside the simulation's activations without waiting.
     * @return The lease, or an empty optional if a publication lease is outstanding or waited for, or the gate is
     * closed.
     */
    std::optional<Lease> tryAcquireOutsideInput()
    {
        auto state = m_state;
        std::lock_guard<std::mutex> lock(state->mutex);
        if (state->closed || state->publishing || state->waitingPublications != 0)
        {
            return std::nullopt;
        }
        ++state->inputs;
        return Lease(std::move(state), false);
    }

    /**
     * @brief Wait until no publication lease is outstanding, without taking a lease.
     * @details After close() no new publication lease can be taken, so a caller that finds the gate closed waits
     * here for a publication that began before closing.
     */
    void waitForPublication()
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        state->changed.wait(lock, [&] { return !state->publishing; });
    }

    /**
     * @brief Wait through @p wait until no publication lease is outstanding, without taking a lease.
     * @tparam Wait Callable as for acquireInput(Wait&).
     * @param[in,out] wait Waits as for acquireInput(Wait&).
     * @return True once no publication lease is outstanding; false if @p wait gave up.
     */
    template <class Wait>
    bool waitForPublication(Wait& wait)
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        return wait(state->changed, lock, [&] { return !state->publishing; });
    }

    /**
     * @brief Acquire the publication lease, waiting until every input lease and any other publication lease
     * has been released.
     * @details While it waits, new outside input leases wait for it (acquireOutsideInput()).
     * @return The lease, or an empty optional if the gate is closed.
     */
    std::optional<Lease> acquirePublication()
    {
        auto state = m_state;
        std::unique_lock<std::mutex> lock(state->mutex);
        // Counted for as long as the wait lasts, under the gate's mutex, however it ends.
        struct Waiting
        {
            PublicationGateState& state;
            explicit Waiting(PublicationGateState& waiting) : state(waiting)
            {
                ++state.waitingPublications;
            }
            ~Waiting()
            {
                --state.waitingPublications;
            }
            Waiting(const Waiting&) = delete;
            Waiting& operator=(const Waiting&) = delete;
        };
        {
            const Waiting waiting(*state);
            state->changed.wait(lock, [&] { return state->closed || (state->inputs == 0 && !state->publishing); });
        }
        if (state->closed)
        {
            return std::nullopt;
        }
        state->publishing = true;
        return Lease(std::move(state), true);
    }

    /**
     * @brief Refuse all further leases and wake every waiting acquirer.
     * @details Does not wait for outstanding leases. Waiting acquirers return an empty optional.
     */
    void close()
    {
        const auto state = m_state;
        {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->closed = true;
        }
        state->changed.notify_all();
    }

private:
    /** @brief Shared state, also held by outstanding leases. */
    std::shared_ptr<PublicationGateState> m_state;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
