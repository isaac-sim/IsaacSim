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

#include <cassert>
#include <chrono>
#include <optional>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Tracks the running wall time of one ready activation to enforce a participant progress timeout.
 * @details Calls must be serialized by the owner together with its lifecycle state. Call begin() only once
 * scheduling and input gates allow the activation to run. Idle reactive participants are not ready and have
 * no deadline. Time spent ePaused is not charged; leaving ePaused resumes the existing allowance. The class
 * only measures elapsed running time. The owner decides what an expired deadline means.
 */
class ActivationDeadline
{
public:
    /** @brief Monotonic clock used for all deadline accounting. */
    using Clock = std::chrono::steady_clock;
    /** @brief Time point type of Clock. */
    using TimePoint = Clock::time_point;

    /**
     * @brief Construct a deadline with the given timeout.
     * @param[in] timeout Positive allowance of running wall time for one activation.
     * @pre timeout is greater than zero; this is asserted in debug builds only.
     */
    explicit ActivationDeadline(interfaces::Duration timeout) : m_timeout(timeout)
    {
        assert(timeout > interfaces::Duration::zero());
    }

    /**
     * @brief Begin timing a newly ready activation.
     * @param[in] now Current time, taken as the start of the first running interval.
     * @pre No activation is currently being timed; this is asserted in debug builds only.
     */
    void begin(TimePoint now)
    {
        assert(!m_active);
        m_active = true;
        m_elapsed = Clock::duration::zero();
        m_startedAt = now;
    }

    /**
     * @brief Complete the current activation and clear its elapsed time.
     * @details An idle participant has no deadline.
     */
    void complete()
    {
        m_active = false;
        m_elapsed = Clock::duration::zero();
    }

    /**
     * @brief Record whether the simulation is eRunning, so that only running time is charged.
     * @details Time spent ePaused is not charged. Repeating the current state has no effect.
     * @param[in] running True if the simulation is eRunning, false if it is not.
     * @param[in] now Current time at which the state changes.
     */
    void setRunning(bool running, TimePoint now)
    {
        if (running == m_running)
        {
            return;
        }
        if (m_active && m_running)
        {
            m_elapsed += now - m_startedAt;
        }
        m_running = running;
        m_startedAt = now;
    }

    /**
     * @brief Report whether the current activation has used up its allowance.
     * @details An activation that exhausts its allowance remains expired while paused.
     * @param[in] now Current time.
     * @return True if an activation is being timed and its charged running time has reached the timeout.
     */
    bool isExpired(TimePoint now) const
    {
        return m_active && _elapsed(now) >= m_timeout;
    }

    /**
     * @brief Return the wall time until the current activation expires.
     * @details Expiration is reported by isExpired(); this value is only a wait hint. A paused,
     * exhausted activation remains expired although no further wall time is charged.
     * @param[in] now Current time.
     * @return The remaining running time (zero once exhausted), or an empty optional when no activation is
     * being timed or the simulation is not running.
     */
    std::optional<Clock::duration> remaining(TimePoint now) const
    {
        if (!m_active || !m_running)
        {
            return std::nullopt;
        }
        const auto elapsed = _elapsed(now);
        if (elapsed >= m_timeout)
        {
            return Clock::duration::zero();
        }
        // Rounding up keeps a coarser steady_clock from waking before the nanosecond
        // timeout is actually due. The owner also rechecks expiry after wakeup.
        return std::chrono::ceil<Clock::duration>(m_timeout - elapsed);
    }

private:
    Clock::duration _elapsed(TimePoint now) const
    {
        return m_elapsed + (m_active && m_running ? now - m_startedAt : Clock::duration::zero());
    }

    /** @brief Running wall time allowed for one activation. */
    interfaces::Duration m_timeout;
    /** @brief Running time charged to the current activation before m_startedAt. */
    Clock::duration m_elapsed{};
    /** @brief Start of the current running interval. */
    TimePoint m_startedAt{};
    /** @brief True while an activation is being timed. */
    bool m_active = false;
    /** @brief True while the simulation is eRunning, so that elapsed time is charged. */
    bool m_running = false;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
