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

#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <limits>
#include <optional>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Stateful activation cadence shared by views and participants.
 * @details Only accepted activations advance this clock. An explicit interval reanchors subsequent
 * default steps; the initial activation remains time zero. Use Period for stateless time calculations.
 */
class Cadence
{
public:
    /**
     * @brief Create a cadence from an exact rate.
     * @param[in] rate Activation frequency in Hz.
     * @return The cadence, or eInvalidArgument if Period cannot represent the rate.
     */
    static interfaces::Result<Cadence> create(interfaces::RationalRate rate)
    {
        auto period = Period::create(rate);
        if (!period)
        {
            return interfaces::Unexpected(period.getError());
        }
        return Cadence(period.getValue());
    }

    /**
     * @brief Create a cadence from a fixed-rate view configuration.
     * @param[in] context View configuration providing an exact rate.
     * @return The cadence, or eInvalidArgument if the rate is missing or invalid.
     */
    static interfaces::Result<Cadence> create(const interfaces::SimulationViewContext& context)
    {
        if (!context.rate)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "A fixed-rate view requires a rate", {} });
        }
        return create(*context.rate);
    }

    /**
     * @brief Get the time of the next activation without advancing the cadence.
     * @param[in] interval Optional explicit interval after the previous activation; must be positive.
     * Validated, but otherwise ignored for the first activation.
     * @return The next activation time, or a status with StatusCode::eInvalidArgument if @p interval is not
     * positive, or eOutOfRange if the timestamp overflows.
     */
    interfaces::Result<interfaces::Timestamp> getNextTime(std::optional<interfaces::Duration> interval = {}) const
    {
        if (interval && interval->count() <= 0)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Step duration must be positive", {} });
        }
        if (m_index && interval)
        {
            if (m_time > std::numeric_limits<interfaces::Timestamp>::max() - interval->count())
            {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Participant timestamp overflow", {} });
            }
            return m_time + interval->count();
        }
        auto offset = m_period.getTimeAt(m_index);
        if (!offset)
        {
            return interfaces::Unexpected(offset.getError());
        }
        if (m_anchor > std::numeric_limits<interfaces::Timestamp>::max() - offset.getValue())
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Participant timestamp overflow", {} });
        }
        return m_anchor + offset.getValue();
    }

    /**
     * @brief Record an activation and advance the cadence.
     * @param[in] time Simulation time; zero for the first activation, then strictly increasing.
     * @param[in] explicitInterval Reanchor subsequent activations at this time after the first activation.
     * @return Success, eInvalidArgument for invalid times, or eOutOfRange if the index would overflow.
     * @details Failure leaves the cadence unchanged. Callers supply the time returned by getNextTime().
     */
    interfaces::Result<void> accept(interfaces::Timestamp time, bool explicitInterval = false)
    {
        if (m_index ? time <= m_time : time != 0)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Activation times must start at zero and increase", {} });
        }
        if (m_index == std::numeric_limits<uint64_t>::max() && !explicitInterval)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Activation index overflow", {} });
        }
        if (m_index && explicitInterval)
        {
            m_anchor = time;
            m_index = 0;
        }
        m_time = time;
        ++m_index;
        return {};
    }

    /**
     * @brief Get the shortest interval between activations.
     * @return The nominal interval truncated to nanoseconds; do not accumulate it to advance time.
     */
    interfaces::Duration getMinimumInterval() const
    {
        return m_period.getMinimumInterval();
    }

private:
    /**
     * @brief Initialize a schedule with a validated period.
     * @param[in] period Immutable activation interval.
     */
    explicit Cadence(Period period) : m_period(period)
    {
    }
    /** @brief Exact activation interval. */
    Period m_period;
    /** @brief Time of activation index zero of the current anchored sequence. */
    interfaces::Timestamp m_anchor = 0;
    /** @brief Time of the most recently accepted activation. */
    interfaces::Timestamp m_time = 0;
    /** @brief Number of activations accepted since the current anchor. */
    uint64_t m_index = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
