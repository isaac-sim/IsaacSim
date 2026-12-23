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
#include <isaacsim/common/interfaces/details/AnchoredCadence.hpp>

#include <cstdint>
#include <limits>
#include <numeric>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Immutable rational period for exact time and index calculations from time zero.
 * @details Validates and reduces the rate once; stores no activation history or anchor.
 */
class Period
{
public:
    /**
     * @brief Create a period from a positive exact frequency.
     * @param[in] rate Activation frequency in Hz.
     * @return The period, or eInvalidArgument if the interval cannot be represented or is below one nanosecond.
     */
    static interfaces::Result<Period> create(interfaces::RationalRate rate)
    {
        if (!rate.numerator || !rate.denominator)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Rate must be a positive rational number", {} });
        }
        const auto reduction = std::gcd(rate.numerator, rate.denominator);
        rate.numerator /= reduction;
        rate.denominator /= reduction;
        const auto divisor = std::gcd(rate.numerator, uint64_t{ 1'000'000'000 });
        const auto factor = uint64_t{ 1'000'000'000 } / divisor;
        if (rate.denominator > std::numeric_limits<uint64_t>::max() / factor)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Rate interval is not representable", {} });
        }
        Period period(rate.denominator * factor, rate.numerator / divisor);
        // The shortest gap between activations is floor(P / Q), which must be at least one nanosecond.
        const auto first = details::computeAnchoredFloor(0, 1, period.m_numerator, period.m_denominator);
        if (!first || *first <= 0)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Rate interval must be at least one nanosecond", {} });
        }
        return period;
    }

    /**
     * @brief Compute an activation timestamp from time zero: round(index * interval), half ties later.
     * @param[in] index Nonnegative activation index from time zero.
     * @return The timestamp, rounded to the nearest nanosecond, or eOutOfRange on timeline overflow.
     */
    interfaces::Result<interfaces::Timestamp> getTimeAt(uint64_t index) const
    {
        const auto time = details::computeAnchoredActivationTime(0, index, m_numerator, m_denominator);
        if (!time)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Participant timestamp overflow", {} });
        }
        return *time;
    }

    /**
     * @brief Find the first activation at or after a nonnegative timestamp.
     * @param[in] time Simulation time in nanoseconds.
     * @return Index from time zero, or eInvalidArgument for a negative time, or eOutOfRange on overflow.
     */
    interfaces::Result<uint64_t> getIndexAtOrAfter(interfaces::Timestamp time) const
    {
        if (time < 0)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "Lookup time must be nonnegative", {} });
        }
        if (time <= 0)
        {
            return uint64_t{ 0 };
        }
        const auto offset = static_cast<uint64_t>(time);
        // floor(time * Q / P) is the last index whose exact time is at or before time, so its rounded time is too;
        // the next index's rounded time is at or after it.
        auto index = details::computeAnchoredFloor(0, offset, m_denominator, m_numerator);
        if (!index)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eOutOfRange, "Activation index overflow", {} });
        }
        auto candidate = static_cast<uint64_t>(*index);
        auto activation = getTimeAt(candidate);
        if (!activation)
        {
            return interfaces::Unexpected(activation.getError());
        }
        if (activation.getValue() < time)
        {
            ++candidate;
            activation = getTimeAt(candidate);
            if (!activation)
            {
                return interfaces::Unexpected(activation.getError());
            }
        }
        return candidate;
    }

    /**
     * @brief Get the nominal interval between activations, truncated to whole nanoseconds.
     * @return The minimum interval between activations.
     */
    interfaces::Duration getMinimumInterval() const
    {
        return interfaces::Duration(static_cast<int64_t>(m_numerator / m_denominator));
    }

private:
    /**
     * @brief Store a validated, reduced interval in nanoseconds.
     * @param[in] numerator Interval numerator.
     * @param[in] denominator Interval denominator.
     */
    Period(uint64_t numerator, uint64_t denominator) : m_numerator(numerator), m_denominator(denominator)
    {
    }
    /** @brief Numerator of the interval in nanoseconds. */
    uint64_t m_numerator;
    /** @brief Denominator of the interval. */
    uint64_t m_denominator;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
