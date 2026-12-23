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

#include <cstdint>
#include <limits>
#include <optional>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @brief Compute anchor + floor(index * numerator / denominator), or the nearest nanosecond, without drift.
 * @details Shared body of computeAnchoredFloor() and computeAnchoredActivationTime().
 * @param[in] anchor Time of index zero.
 * @param[in] index Index counted from the anchor.
 * @param[in] numerator Numerator of the interval.
 * @param[in] denominator Denominator of the interval.
 * @param[in] nearest Whether to round the exact product to the nearest integer, half ties up, instead of down.
 * @return The result, or no value if @p denominator is zero or the result does not fit in a Timestamp.
 */
inline std::optional<interfaces::Timestamp> computeAnchoredTime(
    interfaces::Timestamp anchor, std::uint64_t index, std::uint64_t numerator, std::uint64_t denominator, bool nearest)
{
    if (denominator == 0)
    {
        return std::nullopt;
    }
    constexpr auto maximum = std::numeric_limits<interfaces::Timestamp>::max();
    // Implemented with portable 64-bit arithmetic instead of a 128-bit product.
    // Unsigned subtraction is exact here even for INT64_MIN: available headroom
    // ranges from zero through UINT64_MAX, never through a signed intermediate.
    const auto headroom = static_cast<std::uint64_t>(maximum) - static_cast<std::uint64_t>(anchor);
    const auto whole = numerator / denominator;
    const auto fraction = numerator % denominator;
    if (whole != 0 && index > headroom / whole)
    {
        return std::nullopt;
    }
    std::uint64_t offset = index * whole;
    if (fraction != 0)
    {
        const auto limit = headroom - offset;
        std::uint64_t quotient = 0;
        std::uint64_t remainder = 0;
        // Prefix long division of index*fraction: each iteration doubles the
        // previous remainder and adds fraction if the next index bit is one.
        // Compare against denominator-addend before adding, so even UINT64_MAX
        // denominators cannot overflow. No wide product or new dependency needed.
        for (int bit = 63; bit >= 0; --bit)
        {
            std::uint64_t carry = 0;
            if (remainder >= denominator - remainder)
            {
                remainder -= denominator - remainder;
                ++carry;
            }
            else
            {
                remainder += remainder;
            }
            if ((index >> bit) & 1U)
            {
                if (remainder >= denominator - fraction)
                {
                    remainder -= denominator - fraction;
                    ++carry;
                }
                else
                {
                    remainder += fraction;
                }
            }
            if (carry > limit || quotient > (limit - carry) / 2)
            {
                return std::nullopt;
            }
            quotient = 2 * quotient + carry;
        }
        offset += quotient;
        // remainder / denominator is the fraction dropped; at one half or more the nearest integer is the next one.
        if (nearest && remainder >= denominator - remainder)
        {
            if (offset == headroom)
            {
                return std::nullopt;
            }
            ++offset;
        }
    }
    if (anchor >= 0)
    {
        return anchor + static_cast<interfaces::Timestamp>(offset);
    }
    const auto magnitude = static_cast<std::uint64_t>(-(anchor + 1)) + 1;
    if (offset >= magnitude)
    {
        return static_cast<interfaces::Timestamp>(offset - magnitude);
    }
    const auto remaining = magnitude - offset;
    if (remaining == static_cast<std::uint64_t>(maximum) + 1)
    {
        return std::numeric_limits<interfaces::Timestamp>::min();
    }
    return -static_cast<interfaces::Timestamp>(remaining);
}

/**
 * @brief Compute anchor + floor(index * numerator / denominator) without drift.
 * @details The rational value numerator / denominator is evaluated exactly in unsigned 64-bit integer arithmetic.
 * The floor serves the inverse lookup of an activation index from a time, and the check that an interval is at least
 * one nanosecond. The function does not validate its arguments.
 * @param[in] anchor Value at index zero.
 * @param[in] index Index counted from the anchor.
 * @param[in] numerator Numerator of the step between indices.
 * @param[in] denominator Denominator of the step between indices.
 * @return The value, or no value if @p denominator is zero or the result does not fit in a Timestamp.
 */
inline std::optional<interfaces::Timestamp> computeAnchoredFloor(interfaces::Timestamp anchor,
                                                                 std::uint64_t index,
                                                                 std::uint64_t numerator,
                                                                 std::uint64_t denominator)
{
    return computeAnchoredTime(anchor, index, numerator, denominator, false);
}

/**
 * @brief Compute the activation time anchor + round(index * numerator / denominator) without drift.
 * @details The rational interval numerator / denominator is in nanoseconds. Only the exact product is rounded, to the
 * nearest nanosecond with half ties toward the later one, as the OV Sim rational-rate grid defines; the interval is
 * never rounded before the multiplication. The product is evaluated exactly in unsigned 64-bit integer arithmetic.
 * The function does not validate the rate, latency window or activation index.
 * @param[in] anchor Time of activation index zero.
 * @param[in] index Activation index counted from the anchor.
 * @param[in] numerator Numerator of the interval between activations, in nanoseconds.
 * @param[in] denominator Denominator of the interval between activations.
 * @return The activation time, or no value if @p denominator is zero or the result does not fit in a
 * Timestamp.
 */
inline std::optional<interfaces::Timestamp> computeAnchoredActivationTime(interfaces::Timestamp anchor,
                                                                          std::uint64_t index,
                                                                          std::uint64_t numerator,
                                                                          std::uint64_t denominator)
{
    return computeAnchoredTime(anchor, index, numerator, denominator, true);
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
