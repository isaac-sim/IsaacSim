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

#include <cmath>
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

/** @brief Largest denominator considered when converting a rate in Hz to an exact fraction. */
constexpr uint64_t g_kMaxRateDenominator = 1'000'000;
/** @brief Highest rate in Hz, one activation per nanosecond, matching the cadence's minimum interval. */
constexpr double g_kMaxRateHz = 1e9;
/** @brief Relative difference, a few units of double precision, within which a fraction equals the rate. */
constexpr double g_kRateRelativeTolerance = 4 * std::numeric_limits<double>::epsilon();
/** @brief Bound on continued-fraction terms; denominators grow at least like Fibonacci numbers. */
constexpr int g_kMaxRateTerms = 64;

/**
 * @brief Convert a rate in Hz to the exact fraction it represents, such as 12.34 to 617/50.
 * @details Returns a fraction whose denominator is at most g_kMaxRateDenominator and whose value equals @p hz
 * within a relative tolerance of g_kRateRelativeTolerance. Decimal rates with up to six decimal places convert
 * exactly. Values that only approximate such a fraction, such as 59.999999999999, are rejected, not rounded.
 * @param[in] hz Rate in Hz.
 * @return The exact rate, or no value if @p hz is not finite and positive, exceeds
 * g_kMaxRateHz, or equals no fraction within the denominator limit.
 */
inline std::optional<interfaces::RationalRate> convertHzToRationalRate(double hz)
{
    if (!std::isfinite(hz) || hz <= 0 || hz > g_kMaxRateHz)
    {
        return std::nullopt;
    }
    // Convergents h/k of the continued fraction, seeded with h(-2)/k(-2) = 0/1 and h(-1)/k(-1) = 1/0.
    uint64_t previousNumerator = 0;
    uint64_t numerator = 1;
    uint64_t previousDenominator = 1;
    uint64_t denominator = 0;
    double remainder = hz;
    for (int term = 0; term < g_kMaxRateTerms; ++term)
    {
        const double whole = std::floor(remainder);
        // Stop before the next denominator would exceed the limit; this also bounds every
        // product below, and rejects an infinite remainder from a tiny fractional part.
        if (denominator != 0 &&
            whole > static_cast<double>(g_kMaxRateDenominator - previousDenominator) / static_cast<double>(denominator))
        {
            return std::nullopt;
        }
        const auto coefficient = static_cast<uint64_t>(whole);
        const uint64_t nextNumerator = coefficient * numerator + previousNumerator;
        const uint64_t nextDenominator = coefficient * denominator + previousDenominator;
        previousNumerator = numerator;
        numerator = nextNumerator;
        previousDenominator = denominator;
        denominator = nextDenominator;
        const double value = static_cast<double>(numerator) / static_cast<double>(denominator);
        if (std::fabs(value - hz) <= g_kRateRelativeTolerance * hz)
        {
            return interfaces::RationalRate{ numerator, denominator };
        }
        const double fraction = remainder - whole;
        if (fraction <= 0)
        {
            return std::nullopt;
        }
        remainder = 1.0 / fraction;
    }
    return std::nullopt;
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
