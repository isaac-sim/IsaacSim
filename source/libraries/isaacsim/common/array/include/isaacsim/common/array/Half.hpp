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

#include <cstdint>
#include <cstring>
#include <type_traits>

#if defined(__CUDACC__)
// Conversions also run inside the CUDA cast kernel.
#    define ISAACSIM_COMMON_ARRAY_HOST_DEVICE __host__ __device__
#else
#    define ISAACSIM_COMMON_ARRAY_HOST_DEVICE
#endif

namespace isaacsim
{
namespace common
{
namespace array
{

/**
 * @class Half
 * @brief IEEE 754 half-precision (binary16) value, stored as its 16-bit pattern.
 * @details
 * Half is a storage type: arrays of it can be created, copied, moved between devices, exchanged through
 * DLPack and cast to and from every other element type, but arithmetic is not defined on it. Conversions to half
 * round to nearest, ties to even, from double as well as single precision. Values beyond the half range become
 * infinities, and NaNs stay NaNs.
 */
struct Half
{
    /**
     * @brief The binary16 bit pattern; zero by default.
     */
    uint16_t bits = 0;

    /** @brief Constructs positive zero. */
    constexpr Half() = default;

    /**
     * @brief Converts an arithmetic value to the nearest half-precision value.
     * @details `long double` is not accepted: rounding it through double would round twice where it is wider.
     * @tparam T Arithmetic type of @p value, other than `long double`.
     * @param[in] value Value to convert.
     */
    template <typename T, std::enable_if_t<std::is_arithmetic_v<T> && !std::is_same_v<T, long double>, int> = 0>
    ISAACSIM_COMMON_ARRAY_HOST_DEVICE explicit Half(T value)
        : bits(std::is_same_v<T, double> ? fromDouble(static_cast<double>(value)) : fromFloat(static_cast<float>(value)))
    {
    }

    /**
     * @brief Converts to an arithmetic type through single precision.
     * @tparam T Arithmetic type to convert to.
     * @return The converted value.
     */
    template <typename T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0>
    ISAACSIM_COMMON_ARRAY_HOST_DEVICE explicit operator T() const
    {
        return static_cast<T>(toFloat(bits));
    }

    /**
     * @brief Creates a half-precision value from its bit pattern.
     * @param[in] pattern binary16 bit pattern.
     * @return The value with that pattern.
     */
    static constexpr ISAACSIM_COMMON_ARRAY_HOST_DEVICE Half fromBits(uint16_t pattern)
    {
        Half result;
        result.bits = pattern;
        return result;
    }

    /**
     * @brief Rounds a single-precision value to the nearest binary16 pattern, ties to even.
     * @param[in] value Value to convert.
     * @return The binary16 bit pattern.
     */
    static ISAACSIM_COMMON_ARRAY_HOST_DEVICE uint16_t fromFloat(float value)
    {
        const uint32_t word = _floatBits(value);
        const auto sign = static_cast<uint16_t>((word >> 16) & 0x8000u);
        const uint32_t exponent = word & 0x7f800000u;
        uint32_t significand = word & 0x007fffffu;
        if (exponent >= 0x47800000u)
        {
            if (exponent == 0x7f800000u && significand != 0)
            {
                // Keep the top payload bits; a payload that does not survive the shift still yields a NaN.
                uint16_t nan = static_cast<uint16_t>(0x7c00u + (significand >> 13));
                return static_cast<uint16_t>(sign | (nan == 0x7c00u ? 0x7e00u : nan));
            }
            // Infinity, or a finite value too large for half.
            return static_cast<uint16_t>(sign | 0x7c00u);
        }
        if (exponent <= 0x38000000u)
        {
            // Below the smallest normal half: a subnormal, or zero below half the smallest subnormal.
            if (exponent < 0x33000000u)
            {
                return sign;
            }
            const uint32_t shift = 113u - (exponent >> 23);
            significand = (0x00800000u + significand) >> shift;
            // Round half to even, also checking the bits the subnormal shift discarded.
            if ((significand & 0x00003fffu) != 0x00001000u || (word & 0x000007ffu) != 0)
            {
                significand += 0x00001000u;
            }
            // A carry into the exponent field yields the smallest normal, which is correct.
            return static_cast<uint16_t>(sign + (significand >> 13));
        }
        const auto halfExponent = static_cast<uint16_t>((exponent - 0x38000000u) >> 13);
        if ((significand & 0x00003fffu) != 0x00001000u)
        {
            significand += 0x00001000u;
        }
        // A carry from rounding increments the exponent, up to infinity at the top of the range.
        return static_cast<uint16_t>(sign + static_cast<uint16_t>(halfExponent + (significand >> 13)));
    }

    /**
     * @brief Rounds a double-precision value to the nearest binary16 pattern, ties to even.
     * @details Rounding to single precision first, then to half, could round twice. Rounding to single precision
     * with round-to-odd instead keeps the information a correct second rounding needs, as single precision has more
     * than two more significand bits than half.
     * @param[in] value Value to convert.
     * @return The binary16 bit pattern.
     */
    static ISAACSIM_COMMON_ARRAY_HOST_DEVICE uint16_t fromDouble(double value)
    {
        const auto single = static_cast<float>(value);
        // NaNs and exactly representable values need no correction.
        if (value != value || static_cast<double>(single) == value)
        {
            return fromFloat(single);
        }
        uint32_t word = _floatBits(single);
        // Truncate toward zero: step back when rounding went away from it, which a zero result never does.
        const double magnitude = value < 0 ? -value : value;
        const double rounded = single < 0 ? -static_cast<double>(single) : static_cast<double>(single);
        if (rounded > magnitude)
        {
            --word;
        }
        // Mark the discarded bits as nonzero in the last significand bit.
        return fromFloat(_floatFromBits(word | 1u));
    }

    /**
     * @brief Expands a binary16 pattern to the single-precision value it represents exactly.
     * @param[in] pattern binary16 bit pattern.
     * @return The value.
     */
    static ISAACSIM_COMMON_ARRAY_HOST_DEVICE float toFloat(uint16_t pattern)
    {
        const uint32_t sign = static_cast<uint32_t>(pattern & 0x8000u) << 16;
        uint32_t exponent = pattern & 0x7c00u;
        uint32_t significand = pattern & 0x03ffu;
        if (exponent == 0x7c00u)
        {
            return _floatFromBits(sign | 0x7f800000u | (significand << 13));
        }
        if (exponent != 0)
        {
            return _floatFromBits(sign | (((pattern & 0x7fffu) + 0x1c000u) << 13));
        }
        if (significand == 0)
        {
            return _floatFromBits(sign);
        }
        // Normalize a subnormal half; every one is a normal float.
        uint32_t shifts = 0;
        while ((significand & 0x0400u) == 0)
        {
            significand <<= 1;
            ++shifts;
        }
        return _floatFromBits(sign | ((113u - shifts) << 23) | ((significand & 0x03ffu) << 13));
    }

private:
    static ISAACSIM_COMMON_ARRAY_HOST_DEVICE uint32_t _floatBits(float value)
    {
#if defined(__CUDA_ARCH__)
        return __float_as_uint(value);
#else
        uint32_t word;
        std::memcpy(&word, &value, sizeof(word));
        return word;
#endif
    }

    static ISAACSIM_COMMON_ARRAY_HOST_DEVICE float _floatFromBits(uint32_t word)
    {
#if defined(__CUDA_ARCH__)
        return __uint_as_float(word);
#else
        float value;
        std::memcpy(&value, &word, sizeof(value));
        return value;
#endif
    }
};

static_assert(sizeof(Half) == 2, "Half must occupy exactly two bytes");
static_assert(std::is_trivially_copyable_v<Half>, "Half must be trivially copyable");

} // namespace array
} // namespace common
} // namespace isaacsim
