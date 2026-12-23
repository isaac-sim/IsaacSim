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

#include "isaacsim/common/array/Export.h"

#include <cstdint>
#include <initializer_list>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

/**
 * @file Axes.hpp
 * @brief The axis argument that the reductions and `transpose()` in Functions.hpp take, after NumPy's
 *        `axis` and `axes` arguments.
 */

namespace isaacsim
{
namespace common
{
namespace array
{

namespace details
{

/**
 * @class AxisIndex
 * @brief One axis index of an @ref isaacsim::common::array::Axes list, converted implicitly from any
 *        integral type.
 * @details
 * Lets a braced axis list mix integral types, such as `{ count - 1, 0 }` with a `size_t` count,
 * without casting each entry. `bool`, floating-point, and enumeration values do not convert.
 */
class AxisIndex
{
public:
    /**
     * @brief Converts an integral axis index to a signed 64-bit index.
     * @tparam T An integral type other than `bool`.
     * @param[in] value The axis index; a negative index counts from the last axis.
     * @throws std::overflow_error if @p value is unsigned and exceeds the largest `int64_t`.
     */
    template <typename T, typename = std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>>>
    AxisIndex(T value) : m_value(static_cast<int64_t>(value))
    {
        if constexpr (std::is_unsigned_v<T> && sizeof(T) >= sizeof(int64_t))
        {
            if (value > static_cast<T>(std::numeric_limits<int64_t>::max()))
            {
                throw std::overflow_error("Axis " + std::to_string(value) + " exceeds the int64 range");
            }
        }
    }

    /**
     * @brief Returns the axis index.
     * @return The axis index as a signed 64-bit integer.
     */
    int64_t value() const noexcept
    {
        return m_value;
    }

private:
    int64_t m_value;
};

} // namespace details

/**
 * @class Axes
 * @brief Axis indices for reductions and `transpose()`, after NumPy's `axis` and `axes` arguments.
 * @details
 * Converts implicitly from each spelling of NumPy's `axis`, so a call reads like its NumPy
 * counterpart without nested braces. For a reduction:
 *
 * | Argument                    | NumPy       | Reduces                |
 * | --------------------------- | ----------- | ---------------------- |
 * | `std::nullopt` or `{}`      | `None`      | every axis             |
 * | `1` or `{1}`                | `1`         | axis 1                 |
 * | `{0, 2}`                    | `(0, 2)`    | axes 0 and 2           |
 * | `std::vector<int64_t>{}`    | `()`        | no axis                |
 *
 * For `transpose()`, a list such as `{1, 0}` is the permutation and `std::nullopt` reverses the
 * axes; a bare integer is the one-entry permutation of a 1-D operand.
 *
 * A single axis or a braced entry may have any integral type except `bool`, so `sum(a, true)`, meant
 * as `keepdims`, does not compile. A `std::vector` of any such type, or a
 * `std::optional<std::vector<int64_t>>`, also converts, so an axis list computed at run time passes
 * straight through. Beyond the integer
 * range check, the entries are not validated here: the function that takes them resolves negative
 * entries and rejects out-of-range or repeated ones.
 */
class ISAACSIM_COMMON_ARRAY_API Axes
{
public:
    /** @brief Selects every axis, like `std::nullopt`. */
    Axes() noexcept = default;

    /** @brief Selects every axis, as `axis=None` does in NumPy. */
    Axes(std::nullopt_t) noexcept
    {
    }

    /**
     * @brief Selects a single axis.
     * @tparam T An integral type other than `bool`.
     * @param[in] axis Axis index; a negative index counts from the last axis.
     * @throws std::overflow_error if @p axis is unsigned and exceeds the largest `int64_t`.
     */
    template <typename T, typename = std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool>>>
    Axes(T axis) : m_axes(std::vector<int64_t>{ details::AxisIndex(axis).value() })
    {
    }

    /**
     * @brief Selects the listed axes, such as `{0, 2}`.
     * @param[in] axes Axis indices of any integral types, in any order; negative indices count from
     *                 the last axis.
     * @throws std::overflow_error if an unsigned entry exceeds the largest `int64_t`.
     */
    Axes(std::initializer_list<details::AxisIndex> axes);

    /**
     * @brief Selects the listed axes; an empty vector selects none.
     * @param[in] axes Axis indices in any order; negative indices count from the last axis.
     */
    Axes(std::vector<int64_t> axes) noexcept;

    /**
     * @brief Selects the listed axes from a vector of another integral type, such as `int` or
     *        `size_t`; an empty vector selects none.
     * @tparam T An integral type other than `bool` and `int64_t`.
     * @param[in] axes Axis indices in any order; negative indices count from the last axis.
     * @throws std::overflow_error if an unsigned entry exceeds the largest `int64_t`.
     */
    template <typename T,
              typename = std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, int64_t>>>
    Axes(const std::vector<T>& axes) : m_axes(std::in_place)
    {
        m_axes->reserve(axes.size());
        for (const T axis : axes)
        {
            m_axes->push_back(details::AxisIndex(axis).value());
        }
    }

    /**
     * @brief Selects the listed axes, or every axis when @p axes holds no value.
     * @param[in] axes Axis indices, or `std::nullopt` for every axis.
     */
    Axes(std::optional<std::vector<int64_t>> axes) noexcept;

    /**
     * @brief Returns the selected axes.
     * @return The listed axis indices as given, or `std::nullopt` when every axis is selected.
     */
    const std::optional<std::vector<int64_t>>& values() const noexcept;

private:
    std::optional<std::vector<int64_t>> m_axes;
};

} // namespace array
} // namespace common
} // namespace isaacsim
