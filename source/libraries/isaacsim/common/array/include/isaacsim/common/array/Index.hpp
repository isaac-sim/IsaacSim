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
#include <initializer_list>
#include <optional>
#include <type_traits>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace array
{

class Array;

/**
 * @brief Selects a range of positions along one axis, like Python's `start:stop:step`.
 * @details
 * An omitted @ref start or @ref stop selects from the beginning or to the end of the axis. Negative
 * bounds count from the end of the axis, and bounds outside the axis are clamped to it, as in NumPy.
 * @ref step must be positive.
 */
struct Slice
{
    /**
     * @brief First selected position, or the start of the axis when omitted.
     */
    std::optional<int64_t> start;

    /**
     * @brief Position one past the last selected position, or the end of the axis when omitted.
     */
    std::optional<int64_t> stop;

    /**
     * @brief Distance between consecutive selected positions. Must be positive.
     */
    int64_t step = 1;
};

/**
 * @brief Builds a @ref Slice that selects a whole axis, like Python's `:`.
 * @return The slice.
 */
constexpr Slice slice()
{
    return Slice{};
}

/**
 * @brief Builds a @ref Slice.
 * @details `slice(1, 3)` selects `1:3`, `slice(1, std::nullopt)` selects `1:`, and
 *          `slice(std::nullopt, 3)` selects `:3`. There is no one-argument form, because Python's
 *          `slice(x)` means `:x` while a C++ reader would expect `x:`.
 * @param[in] start First selected position, or the start of the axis when `std::nullopt`.
 * @param[in] stop Position one past the last selected position, or the end of the axis when `std::nullopt`.
 * @param[in] step Distance between consecutive selected positions. Must be positive.
 * @return The slice.
 */
constexpr Slice slice(std::optional<int64_t> start, std::optional<int64_t> stop, int64_t step = 1)
{
    return Slice{ start, stop, step };
}

/**
 * @brief Stands for as many whole axes as the other index items leave unindexed, like Python's `...`.
 */
struct Ellipsis
{
};

/**
 * @brief One item of an index expression.
 * @details
 * - `int64_t` selects one position and removes the axis.
 * - @ref Slice selects a range of positions and keeps the axis.
 * - @ref Ellipsis expands to whole axes.
 * - `std::vector<int64_t>`, or a 1-D integer @ref Array, selects the listed positions along one axis.
 * - A 1-D boolean @ref Array selects the positions where it is `true` along one axis.
 * - A 0-D integer @ref Array behaves as `int64_t`.
 *
 * @note Inside a braced list, a position converts to `int64_t` only without narrowing, so `int` works
 *       but a `size_t` or `uint64_t` position needs an explicit `static_cast<int64_t>()`, and a list
 *       must be a `std::vector<int64_t>`. A single position passed on its own may have any integer type;
 *       see @ref Index.
 * @note Inside a braced list, a `bool` item converts to the position 0 or 1. It does not add an axis
 *       as in NumPy. A single `bool` passed on its own does not compile; see @ref Index.
 */
using IndexItem = std::variant<int64_t, Slice, Ellipsis, std::vector<int64_t>, Array>;

/**
 * @brief An index expression: one @ref IndexItem per indexed axis, as in NumPy's `a[i, j, ...]`.
 * @details
 * An Index converts implicitly from a braced list of items, a `std::vector` of items built at run
 * time, or a single item, so `array.at(1)`, `array.at({1, slice()})`, and `array.at({})` all name an
 * index expression. A single item of any integer type is converted to `int64_t`, so `array.at(row)`
 * works for a `size_t` `row`.
 *
 * Two forms that NumPy readers could misread do not compile: a single `bool`, which NumPy treats as a
 * new axis, and a nested braced list such as `array.at({{1, 2}})`, which would otherwise mean the two
 * positions `a[1, 2]` rather than the list `a[[1, 2]]`. Write `array.at({std::vector<int64_t>{1, 2}})`
 * for the list.
 */
class Index
{
public:
    /**
     * @brief Constructs an empty index expression, which selects the whole array, like NumPy's `a[()]`.
     */
    Index() = default;

    /**
     * @brief Constructs an index expression from a braced list of items.
     * @param[in] items One item per indexed axis.
     */
    Index(std::initializer_list<IndexItem> items);

    /**
     * @brief Constructs an index expression from items built at run time.
     * @param[in] items One item per indexed axis.
     */
    Index(std::vector<IndexItem> items);

    /**
     * @brief Rejects a nested braced list, such as `{{1, 2}}`, which would otherwise mean two positions.
     */
    Index(std::initializer_list<std::initializer_list<int64_t>>) = delete;

    /**
     * @brief Constructs an index expression with a single item.
     * @tparam Item An integer type other than `bool`, or a type that converts to @ref IndexItem.
     * @param[in] item The item.
     * @throws std::out_of_range if @p item is an unsigned integer above the `int64_t` range.
     */
    template <typename Item,
              typename =
                  std::enable_if_t<!std::is_same_v<std::decay_t<Item>, Index> && !std::is_same_v<std::decay_t<Item>, bool> &&
                                   (std::is_integral_v<std::decay_t<Item>> || std::is_constructible_v<IndexItem, Item&&>)>>
    Index(Item&& item);

    /**
     * @brief Returns the items of the expression, one per indexed axis.
     * @return The items.
     */
    const std::vector<IndexItem>& items() const
    {
        return m_items;
    }

private:
    std::vector<IndexItem> m_items;
};

} // namespace array
} // namespace common
} // namespace isaacsim

// IndexItem holds an Array, so Index is usable only once Array is complete and Index's constructors
// are defined. Index.tpp defines them, and Array.hpp includes Index.tpp once Array is complete. When
// this header is included first, Array.hpp includes this header back, which `#pragma once` turns into
// a no-op, and then completes both.
#include "isaacsim/common/array/Array.hpp" // IWYU pragma: export
