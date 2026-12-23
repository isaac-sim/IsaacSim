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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Axes.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <vector>

using namespace isaacsim::common::array;

namespace
{

// The integral conversions accept every integral type except bool; the others do not convert.
static_assert(std::is_convertible_v<int, Axes>);
static_assert(std::is_convertible_v<int64_t, Axes>);
static_assert(std::is_convertible_v<size_t, Axes>);
static_assert(std::is_convertible_v<std::vector<int64_t>, Axes>);
static_assert(std::is_convertible_v<std::vector<int>, Axes>);
static_assert(std::is_convertible_v<std::vector<size_t>, Axes>);
static_assert(!std::is_convertible_v<std::vector<bool>, Axes>);
static_assert(!std::is_convertible_v<std::vector<double>, Axes>);
static_assert(std::is_convertible_v<std::optional<std::vector<int64_t>>, Axes>);
static_assert(std::is_convertible_v<std::nullopt_t, Axes>);
static_assert(!std::is_convertible_v<bool, Axes>);
static_assert(!std::is_convertible_v<double, Axes>);
static_assert(!std::is_convertible_v<bool, details::AxisIndex>);
static_assert(!std::is_convertible_v<double, details::AxisIndex>);

} // namespace

TEST_SUITE("Axes")
{
    TEST_CASE("Construction")
    {
        SUBCASE("std::nullopt and empty braces select every axis")
        {
            CHECK_FALSE(Axes().values().has_value());
            CHECK_FALSE(Axes{}.values().has_value());
            CHECK_FALSE(Axes(std::nullopt).values().has_value());
            CHECK_FALSE(Axes(std::optional<std::vector<int64_t>>()).values().has_value());
        }

        SUBCASE("A bare integer and a braced list select the listed axes as given")
        {
            CHECK_EQ(Axes(2).values(), std::vector<int64_t>{ 2 });
            CHECK_EQ(Axes(int64_t{ -1 }).values(), std::vector<int64_t>{ -1 });
            CHECK_EQ(Axes(uint8_t{ 3 }).values(), std::vector<int64_t>{ 3 });
            CHECK_EQ(Axes({ 2 }).values(), std::vector<int64_t>{ 2 });
            CHECK_EQ(Axes({ 2, 0, -1 }).values(), std::vector<int64_t>{ 2, 0, -1 });
            CHECK_EQ(Axes({ size_t{ 1 }, int64_t{ -1 } }).values(), std::vector<int64_t>{ 1, -1 });
        }

        SUBCASE("A vector selects its entries, and an empty one selects none")
        {
            CHECK_EQ(Axes(std::vector<int64_t>{ 0, 2 }).values(), std::vector<int64_t>{ 0, 2 });
            CHECK_EQ(Axes(std::vector<int64_t>{}).values(), std::vector<int64_t>{});
            CHECK_EQ(Axes(std::vector<int>{ 1, -1 }).values(), std::vector<int64_t>{ 1, -1 });
            CHECK_EQ(Axes(std::vector<int16_t>{ -2 }).values(), std::vector<int64_t>{ -2 });
            CHECK_EQ(Axes(std::vector<size_t>{ 2, 0 }).values(), std::vector<int64_t>{ 2, 0 });
            CHECK_EQ(Axes(std::vector<uint32_t>{}).values(), std::vector<int64_t>{});
        }

        SUBCASE("An unsigned axis beyond the int64 range throws instead of wrapping to a negative axis")
        {
            const uint64_t tooLarge = static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + 1;
            CHECK_THROWS_AS(static_cast<void>(Axes(tooLarge)), std::overflow_error);
            CHECK_THROWS_AS(Axes{ tooLarge }, std::overflow_error);
            CHECK_THROWS_AS(Axes({ uint64_t{ 0 }, tooLarge }), std::overflow_error);
            CHECK_THROWS_AS(Axes(std::vector<uint64_t>{ 0, tooLarge }), std::overflow_error);
            CHECK_EQ(Axes(static_cast<uint64_t>(std::numeric_limits<int64_t>::max())).values(),
                     std::vector<int64_t>{ std::numeric_limits<int64_t>::max() });
        }
    }
}
