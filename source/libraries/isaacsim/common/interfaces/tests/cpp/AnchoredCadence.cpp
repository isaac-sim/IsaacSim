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
#include <isaacsim/common/interfaces/details/AnchoredCadence.hpp>

#include <cstdint>
#include <limits>

using isaacsim::common::interfaces::details::computeAnchoredActivationTime;
using isaacsim::common::interfaces::details::computeAnchoredFloor;

TEST_SUITE("Orchestration.AnchoredCadence")
{
    TEST_CASE("sixty hertz rounds each anchored product to the nearest nanosecond rather than adding a rounded period")
    {
        CHECK(computeAnchoredActivationTime(0, 0, 1'000'000'000, 60) == 0);
        CHECK(computeAnchoredActivationTime(0, 1, 1'000'000'000, 60) == 16'666'667);
        CHECK(computeAnchoredActivationTime(0, 2, 1'000'000'000, 60) == 33'333'333);
        CHECK(computeAnchoredActivationTime(0, 3, 1'000'000'000, 60) == 50'000'000);
        CHECK(computeAnchoredActivationTime(17, 60'000'000'000ULL, 1'000'000'000, 60) == 1'000'000'000'000'000'017LL);
    }

    TEST_CASE("multi-rate boundaries coincide and fractional rates retain their anchor")
    {
        for (std::uint64_t boundary = 0; boundary < 100; ++boundary)
        {
            const auto expected = -10'000'000 + static_cast<std::int64_t>(boundary) * 100'000'000;
            CHECK(computeAnchoredActivationTime(-10'000'000, boundary * 6, 1'000'000'000, 60) == expected);
            CHECK(computeAnchoredActivationTime(-10'000'000, boundary * 3, 1'000'000'000, 30) == expected);
            CHECK(computeAnchoredActivationTime(-10'000'000, boundary, 1'000'000'000, 10) == expected);
        }
        // 30000/1001 Hz represented as an exact interval, without choosing a
        // conversion policy for the public floating rate field in this helper.
        CHECK(computeAnchoredActivationTime(0, 1, 1'001'000'000'000ULL, 30'000) == 33'366'667);
        CHECK(computeAnchoredActivationTime(0, 30'000, 1'001'000'000'000ULL, 30'000) == 1'001'000'000'000LL);
    }

    TEST_CASE("wide products and signed endpoints remain exact without compiler extensions")
    {
        constexpr auto low = std::numeric_limits<std::int64_t>::min();
        constexpr auto high = std::numeric_limits<std::int64_t>::max();
        constexpr auto full = std::numeric_limits<std::uint64_t>::max();
        CHECK(computeAnchoredActivationTime(low, 0, full, full) == low);
        CHECK(computeAnchoredActivationTime(low, full, full, full) == high);
        CHECK(computeAnchoredActivationTime(low, full, full - 1, full) == high - 1);
        CHECK(computeAnchoredActivationTime(0, full, full / 2, full) == high);
        CHECK(computeAnchoredActivationTime(low, 1, 1, 1) == low + 1);
        CHECK(computeAnchoredActivationTime(-7, 7, 1, 1) == 0);
        CHECK(computeAnchoredActivationTime(-7, 6, 1, 1) == -1);
        CHECK(computeAnchoredActivationTime(high, 0, 1, 1) == high);
        CHECK_FALSE(computeAnchoredActivationTime(high, 1, 1, 1).has_value());
        CHECK_FALSE(computeAnchoredActivationTime(0, full, full, 1).has_value());
        CHECK_FALSE(computeAnchoredActivationTime(0, full, full - 1, full).has_value());
        CHECK_FALSE(computeAnchoredActivationTime(0, 0, 1, 0).has_value());
    }

    TEST_CASE("half ties round to the later nanosecond, and rounding up is overflow-checked")
    {
        CHECK(computeAnchoredActivationTime(0, 1, 3, 2) == 2);
        CHECK(computeAnchoredActivationTime(0, 3, 1, 2) == 2);
        CHECK(computeAnchoredActivationTime(0, 1, 5, 2) == 3);
        CHECK(computeAnchoredActivationTime(-10, 1, 3, 2) == -8);
        CHECK(computeAnchoredActivationTime(0, 1, 4, 3) == 1);
        CHECK(computeAnchoredActivationTime(0, 1, 5, 3) == 2);
        // The 30 Hz grid of the reference rational-rate scenario.
        CHECK(computeAnchoredActivationTime(0, 1, 100'000'000, 3) == 33'333'333);
        CHECK(computeAnchoredActivationTime(0, 2, 100'000'000, 3) == 66'666'667);
        CHECK(computeAnchoredActivationTime(0, 3, 100'000'000, 3) == 100'000'000);
        constexpr auto high = std::numeric_limits<std::int64_t>::max();
        CHECK(computeAnchoredFloor(high - 1, 1, 3, 2) == high);
        CHECK_FALSE(computeAnchoredActivationTime(high - 1, 1, 3, 2).has_value());
        CHECK(computeAnchoredActivationTime(high - 2, 1, 3, 2) == high);
    }

    TEST_CASE("portable division agrees with exact small-domain integer arithmetic")
    {
        for (std::uint64_t numerator = 0; numerator < 40; ++numerator)
        {
            for (std::uint64_t denominator = 1; denominator < 40; ++denominator)
            {
                for (std::uint64_t index = 0; index < 40; ++index)
                {
                    CHECK(computeAnchoredFloor(-17, index, numerator, denominator) ==
                          -17 + static_cast<std::int64_t>(index * numerator / denominator));
                    CHECK(computeAnchoredActivationTime(-17, index, numerator, denominator) ==
                          -17 + static_cast<std::int64_t>((2 * index * numerator + denominator) / (2 * denominator)));
                }
            }
        }
    }
}
