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
#include <isaacsim/common/interfaces/Period.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <limits>

using isaacsim::common::interfaces::Period;
namespace interfaces = isaacsim::common::interfaces;

TEST_SUITE("Orchestration.Period")
{
    TEST_CASE("Fractional boundaries invert exactly without accumulating rounding")
    {
        for (const auto rate : { interfaces::RationalRate{ 60, 1 }, interfaces::RationalRate{ 30000, 1001 },
                                 interfaces::RationalRate{ 617, 50 }, interfaces::RationalRate{ 120000, 2002 } })
        {
            auto result = Period::create(rate);
            REQUIRE(result.hasValue());
            const auto& period = result.getValue();
            for (const uint64_t index : { 0ULL, 1ULL, 2ULL, 9ULL, 100000000ULL })
            {
                // The exact product rounds to the nearest nanosecond, half ties later.
                const auto expected = static_cast<interfaces::Timestamp>(
                    (index / rate.numerator) * 1000000000ULL * rate.denominator +
                    (2 * (index % rate.numerator) * 1000000000ULL * rate.denominator + rate.numerator) /
                        (2 * rate.numerator));
                REQUIRE(period.getTimeAt(index).hasValue());
                CHECK(period.getTimeAt(index).getValue() == expected);
                CHECK(period.getIndexAtOrAfter(expected).getValue() == index);
                CHECK(period.getIndexAtOrAfter(expected + 1).getValue() == index + 1);
                if (index)
                {
                    CHECK(period.getIndexAtOrAfter(expected - 1).getValue() == index);
                }
            }
        }
    }

    TEST_CASE("Large unreduced frequencies and one nanosecond periods retain boundary precision")
    {
        const auto maximum = std::numeric_limits<interfaces::Timestamp>::max();
        auto nanosecond = Period::create(interfaces::RationalRate{ 1000000000, 1 });
        REQUIRE(nanosecond.hasValue());
        CHECK(nanosecond.getValue().getTimeAt(maximum).getValue() == maximum);
        CHECK(nanosecond.getValue().getIndexAtOrAfter(maximum).getValue() == static_cast<uint64_t>(maximum));
        auto second = Period::create(interfaces::RationalRate{ UINT64_MAX, UINT64_MAX });
        REQUIRE(second.hasValue());
        CHECK(second.getValue().getTimeAt(2).getValue() == 2000000000);
        CHECK(second.getValue().getIndexAtOrAfter(1000000001).getValue() == 2);
    }

    TEST_CASE("Minimum intervals truncate only the fractional nanoseconds")
    {
        const auto period = Period::create(interfaces::RationalRate{ 60, 1 }).getValue();
        CHECK_EQ(period.getMinimumInterval().count(), 16666666);
        CHECK_EQ(period.getIndexAtOrAfter(0).getValue(), 0);
        const auto fastest = Period::create(interfaces::RationalRate{ 1000000000, 1 }).getValue();
        CHECK_EQ(fastest.getMinimumInterval().count(), 1);
    }

    TEST_CASE("Invalid rates and timeline overflow have distinct status codes")
    {
        for (const auto rate : { interfaces::RationalRate{ 0, 1 }, interfaces::RationalRate{ 1, 0 },
                                 interfaces::RationalRate{ 1000000001, 1 }, interfaces::RationalRate{ 1, UINT64_MAX } })
        {
            auto result = Period::create(rate);
            REQUIRE_FALSE(result.hasValue());
            CHECK(result.getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        const auto period = Period::create(interfaces::RationalRate{ 1, 1 }).getValue();
        const auto negative = period.getIndexAtOrAfter(-1);
        REQUIRE_FALSE(negative.hasValue());
        CHECK(negative.getError().code == interfaces::StatusCode::eInvalidArgument);
        const auto time = period.getTimeAt(UINT64_MAX);
        REQUIRE_FALSE(time.hasValue());
        CHECK(time.getError().code == interfaces::StatusCode::eOutOfRange);
        // The next whole-second activation is beyond the timestamp range.
        const auto index = period.getIndexAtOrAfter(std::numeric_limits<interfaces::Timestamp>::max());
        REQUIRE_FALSE(index.hasValue());
        CHECK(index.getError().code == interfaces::StatusCode::eOutOfRange);
    }
}
