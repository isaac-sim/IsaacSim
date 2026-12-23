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
#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/RateConversion.hpp>

#include <cmath>
#include <cstdint>
#include <limits>

using isaacsim::common::interfaces::Cadence;

TEST_SUITE("Orchestration.Cadence")
{
    TEST_CASE("View cadence preserves fractional timing and reanchors after an explicit step")
    {
        isaacsim::common::interfaces::SimulationViewContext context;
        context.rate = isaacsim::common::interfaces::RationalRate{ 60000, 1001 };
        auto cadence = Cadence::create(context);
        REQUIRE(cadence.hasValue());
        for (const auto expected : { 0LL, 16683333LL, 33366667LL, 50050000LL })
        {
            REQUIRE(cadence.getValue().getNextTime().hasValue());
            CHECK(cadence.getValue().getNextTime().getValue() == expected);
            REQUIRE(cadence.getValue().accept(expected).hasValue());
        }
        REQUIRE(cadence.getValue().getNextTime(isaacsim::common::interfaces::Duration(50000000)).hasValue());
        CHECK(cadence.getValue().getNextTime(isaacsim::common::interfaces::Duration(50000000)).getValue() == 100050000);
        REQUIRE(cadence.getValue().accept(100050000, true).hasValue());
        CHECK(cadence.getValue().getNextTime().getValue() == 116733333);
        CHECK(cadence.getValue().getNextTime().getValue() == 116733333);
    }

    TEST_CASE("Fixed-rate views require a valid rational rate")
    {
        isaacsim::common::interfaces::SimulationViewContext context;
        CHECK_FALSE(Cadence::create(context).hasValue());
        context.rate = isaacsim::common::interfaces::RationalRate{ 30, 1 };
        auto cadence = Cadence::create(context);
        REQUIRE(cadence.hasValue());
        REQUIRE(cadence.getValue().accept(0).hasValue());
        CHECK(cadence.getValue().getNextTime().getValue() == 33333333);
        for (const auto invalid :
             { isaacsim::common::interfaces::RationalRate{ 0, 1 }, isaacsim::common::interfaces::RationalRate{ 1, 0 },
               isaacsim::common::interfaces::RationalRate{ 1000000001, 1 },
               isaacsim::common::interfaces::RationalRate{ 1, UINT64_MAX } })
        {
            context.rate = invalid;
            CHECK_FALSE(Cadence::create(context).hasValue());
        }
    }

    TEST_CASE("Decimal rates in Hz convert to the fraction the caller wrote")
    {
        using isaacsim::common::interfaces::details::convertHzToRationalRate;
        const auto check = [](double hz, uint64_t numerator, uint64_t denominator)
        {
            const auto rate = convertHzToRationalRate(hz);
            REQUIRE(rate);
            CHECK(rate->numerator == numerator);
            CHECK(rate->denominator == denominator);
        };
        check(60, 60, 1);
        check(12.34, 617, 50);
        check(29.97, 2997, 100);
        check(0.5, 1, 2);
        check(30000.0 / 1001.0, 30000, 1001);
        // Seven significant digits still resolve to the decimal, not a nearby simpler fraction.
        check(1.000999, 1000999, 1000000);
        check(29.970029, 29970029, 1000000);
        check(1e-6, 1, 1000000);
        check(1e9, 1000000000, 1);
        check(999999999.5, 1999999999, 2);
        // Values that only approximate a fraction are rejected rather than rounded.
        for (const double invalid :
             { std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN(), -1.0, 1000000001.0,
               59.999999999999, std::sqrt(2.0), 9.99999e-7, 5e-324, 1e-300, -0.0 })
        {
            CHECK_FALSE(convertHzToRationalRate(invalid));
        }

        isaacsim::common::interfaces::SimulationViewContext context;
        context.rate = convertHzToRationalRate(12.34);
        auto cadence = Cadence::create(context);
        REQUIRE(cadence.hasValue());
        // 617/50 Hz has an exact interval of 50e9/617 ns; activations floor that without drift.
        REQUIRE(cadence.getValue().accept(0).hasValue());
        CHECK(cadence.getValue().getNextTime().getValue() == 81037277);
        REQUIRE(cadence.getValue().accept(81037277).hasValue());
        CHECK(cadence.getValue().getNextTime().getValue() == 162074554);
    }
    TEST_CASE("Cadence rejects nonpositive explicit intervals before changing its schedule")
    {
        auto cadence = Cadence::create(isaacsim::common::interfaces::RationalRate{ 60, 1 }).getValue();
        CHECK_EQ(cadence.getMinimumInterval().count(), 16666666);
        for (const auto interval : { 0LL, -1LL })
        {
            const auto rejected = cadence.getNextTime(isaacsim::common::interfaces::Duration(interval));
            REQUIRE_FALSE(rejected);
            CHECK_EQ(rejected.getError().code, isaacsim::common::interfaces::StatusCode::eInvalidArgument);
            CHECK_EQ(cadence.getNextTime().getValue(), 0);
        }
    }

    TEST_CASE("Invalid acceptance leaves schedule state unchanged")
    {
        auto cadence = Cadence::create(isaacsim::common::interfaces::RationalRate{ 60, 1 }).getValue();
        CHECK_FALSE(cadence.accept(-1).hasValue());
        CHECK_FALSE(cadence.accept(1).hasValue());
        CHECK(cadence.getNextTime().getValue() == 0);
        REQUIRE(cadence.accept(0).hasValue());
        REQUIRE(cadence.accept(20000000, true).hasValue());
        for (const auto invalid : { -1LL, 0LL, 20000000LL })
        {
            auto accepted = cadence.accept(invalid, true);
            REQUIRE_FALSE(accepted.hasValue());
            CHECK(accepted.getError().code == isaacsim::common::interfaces::StatusCode::eInvalidArgument);
            CHECK(cadence.getNextTime().getValue() == 36666667);
        }
        REQUIRE(cadence.accept(std::numeric_limits<int64_t>::max(), true).hasValue());
        auto next = cadence.getNextTime();
        REQUIRE_FALSE(next.hasValue());
        CHECK(next.getError().code == isaacsim::common::interfaces::StatusCode::eOutOfRange);
        next = cadence.getNextTime(isaacsim::common::interfaces::Duration(1));
        REQUIRE_FALSE(next.hasValue());
        CHECK(next.getError().code == isaacsim::common::interfaces::StatusCode::eOutOfRange);
    }
}
