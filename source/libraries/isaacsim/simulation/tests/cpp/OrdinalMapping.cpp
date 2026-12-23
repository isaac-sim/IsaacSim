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
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/AnchoredCadence.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>

#include <cstdint>
#include <limits>
#include <type_traits>

using namespace isaacsim::simulation::details;
using isaacsim::common::interfaces::StatusCode;

static_assert(std::is_nothrow_copy_constructible_v<OrdinalMapping>);
static_assert(std::is_nothrow_copy_assignable_v<OrdinalMapping>);

TEST_SUITE("Orchestration.OrdinalMapping")
{
    TEST_CASE("initial world precedes input physics and sensors at the same time")
    {
        const auto mapping = OrdinalMapping::create(3);
        REQUIRE(mapping.hasValue());
        const auto& map = mapping.getValue();
        CHECK(map.getInitialWorldOrdinal() == 1);
        CHECK(map.getOrdinal({ 0, 0 }).getValue() == 2);
        CHECK(map.getOrdinal({ 0, 1 }).getValue() == 3);
        CHECK(map.getOrdinal({ 0, 2 }).getValue() == 4);
        CHECK(map.getPredecessor({ 0, 0 }).getValue() == map.getInitialWorldOrdinal());
        CHECK(map.getPredecessor({ 0, 1 }).getValue() == map.getOrdinal({ 0, 0 }).getValue());
        CHECK(map.getPredecessor({ 0, 2 }).getValue() == map.getOrdinal({ 0, 1 }).getValue());
        CHECK(map.getCycleEnd(0).getValue() < map.getOrdinal({ 1, 0 }).getValue());
        CHECK(map.getExecutionPointAfter(map.getInitialWorldOrdinal()).getValue().time == 0);
        CHECK(map.getExecutionPointAfter(map.getInitialWorldOrdinal()).getValue().position == 0);
        CHECK(map.getExecutionPointAfter(map.getCycleEnd(0).getValue()).getValue().time == 1);
        CHECK(map.getExecutionPointAfter(map.getCycleEnd(0).getValue()).getValue().position == 0);
    }

    TEST_CASE("multi-rate cadences share ordering without quantizing outside-in writes")
    {
        const auto mapping = OrdinalMapping::create(4);
        REQUIRE(mapping.hasValue());
        const auto& map = mapping.getValue();
        // Outside-in input, 60 Hz physics, 30 Hz sensor, then reactive consumer.
        // The mapping is independent of which positions actually activate.
        const auto physicsTime =
            isaacsim::common::interfaces::details::computeAnchoredActivationTime(0, 2, 1'000'000'000, 60);
        const auto sensorTime =
            isaacsim::common::interfaces::details::computeAnchoredActivationTime(0, 1, 1'000'000'000, 30);
        REQUIRE(physicsTime.has_value());
        REQUIRE(sensorTime.has_value());
        CHECK(*physicsTime == *sensorTime);
        CHECK(map.getOrdinal({ *physicsTime, 1 }).getValue() < map.getOrdinal({ *sensorTime, 2 }).getValue());
        CHECK(map.getOrdinal({ *sensorTime, 2 }).getValue() < map.getOrdinal({ *sensorTime, 3 }).getValue());
        const auto untimed = map.getOrdinal({ 1, 0 });
        REQUIRE(untimed.hasValue());
        CHECK(map.getExecutionPoint(untimed.getValue()).getValue().time == 1);
        for (const int64_t time : { int64_t{ 0 }, int64_t{ 1 }, *physicsTime, int64_t{ 1'000'000'000 } })
        {
            for (uint32_t position = 0; position < 4; ++position)
            {
                const auto output = map.getOrdinal({ time, position });
                REQUIRE(output.hasValue());
                const auto inverse = map.getExecutionPoint(output.getValue());
                REQUIRE(inverse.hasValue());
                CHECK(inverse.getValue().time == time);
                CHECK(inverse.getValue().position == position);
            }
        }
    }

    TEST_CASE("configuration and arithmetic reject overflow before wraparound")
    {
        constexpr auto maximum = std::numeric_limits<int64_t>::max();
        CHECK(OrdinalMapping::create(0).getError().code == StatusCode::eInvalidArgument);
        CHECK(OrdinalMapping::create(1, 1).getError().code == StatusCode::eInvalidArgument);
        CHECK(OrdinalMapping::create(2, maximum).getError().code == StatusCode::eOutOfRange);
        const auto last = OrdinalMapping::create(2, maximum - 1);
        REQUIRE(last.hasValue());
        CHECK(last.getValue().getCycleEnd(0).getValue() == maximum);
        CHECK(last.getValue().getOrdinal({ 1, 0 }).getError().code == StatusCode::eOutOfRange);
        CHECK(last.getValue().getExecutionPointAfter(maximum).getError().code == StatusCode::eOutOfRange);
        const auto wide = OrdinalMapping::create(1);
        REQUIRE(wide.hasValue());
        CHECK(wide.getValue().getOrdinal({ maximum - 2, 0 }).getValue() == maximum);
        CHECK(wide.getValue().getOrdinal({ maximum - 1, 0 }).getError().code == StatusCode::eOutOfRange);
        CHECK(wide.getValue().getExecutionPoint(maximum).getValue().time == maximum - 2);
    }

    TEST_CASE("invalid slots and negative times do not acquire a publication coordinate")
    {
        const auto mapping = OrdinalMapping::create(2, 9);
        REQUIRE(mapping.hasValue());
        const auto& map = mapping.getValue();
        CHECK(map.getTimeMapping().roleCount == 2);
        CHECK(map.getTimeMapping().timeZeroOrdinal == 9);
        CHECK(map.getInitialWorldOrdinal() == 8);
        CHECK(map.getOrdinal({ 0, 0 }).getValue() == 9);
        CHECK(map.getOrdinal({ 1, 1 }).getValue() == 12);
        CHECK(map.getOrdinal({ -1, 0 }).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getOrdinal({ 0, 2 }).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getPredecessor({ 0, 2 }).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getExecutionPoint(8).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getExecutionPointAfter(7).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getOrdinal({ -1, 0 }).getError().message == "Execution point is outside the mapping domain");
        CHECK(map.getExecutionPoint(8).getError().message == "Ordinal does not denote participant output");
        CHECK(map.getCycleEnd(-1).getError().code == StatusCode::eInvalidArgument);
        CHECK(map.getCycleEnd(-1).getError().message == "Execution point is outside the mapping domain");
    }

    TEST_CASE("ordinals follow the progression protocol's Z + N * t + p")
    {
        // The OV Sim progression protocol maps time t and position p with __sp:timeZeroOrdinal Z and
        // __sp:roleCount N; peers that share Z and N agree on every ordinal.
        for (const int64_t zero : { int64_t{ 2 }, int64_t{ 17 }, int64_t{ 1'000'003 } })
        {
            for (const uint32_t roles : { 1u, 3u, 8u })
            {
                const auto mapping = OrdinalMapping::create(roles, zero);
                REQUIRE(mapping.hasValue());
                for (const int64_t time : { int64_t{ 0 }, int64_t{ 1 }, int64_t{ 16'666'667 } })
                {
                    for (uint32_t position = 0; position < roles; ++position)
                    {
                        CHECK(mapping.getValue().getOrdinal({ time, position }).getValue() ==
                              zero + static_cast<int64_t>(roles) * time + position);
                    }
                }
            }
        }
    }
}

TEST_SUITE("Orchestration.OrdinalMappingGrowth")
{
    TEST_CASE("growth preserves history and changes width only at the requested boundary")
    {
        const auto original = OrdinalMapping::create(4, 17).getValue();
        auto widerResult = original.withGrowth(100, 8);
        REQUIRE(widerResult);
        const auto wider = widerResult.getValue();
        auto widestResult = wider.withGrowth(200, 16);
        REQUIRE(widestResult);
        const auto widest = widestResult.getValue();
        CHECK(original.getLatestRoleCount() == 4);
        CHECK(wider.getLatestRoleCount() == 8);
        CHECK(widest.getLatestRoleCount() == 16);
        CHECK(widest.getLastGrowthTime() == 200);
        CHECK(widest.getInitialWorldOrdinal() == 16);
        CHECK(widest.getTimeMapping().timeZeroOrdinal == 17);
        CHECK(widest.getTimeMapping().roleCount == 4);
        // The segments World State records: one per growth, each starting at the first ordinal of its first time;
        // growth copies them, so a snapshot already recorded keeps its own.
        REQUIRE(original.getSegments()->size() == 1);
        REQUIRE(widest.getSegments()->size() == 3);
        const auto& segments = *widest.getSegments();
        CHECK(segments[0].firstTime == 0);
        CHECK(segments[0].firstOrdinal == 17);
        CHECK(segments[0].roleCount == 4);
        CHECK(segments[1].firstTime == 100);
        CHECK(segments[1].firstOrdinal == original.getOrdinal({ 100, 0 }).getValue());
        CHECK(segments[1].roleCount == 8);
        CHECK(segments[2].firstTime == 200);
        CHECK(segments[2].firstOrdinal == wider.getOrdinal({ 200, 0 }).getValue());
        CHECK(segments[2].roleCount == 16);
        CHECK(widest.getRoleCount(99).getValue() == 4);
        CHECK(widest.getRoleCount(100).getValue() == 8);
        CHECK(widest.getRoleCount(199).getValue() == 8);
        CHECK(widest.getRoleCount(200).getValue() == 16);
        for (const int64_t time : { int64_t{ 0 }, int64_t{ 99 } })
        {
            for (uint32_t position = 0; position < 4; ++position)
            {
                CHECK(widest.getOrdinal({ time, position }).getValue() ==
                      original.getOrdinal({ time, position }).getValue());
            }
        }
        for (const int64_t time : { int64_t{ 100 }, int64_t{ 199 } })
        {
            for (uint32_t position = 0; position < 8; ++position)
            {
                CHECK(widest.getOrdinal({ time, position }).getValue() == wider.getOrdinal({ time, position }).getValue());
            }
        }
        CHECK(widest.getOrdinal({ 100, 0 }).getValue() == original.getOrdinal({ 100, 0 }).getValue());
        CHECK(widest.getOrdinal({ 200, 0 }).getValue() == wider.getOrdinal({ 200, 0 }).getValue());
        CHECK(widest.getPredecessor({ 100, 0 }).getValue() == widest.getCycleEnd(99).getValue());
        CHECK(widest.getPredecessor({ 200, 0 }).getValue() == widest.getCycleEnd(199).getValue());
        CHECK(widest.getExecutionPointAfter(widest.getCycleEnd(99).getValue()).getValue().time == 100);
        CHECK(widest.getExecutionPointAfter(widest.getCycleEnd(99).getValue()).getValue().position == 0);
        for (const int64_t time :
             { int64_t{ 0 }, int64_t{ 99 }, int64_t{ 100 }, int64_t{ 199 }, int64_t{ 200 }, int64_t{ 1'000'000 } })
        {
            const auto count = widest.getRoleCount(time).getValue();
            for (uint32_t position = 0; position < count; ++position)
            {
                const auto ordinal = widest.getOrdinal({ time, position }).getValue();
                const auto point = widest.getExecutionPoint(ordinal).getValue();
                CHECK(point.time == time);
                CHECK(point.position == position);
            }
        }
    }

    TEST_CASE("new participant positions begin in the segment that makes room for input and control")
    {
        const auto original = OrdinalMapping::create(4).getValue();
        const auto wider = original.withGrowth(100, 8).getValue();
        const auto widest = wider.withGrowth(200, 16).getValue();
        CHECK(widest.getFirstTimeForParticipantPosition(1).getValue() == 0);
        CHECK(widest.getFirstTimeForParticipantPosition(2).getValue() == 0);
        // Position three was control before growth, even though it had a numeric ordinal already.
        CHECK(widest.getFirstTimeForParticipantPosition(3).getValue() == 100);
        CHECK(widest.getFirstTimeForParticipantPosition(6).getValue() == 100);
        CHECK(widest.getFirstTimeForParticipantPosition(7).getValue() == 200);
        CHECK(widest.getFirstTimeForParticipantPosition(14).getValue() == 200);
        CHECK(widest.getFirstTimeForParticipantPosition(0).getError().code == StatusCode::eInvalidArgument);
        CHECK(widest.getFirstTimeForParticipantPosition(15).getError().code == StatusCode::eInvalidArgument);
        CHECK(widest.getFirstTimeForParticipantPosition(std::numeric_limits<uint32_t>::max()).getError().code ==
              StatusCode::eInvalidArgument);
        CHECK(widest.getOrdinal({ 99, 4 }).getError().code == StatusCode::eInvalidArgument);
        CHECK(widest.getOrdinal({ 199, 8 }).getError().code == StatusCode::eInvalidArgument);
        CHECK(widest.getRoleCount(-1).getError().code == StatusCode::eInvalidArgument);
    }

    TEST_CASE("failed growth leaves original snapshots usable and rejects ordinal overflow")
    {
        constexpr auto maximum = std::numeric_limits<int64_t>::max();
        const auto original = OrdinalMapping::create(3).getValue();
        CHECK(original.withGrowth(0, 4).getError().code == StatusCode::eInvalidArgument);
        CHECK(original.withGrowth(-1, 4).getError().code == StatusCode::eInvalidArgument);
        CHECK(original.withGrowth(10, 3).getError().code == StatusCode::eInvalidArgument);
        CHECK(original.withGrowth(10, 0).getError().code == StatusCode::eInvalidArgument);
        CHECK(original.withGrowth(maximum, 4).getError().code == StatusCode::eOutOfRange);
        const auto nearEnd = OrdinalMapping::create(2, maximum - 3).getValue();
        CHECK(nearEnd.withGrowth(1, 3).getError().code == StatusCode::eOutOfRange);
        CHECK(nearEnd.getLatestRoleCount() == 2);
        CHECK(nearEnd.getCycleEnd(1).getValue() == maximum);
        const auto widened = original.withGrowth(10, 8).getValue();
        CHECK(widened.withGrowth(10, 16).getError().code == StatusCode::eInvalidArgument);
        CHECK(widened.withGrowth(5, 16).getError().code == StatusCode::eInvalidArgument);
        CHECK(widened.getLastGrowthTime() == 10);
        CHECK(widened.getRoleCount(9).getValue() == 3);
        CHECK(original.getLatestRoleCount() == 3);
        CHECK(original.getCycleEnd(10).getValue() == 34);
    }

    TEST_CASE("grown mapping handles the signed ordinal boundary without wrapping")
    {
        constexpr auto maximum = std::numeric_limits<int64_t>::max();
        const auto mapping = OrdinalMapping::create(2).getValue().withGrowth(10, 5).getValue();
        const auto point = mapping.getExecutionPoint(maximum).getValue();
        CHECK(mapping.getOrdinal(point).getValue() == maximum);
        CHECK(mapping.getOrdinal({ point.time + 1, 0 }).getError().code == StatusCode::eOutOfRange);
        CHECK(mapping.getExecutionPointAfter(maximum).getError().code == StatusCode::eOutOfRange);
        CHECK(mapping.getCycleEnd(9).getValue() == 21);
        CHECK(mapping.getOrdinal({ 10, 0 }).getValue() == 22);
    }
}
