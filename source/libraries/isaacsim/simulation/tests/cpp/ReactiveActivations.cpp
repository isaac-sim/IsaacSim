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
#include <isaacsim/simulation/details/ReactiveActivations.hpp>

#include <cstdint>
#include <limits>

namespace interfaces = isaacsim::common::interfaces;

using namespace isaacsim;
using namespace isaacsim::simulation::details;

TEST_SUITE("Orchestration.ReactiveActivations")
{
    TEST_CASE("all consumers start at zero and idle progress manufactures no work")
    {
        const auto mapping = OrdinalMapping::create(4).getValue();
        for (uint32_t position = 1; position < 4; ++position)
        {
            ReactiveActivations activations(mapping, position);
            REQUIRE(activations.setDeadline(100));
            CHECK(activations.getNextTime() == 0);
            CHECK_FALSE(activations.admitThrough(mapping.getPredecessor({ 0, position }).getValue() - 1));
            CHECK(activations.admitThrough(mapping.getPredecessor({ 0, position }).getValue()) == 0);
            CHECK_FALSE(activations.wasTriggered());
            CHECK_FALSE(activations.getNextTime());
            CHECK_FALSE(activations.admitThrough(mapping.getCycleEnd(1'000'000).getValue()));
        }
    }

    TEST_CASE("real time-zero input is distinguishable from bootstrap and future input")
    {
        const auto mapping = OrdinalMapping::create(4).getValue();
        ReactiveActivations activations(mapping, 3);
        CHECK_FALSE(activations.wasTriggered());
        REQUIRE(activations.recordWrite({ 0, 1 }));
        REQUIRE(activations.recordWrite({ 0, 2 }));
        REQUIRE(activations.recordWrite({ 7, 1 }));
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 3 }).getValue()) == 0);
        CHECK(activations.wasTriggered());
        CHECK(activations.getNextTime() == 7);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 7, 3 }).getValue()) == 7);
        CHECK(activations.wasTriggered());
        CHECK_FALSE(activations.getNextTime());
    }

    TEST_CASE("distinct write times survive coalescing of shared producer boundaries")
    {
        const auto mapping = OrdinalMapping::create(4).getValue();
        ReactiveActivations activations(mapping, 3);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 3 }).getValue()) == 0);
        REQUIRE(activations.recordWrite({ 12'000'000, 1 }));
        REQUIRE(activations.recordWrite({ 15'000'000, 1 }));
        REQUIRE(activations.recordWrite({ 12'000'000, 2 }));
        REQUIRE(activations.recordWrite({ 12'000'000, 1 }));
        CHECK_FALSE(activations.admitThrough(mapping.getOrdinal({ 12'000'000, 1 }).getValue()));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 12'000'000, 3 }).getValue()) == 12'000'000);
        CHECK(activations.getNextTime() == 15'000'000);
        CHECK(activations.admitThrough(mapping.getPredecessor({ 15'000'000, 3 }).getValue()) == 15'000'000);
        CHECK_FALSE(activations.getNextTime());
    }

    TEST_CASE("feedback crosses the pipeline cut while outside-in input stays at its timestamp")
    {
        const auto mapping = OrdinalMapping::create(4).getValue();
        ReactiveActivations activations(mapping, 1);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 1 }).getValue()) == 0);
        REQUIRE(activations.recordWrite({ 10, 2 }));
        REQUIRE(activations.recordWrite({ 10, 1 }));
        REQUIRE(activations.recordWrite({ 10, 0 }));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 10, 1 }).getValue()) == 10);
        CHECK(activations.admitThrough(mapping.getPredecessor({ 11, 1 }).getValue()) == 11);
        CHECK_FALSE(activations.getNextTime());
    }

    TEST_CASE("early actual input retires a synthetic deadline but preserves real input at that time")
    {
        const auto mapping = OrdinalMapping::create(3).getValue();
        ReactiveActivations activations(mapping, 2);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 2 }).getValue()) == 0);
        REQUIRE(activations.setDeadline(100));
        REQUIRE(activations.setDeadline(100));
        REQUIRE(activations.recordWrite({ 100, 1 }));
        REQUIRE(activations.recordWrite({ 40, 1 }));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 40, 2 }).getValue()) == 40);
        CHECK(activations.getNextTime() == 100);
        CHECK(activations.admitThrough(mapping.getPredecessor({ 100, 2 }).getValue()) == 100);
        CHECK_FALSE(activations.getNextTime());
        REQUIRE(activations.setDeadline(200));
        REQUIRE(activations.recordWrite({ 150, 1 }));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 150, 2 }).getValue()) == 150);
        CHECK_FALSE(activations.getNextTime());
    }

    TEST_CASE("synthetic input alone activates once and ties with writes coalesce")
    {
        const auto mapping = OrdinalMapping::create(3).getValue();
        ReactiveActivations activations(mapping, 2);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 2 }).getValue()) == 0);
        REQUIRE(activations.setDeadline(100));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 100, 2 }).getValue()) == 100);
        CHECK_FALSE(activations.wasTriggered());
        REQUIRE(activations.setDeadline(200));
        REQUIRE(activations.recordWrite({ 200, 1 }));
        CHECK(activations.admitThrough(mapping.getPredecessor({ 200, 2 }).getValue()) == 200);
        CHECK(activations.wasTriggered());
        CHECK_FALSE(activations.getNextTime());
    }

    TEST_CASE("late publication and invalid deadlines cannot silently lose activations")
    {
        const auto mapping = OrdinalMapping::create(3).getValue();
        ReactiveActivations activations(mapping, 2);
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 2 }).getValue()) == 0);
        CHECK(activations.recordWrite({ 0, 1 }).getError().code == interfaces::StatusCode::eInternalError);
        CHECK(activations.recordWrite({ -1, 1 }).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(activations.recordWrite({ 1, 3 }).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(activations.setDeadline(0).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(activations.setDeadline(std::numeric_limits<int64_t>::max()).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        REQUIRE(activations.setDeadline(10));
        CHECK(activations.setDeadline(20).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(activations.getNextTime() == 10);
    }

    TEST_CASE("deadline validation matches setDeadline without changing state")
    {
        const auto mapping = OrdinalMapping::create(3).getValue();
        ReactiveActivations activations(mapping, 2);
        // Before the first admission every deadline is accepted, as setDeadline() ignores it.
        CHECK(activations.validateDeadline(std::numeric_limits<int64_t>::max()).hasValue());
        REQUIRE(activations.admitThrough(mapping.getPredecessor({ 0, 2 }).getValue()) == 0);
        CHECK(activations.validateDeadline(0).getError().code == interfaces::StatusCode::eInvalidArgument);
        // The ordinal of max - 1 at three positions per nanosecond overflows the mapping.
        CHECK(activations.validateDeadline(std::numeric_limits<int64_t>::max() - 1).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(activations.validateDeadline(10).hasValue());
        CHECK_FALSE(activations.getNextTime().has_value());
        REQUIRE(activations.setDeadline(10));
        CHECK(activations.validateDeadline(20).hasValue()); // Validation ignores the pending deadline.
        CHECK(activations.getNextTime() == 10);
    }
}

TEST_SUITE("Orchestration.ReactiveMappingGrowth")
{
    TEST_CASE("mapping adoption preserves pending publications deadlines and admission state")
    {
        const auto original = OrdinalMapping::create(4).getValue();
        const auto grown = original.withGrowth(10, 8).getValue().withGrowth(20, 16).getValue();
        ReactiveActivations activations(original, 2);
        CHECK(activations.getLatestPendingTime() == 0);
        REQUIRE(activations.admitThrough(original.getPredecessor({ 0, 2 }).getValue()) == 0);
        CHECK_FALSE(activations.getLatestPendingTime());
        REQUIRE(activations.recordWrite({ 5, 1 }));
        REQUIRE(activations.recordWrite({ 15, 1 }));
        REQUIRE(activations.recordWrite({ 25, 1 }));
        REQUIRE(activations.setDeadline(30));
        CHECK(activations.getLatestPendingTime() == 30);
        activations.updateMapping(grown);
        CHECK(activations.getNextTime() == 5);
        CHECK(activations.getLatestPendingTime() == 30);
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 5, 2 }).getValue()) == 5);
        CHECK(activations.wasTriggered());
        CHECK(activations.getLatestPendingTime() == 25);
        CHECK_FALSE(activations.admitThrough(original.getPredecessor({ 15, 2 }).getValue()));
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 15, 2 }).getValue()) == 15);
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 25, 2 }).getValue()) == 25);
        CHECK_FALSE(activations.getNextTime());
        CHECK_FALSE(activations.getLatestPendingTime());
        CHECK(activations.recordWrite({ 25, 1 }).getError().code == interfaces::StatusCode::eInternalError);
        REQUIRE(activations.setDeadline(40));
        CHECK(activations.getLatestPendingTime() == 40);
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 40, 2 }).getValue()) == 40);
        CHECK_FALSE(activations.wasTriggered());
    }

    TEST_CASE("queued bootstrap and feedback writes survive growth")
    {
        const auto original = OrdinalMapping::create(4).getValue();
        const auto grown = original.withGrowth(10, 8).getValue();
        ReactiveActivations activations(original, 1);
        REQUIRE(activations.recordWrite({ 0, 2 }));
        CHECK(activations.getLatestPendingTime() == 1);
        activations.updateMapping(grown);
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 0, 1 }).getValue()) == 0);
        CHECK_FALSE(activations.wasTriggered());
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 1, 1 }).getValue()) == 1);
        CHECK(activations.wasTriggered());
        REQUIRE(activations.recordWrite({ 10, 3 }));
        CHECK(activations.getLatestPendingTime() == 11);
        REQUIRE(activations.admitThrough(grown.getPredecessor({ 11, 1 }).getValue()) == 11);
        CHECK(activations.wasTriggered());
    }

    TEST_CASE("a write whose consumer coordinate is outside the mapping is refused")
    {
        // The consumer's position is not one the mapping orders, so no write can reach it.
        const auto mapping = OrdinalMapping::create(4).getValue();
        ReactiveActivations activations(mapping, 4);
        const auto refused = activations.recordWrite({ 0, 1 });
        REQUIRE_FALSE(refused);
        CHECK(refused.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(refused.getError().message == "Reactive consumer coordinate is outside the ordinal domain");
        CHECK_FALSE(activations.wasTriggered());
    }
}
