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
#include <isaacsim/simulation/details/WriteAdmission.hpp>

#include <chrono>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;

using isaacsim::simulation::details::computeOutputTimestamp;
using isaacsim::simulation::details::WriteAdmission;
using namespace std::chrono_literals;

TEST_SUITE("Orchestration.WriteAdmission")
{
    TEST_CASE("overlapping writes conflict within one activation even with higher output latency")
    {
        WriteAdmission ledger;
        WriteAdmission::Activation activation;
        auto first = ledger.prepare({ "/B", "/A" }, "value", 10, &activation);
        REQUIRE(first.hasValue());
        first.getValue().commit();
        auto overlap = ledger.prepare({ "/C", "/A" }, "value", 11, &activation);
        REQUIRE_FALSE(overlap.hasValue());
        CHECK(overlap.getError().code == interfaces::StatusCode::eWriteConflict);
        CHECK(std::get<std::string>(overlap.getError().details.at("path")) == "/A");
        // The non-conflicting first row of a rejected batch was not consumed.
        auto valid = ledger.prepare({ "/C" }, "value", 11, &activation);
        REQUIRE(valid.hasValue());
        valid.getValue().commit();
        auto differentAttribute = ledger.prepare({ "/A" }, "other", 10, &activation);
        REQUIRE(differentAttribute.hasValue());
        differentAttribute.getValue().commit();
        activation.clear();
        auto next = ledger.prepare({ "/A" }, "value", 11, &activation);
        REQUIRE(next.hasValue());
        next.getValue().commit();
    }

    TEST_CASE("abandoned preparation and duplicate keys never consume write coordinates")
    {
        WriteAdmission ledger;
        WriteAdmission::Activation activation;
        {
            auto abandoned = ledger.prepare({ "/A" }, "value", 5, &activation);
            REQUIRE(abandoned.hasValue());
            // Simulates a value/shape validation error before accepting ownership.
        }
        auto duplicate = ledger.prepare({ "/A", "/A" }, "value", 5, &activation);
        REQUIRE_FALSE(duplicate.hasValue());
        CHECK(duplicate.getError().code == interfaces::StatusCode::eWriteConflict);
        auto retry = ledger.prepare({ "/A" }, "value", 5, &activation);
        REQUIRE(retry.hasValue());
        auto retained = std::move(retry.getValue());
        retained.commit();
        retained.commit();
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 6, &activation).hasValue());
    }

    TEST_CASE("global pair timestamps stay strict across participants and activation boundaries")
    {
        WriteAdmission ledger;
        WriteAdmission::Activation first;
        WriteAdmission::Activation second;
        auto admitted = ledger.prepare({ "/A" }, "value", 20, &first);
        REQUIRE(admitted.hasValue());
        admitted.getValue().commit();
        first.clear();
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 20, &first).hasValue());
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 19, &second).hasValue());
        auto next = ledger.prepare({ "/A" }, "value", 21, &second);
        REQUIRE(next.hasValue());
        next.getValue().commit();
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 21).hasValue());
        auto outside = ledger.prepare({ "/A" }, "value", 22);
        REQUIRE(outside.hasValue());
        outside.getValue().commit();
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 22).hasValue());
    }

    TEST_CASE("a batch outside an activation may write a column again only at a later time")
    {
        WriteAdmission ledger;
        const std::vector<std::string> paths{ "/A", "/B" };
        const std::string attribute = "value";
        auto later = ledger.prepare({ { &paths, &attribute, 5 }, { &paths, &attribute, 6 } });
        REQUIRE(later.hasValue());
        later.getValue().commit();
        // The batch records each column's latest time.
        CHECK_FALSE(ledger.prepare({ "/A" }, "value", 6).hasValue());
        CHECK(ledger.prepare({ "/B" }, "value", 7).hasValue());
        const auto earlier = ledger.prepare({ { &paths, &attribute, 8 }, { &paths, &attribute, 8 } });
        REQUIRE_FALSE(earlier.hasValue());
        CHECK(earlier.getError().code == interfaces::StatusCode::eWriteConflict);
        CHECK(std::get<std::string>(earlier.getError().details.at("path")) == "/A");
        // A rejected batch records nothing, including the columns it named first.
        CHECK(ledger.prepare({ "/A" }, "value", 7).hasValue());
    }

    TEST_CASE("an activation's written columns outlast other activations' writes and are kept per ledger")
    {
        WriteAdmission first;
        WriteAdmission second;
        WriteAdmission::Activation activation;
        WriteAdmission::Activation other;
        const auto admit = [](WriteAdmission& ledger, const std::string& path, interfaces::Timestamp time,
                              WriteAdmission::Activation* by)
        {
            auto prepared = ledger.prepare({ path }, "value", time, by);
            REQUIRE(prepared.hasValue());
            prepared.getValue().commit();
        };
        admit(first, "/A", 1, &activation);
        admit(first, "/B", 2, &activation);
        // Another activation writing the column later does not make it new to the first.
        admit(first, "/A", 2, &other);
        CHECK_FALSE(first.prepare({ "/A" }, "value", 3, &activation).hasValue());
        CHECK_FALSE(first.prepare({ "/C", "/B" }, "value", 3, &activation).hasValue());
        // A batch whose columns fall between ones already written keeps each of them found.
        admit(first, "/D", 3, &activation);
        WriteAdmission::Activation spread;
        admit(first, "/B", 4, &spread);
        auto around = first.prepare({ "/D", "/A" }, "value", 5, &spread);
        REQUIRE(around.hasValue());
        around.getValue().commit();
        for (const std::string path : { "/A", "/B", "/D" })
        {
            CAPTURE(path);
            CHECK_FALSE(first.prepare({ path }, "value", 6, &spread).hasValue());
        }
        CHECK(first.prepare({ "/C" }, "value", 6, &spread).hasValue());
        // A copy of an activation keeps its own set from then on.
        WriteAdmission::Activation copy = activation;
        admit(first, "/C", 3, &copy);
        CHECK(first.prepare({ "/C" }, "value", 4, &activation).hasValue());
        // Another ledger, or this activation after it is cleared, takes the column again.
        CHECK(second.prepare({ "/A" }, "value", 1, &activation).hasValue());
        activation.clear();
        CHECK(first.prepare({ "/A" }, "value", 6, &activation).hasValue());
    }

    TEST_CASE("added latency is nonnegative additive and bounded without timestamp overflow")
    {
        REQUIRE(computeOutputTimestamp(10, 2ns, 3ns, 5ns).hasValue());
        CHECK(computeOutputTimestamp(10, 2ns, 3ns, 5ns).getValue() == 15);
        CHECK(computeOutputTimestamp(10, 0ns, 0ns, 5ns).getValue() == 10);
        CHECK_FALSE(computeOutputTimestamp(10, 2ns, -1ns, 5ns).hasValue());
        CHECK_FALSE(computeOutputTimestamp(10, -1ns, 1ns, 5ns).hasValue());
        CHECK_FALSE(computeOutputTimestamp(10, 2ns, 4ns, 5ns).hasValue());
        CHECK_FALSE(computeOutputTimestamp(10, 0ns, 0ns, -1ns).hasValue());
        constexpr auto maximum = std::numeric_limits<int64_t>::max();
        CHECK_FALSE(computeOutputTimestamp(maximum, 0ns, 1ns, 1ns).hasValue());
        CHECK_FALSE(
            computeOutputTimestamp(0, interfaces::Duration(maximum), 1ns, interfaces::Duration(maximum)).hasValue());
        CHECK(computeOutputTimestamp(maximum - 1, 0ns, 1ns, 1ns).getValue() == maximum);
    }

    TEST_CASE("a jitter drop can conflict even when both latency values fit the sampling gap")
    {
        WriteAdmission ledger;
        WriteAdmission::Activation activation;
        const auto firstTime = computeOutputTimestamp(0, 0ns, 10ns, 10ns);
        const auto nextTime = computeOutputTimestamp(10, 0ns, 0ns, 10ns);
        REQUIRE(firstTime.hasValue());
        REQUIRE(nextTime.hasValue());
        auto first = ledger.prepare({ "/A" }, "value", firstTime.getValue(), &activation);
        REQUIRE(first.hasValue());
        first.getValue().commit();
        activation.clear();
        const auto conflict = ledger.prepare({ "/A" }, "value", nextTime.getValue(), &activation);
        REQUIRE_FALSE(conflict.hasValue());
        CHECK(conflict.getError().code == interfaces::StatusCode::eWriteConflict);
        // A new instance has no timestamps or activation state from the old one.
        WriteAdmission independent;
        CHECK(independent.prepare({ "/A" }, "value", 0).hasValue());
    }
}
