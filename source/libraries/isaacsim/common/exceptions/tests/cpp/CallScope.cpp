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
#include <isaacsim/common/exceptions/details/CallScope.hpp>

#include <chrono>
#include <future>
#include <optional>
#include <stdexcept>

using namespace std::chrono_literals;
using namespace isaacsim::common::exceptions::details;

TEST_SUITE("CallScope")
{
    TEST_CASE("A thread has no call scope until it enters one, and the innermost scope applies until it ends")
    {
        CHECK(currentCallScope() == nullptr);
        const int firstRun = 0;
        const int secondRun = 0;
        const int provider = 0;
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        {
            const auto outer = enterCallScope(
                deadline, [] { return false; }, CallTarget{ 7, &firstRun, &provider });
            const auto* state = currentCallScope();
            REQUIRE(state != nullptr);
            CHECK(state->deadline == deadline);
            REQUIRE(state->cancelled);
            CHECK_FALSE(state->cancelled());
            REQUIRE(state->target.has_value());
            CHECK_EQ(state->target->stageId, 7);
            CHECK_EQ(state->target->expectedRun, &firstRun);
            CHECK_EQ(state->target->provider, &provider);
            {
                const auto inner = enterCallScope(
                    std::nullopt, [] { return true; }, CallTarget{ 8, &secondRun });
                const auto* nested = currentCallScope();
                REQUIRE(nested != nullptr);
                CHECK(nested != state);
                CHECK_FALSE(nested->deadline.has_value());
                CHECK(nested->cancelled());
                CHECK_EQ(nested->target->stageId, 8);
                CHECK_EQ(nested->target->expectedRun, &secondRun);
                CHECK_EQ(nested->target->provider, nullptr);
            }
            // Ending the inner scope restores the outer one as it was.
            CHECK(currentCallScope() == state);
            CHECK(state->deadline == deadline);
            CHECK_EQ(state->target->expectedRun, &firstRun);
        }
        CHECK(currentCallScope() == nullptr);
    }

    TEST_CASE("Admission clears the budget and the expected run of the innermost scope only")
    {
        const int run = 0;
        const auto deadline = std::chrono::steady_clock::now() + 1s;
        // Outside any scope it does nothing.
        admitCallScope();
        CHECK(currentCallScope() == nullptr);
        const auto outer = enterCallScope(
            deadline, [] { return true; }, CallTarget{ 3, &run });
        {
            const auto inner = enterCallScope(
                deadline, [] { return true; }, CallTarget{ 4, &run });
            admitCallScope();
            const auto* admitted = currentCallScope();
            REQUIRE(admitted != nullptr);
            CHECK_FALSE(admitted->deadline.has_value());
            CHECK_FALSE(admitted->cancelled);
            CHECK_FALSE(admitted->target.has_value());
        }
        const auto* kept = currentCallScope();
        REQUIRE(kept != nullptr);
        CHECK(kept->deadline == deadline);
        REQUIRE(kept->cancelled);
        CHECK(kept->cancelled());
        REQUIRE(kept->target.has_value());
        CHECK_EQ(kept->target->stageId, 3);
    }

    TEST_CASE("How a scope's reads deliver their values is off by default, and admission keeps it")
    {
        const int run = 0;
        {
            const auto plain = enterCallScope(std::nullopt, {}, std::nullopt);
            REQUIRE(currentCallScope() != nullptr);
            CHECK_FALSE(currentCallScope()->reads.snapshot);
            CHECK_FALSE(currentCallScope()->reads.nameStoredTypes);
        }
        const auto scope = enterCallScope(
            std::chrono::steady_clock::now() + 1s, [] { return false; }, CallTarget{ 3, &run },
            CallScopeReads{ true, true });
        admitCallScope();
        const auto* admitted = currentCallScope();
        REQUIRE(admitted != nullptr);
        CHECK_FALSE(admitted->deadline.has_value());
        CHECK_FALSE(admitted->target.has_value());
        CHECK(admitted->reads.snapshot);
        CHECK(admitted->reads.nameStoredTypes);
    }

    TEST_CASE("A call scope belongs to the thread that entered it")
    {
        const auto scope = enterCallScope(std::chrono::steady_clock::now() + 1s, {}, std::nullopt);
        REQUIRE(currentCallScope() != nullptr);
        CHECK(std::async(std::launch::async, [] { return currentCallScope() == nullptr; }).get());
        CHECK(currentCallScope() != nullptr);
    }

    TEST_CASE("A one-type scope applies to the thread that entered it until its outermost scope ends")
    {
        CHECK_FALSE(OneTypeScope::isActive());
        {
            const OneTypeScope outer;
            CHECK(OneTypeScope::isActive());
            {
                const OneTypeScope inner;
                CHECK(OneTypeScope::isActive());
            }
            // Ending a nested scope keeps the outer one.
            CHECK(OneTypeScope::isActive());
            auto other = std::async(std::launch::async, [] { return OneTypeScope::isActive(); });
            REQUIRE(other.wait_for(10s) == std::future_status::ready);
            CHECK_FALSE(other.get());
        }
        CHECK_FALSE(OneTypeScope::isActive());
    }

    TEST_CASE("A one-type scope ends when an exception leaves it")
    {
        CHECK_THROWS_AS(
            []
            {
                const OneTypeScope scope;
                REQUIRE(OneTypeScope::isActive());
                throw std::runtime_error("leaves the scope");
            }(),
            std::runtime_error);
        CHECK_FALSE(OneTypeScope::isActive());
    }
}
