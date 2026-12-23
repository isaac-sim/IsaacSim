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
#include <isaacsim/simulation/details/ActivationDeadline.hpp>

#include <chrono>

using isaacsim::simulation::details::ActivationDeadline;
using namespace std::chrono_literals;

TEST_SUITE("Orchestration.ActivationDeadline")
{
    TEST_CASE("missing ready participant expires after fifteen RUNNING seconds")
    {
        const ActivationDeadline::TimePoint start{};
        ActivationDeadline deadline(15s);
        deadline.setRunning(true, start);
        deadline.begin(start);
        CHECK_FALSE(deadline.isExpired(start + 15s - 1ns));
        CHECK(deadline.isExpired(start + 15s));
        REQUIRE(deadline.remaining(start + 15s).has_value());
        CHECK(*deadline.remaining(start + 15s) == ActivationDeadline::Clock::duration::zero());
    }

    TEST_CASE("paused intervals neither consume nor reset the remaining allowance")
    {
        const ActivationDeadline::TimePoint start{};
        ActivationDeadline deadline(15s);
        deadline.begin(start);
        CHECK_FALSE(deadline.isExpired(start + 1h));
        CHECK_FALSE(deadline.remaining(start + 1h).has_value());
        deadline.setRunning(true, start + 1h);
        deadline.setRunning(false, start + 1h + 6s);
        CHECK_FALSE(deadline.isExpired(start + 2h));
        CHECK_FALSE(deadline.remaining(start + 2h).has_value());
        deadline.setRunning(true, start + 2h);
        CHECK(*deadline.remaining(start + 2h) == 9s);
        CHECK_FALSE(deadline.isExpired(start + 2h + 9s - 1ns));
        CHECK(deadline.isExpired(start + 2h + 9s));
    }

    TEST_CASE("idle reactive participants never receive a progress deadline")
    {
        const ActivationDeadline::TimePoint start{};
        ActivationDeadline deadline(15s);
        deadline.setRunning(true, start);
        CHECK_FALSE(deadline.isExpired(start + 24h));
        CHECK_FALSE(deadline.remaining(start + 24h).has_value());
        deadline.begin(start + 24h);
        deadline.complete();
        CHECK_FALSE(deadline.isExpired(start + 48h));
        CHECK_FALSE(deadline.remaining(start + 48h).has_value());
    }

    TEST_CASE("each completed activation gives its successor the configured allowance")
    {
        const ActivationDeadline::TimePoint start{};
        ActivationDeadline deadline(250ms);
        deadline.setRunning(true, start);
        deadline.begin(start);
        CHECK_FALSE(deadline.isExpired(start + 200ms));
        deadline.complete();
        deadline.begin(start + 300ms);
        CHECK_FALSE(deadline.isExpired(start + 500ms));
        CHECK(deadline.isExpired(start + 550ms));
    }

    TEST_CASE("repeated lifecycle observation does not restart timing")
    {
        const ActivationDeadline::TimePoint start{};
        ActivationDeadline deadline(15s);
        deadline.setRunning(true, start);
        deadline.begin(start);
        deadline.setRunning(true, start + 14s);
        CHECK(deadline.isExpired(start + 15s));
        deadline.setRunning(false, start + 15s);
        CHECK(deadline.isExpired(start + 16s));
    }
}
