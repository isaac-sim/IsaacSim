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

#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

using namespace isaacsim::common::interfaces;

// A failure is built only from an explicit Unexpected, and only Result<void> defaults to success.
static_assert(!std::is_convertible_v<Status, Result<int>>);
static_assert(!std::is_convertible_v<Status, Unexpected>);
static_assert(!std::is_convertible_v<int, Result<void>>);
static_assert(!std::is_default_constructible_v<Result<int>>);

TEST_SUITE("Types")
{
    TEST_CASE("Result holds a value, including a successful false")
    {
        const Result<bool> result = false;
        CHECK(result.hasValue());
        CHECK(static_cast<bool>(result));
        CHECK_FALSE(result.getValue());
    }

    TEST_CASE("Result holds a tagged failure")
    {
        Result<int> result = Unexpected(Status{ StatusCode::eNotFound, "missing" });
        CHECK_FALSE(result.hasValue());
        CHECK_FALSE(static_cast<bool>(result));
        CHECK_EQ(result.getError().code, StatusCode::eNotFound);
        CHECK_EQ(result.getError().message, "missing");
    }

    TEST_CASE("Result<void> defaults to success and can fail")
    {
        const Result<void> success;
        CHECK(success.hasValue());

        const Result<void> failure = Unexpected(Status{ StatusCode::eTimeout, "late" });
        CHECK_FALSE(failure.hasValue());
        CHECK_FALSE(static_cast<bool>(failure));
        CHECK_EQ(failure.getError().code, StatusCode::eTimeout);
    }

    TEST_CASE("Result converts its value")
    {
        const Result<std::string> result = "text";
        CHECK_EQ(result.getValue(), "text");
    }

    TEST_CASE("Result exposes mutable value and failure")
    {
        Result<int> value = 1;
        value.getValue() = 2;
        CHECK_EQ(value.getValue(), 2);

        Result<int> failure = Unexpected(Status{ StatusCode::eNotFound, "missing" });
        failure.getError().code = StatusCode::eDataLoss;
        CHECK_EQ(failure.getError().code, StatusCode::eDataLoss);
    }

    TEST_CASE("Result copies keep the held failure")
    {
        const Result<int> failure = Unexpected(Status{ StatusCode::eNotFound, "missing" });
        const Result<int> copy = failure;
        CHECK_FALSE(copy.hasValue());
        CHECK_EQ(copy.getError().message, "missing");
    }

    TEST_CASE("Status defaults to an internal error")
    {
        CHECK_EQ(Status{}.code, StatusCode::eInternalError);
    }

    TEST_CASE("Result transfers move-only values")
    {
        Result<std::unique_ptr<int>> result = std::make_unique<int>(7);
        const std::unique_ptr<int> owner = std::move(result).getValue();
        REQUIRE(owner);
        CHECK_EQ(*owner, 7);
    }

    TEST_CASE("Result exposes values from constant temporaries")
    {
        const Result<std::string> result = "retained";
        static_assert(std::is_same_v<decltype(std::move(result).getValue()), const std::string&&>);
        CHECK_EQ(std::move(result).getValue(), "retained");
        const Result<void> completed;
        CHECK_NOTHROW(std::move(completed).getValue());
    }

    TEST_CASE("Result<Status> keeps value and failure distinct")
    {
        const Result<Status> value = Status{ StatusCode::eDataLoss, "value" };
        CHECK(value.hasValue());

        const Result<Status> failure = Unexpected(Status{ StatusCode::eDataLoss, "failure" });
        CHECK_FALSE(failure.hasValue());
    }

    TEST_CASE("Status keeps typed details")
    {
        const Result<int> failure =
            Unexpected(Status{ StatusCode::eTimeout,
                               "late",
                               { { "participant", std::string("physics") }, { "attempts", std::int64_t{ 3 } } } });
        REQUIRE_FALSE(failure.hasValue());
        CHECK_EQ(std::get<std::string>(failure.getError().details.at("participant")), "physics");
        CHECK_EQ(std::get<std::int64_t>(failure.getError().details.at("attempts")), 3);
    }

    TEST_CASE("Unexpected exposes the wrapped status")
    {
        Unexpected failure(Status{ StatusCode::eNotFound, "missing" });
        CHECK_EQ(failure.getStatus().code, StatusCode::eNotFound);
        CHECK_EQ(failure.getStatus().message, "missing");
        const Unexpected& view = failure;
        CHECK_EQ(view.getStatus().code, StatusCode::eNotFound);
    }

    TEST_CASE("Simulation view context defaults to a reactive view")
    {
        const SimulationViewContext context{ "controller" };
        CHECK_EQ(context.identity, "controller");
        CHECK_FALSE(context.rate.has_value());
        CHECK_FALSE(context.latency.has_value());
    }

    TEST_CASE("Rational rate defaults to 60 Hz")
    {
        const RationalRate rate;
        CHECK_EQ(rate.numerator, 60);
        CHECK_EQ(rate.denominator, 1);
    }
}
