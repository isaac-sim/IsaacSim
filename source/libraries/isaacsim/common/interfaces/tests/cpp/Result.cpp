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
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ResultStorage.hpp>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

using namespace isaacsim::common::interfaces;

namespace
{

// Models error diagnostics whose move may allocate, including std::map on MSVC.
struct AllocatingError
{
    bool* fail;
    std::string diagnostic;

    AllocatingError(bool& failure, std::string message) : fail(&failure), diagnostic(std::move(message))
    {
    }

    AllocatingError(const AllocatingError& other) : fail(other.fail)
    {
        if (*fail)
        {
            throw std::runtime_error("copy failed");
        }
        diagnostic = other.diagnostic;
    }

    AllocatingError(AllocatingError&& other) : fail(other.fail)
    {
        if (*fail)
        {
            throw std::runtime_error("move failed");
        }
        diagnostic = std::move(other.diagnostic);
    }

    AllocatingError& operator=(const AllocatingError&) = default;
    AllocatingError& operator=(AllocatingError&&) = default;
};

struct CopyThrows
{
    int value;

    explicit CopyThrows(int source) : value(source)
    {
    }
    CopyThrows(const CopyThrows&)
    {
        throw std::runtime_error("copy failed");
    }
    CopyThrows(CopyThrows&&) noexcept = default;
    CopyThrows& operator=(const CopyThrows&) = default;
    CopyThrows& operator=(CopyThrows&&) = default;
};

struct AssignmentThrows
{
    int value;

    explicit AssignmentThrows(int source) : value(source)
    {
    }
    AssignmentThrows(const AssignmentThrows&) = default;
    AssignmentThrows(AssignmentThrows&&) noexcept = default;
    AssignmentThrows& operator=(const AssignmentThrows&)
    {
        value = -1;
        throw std::runtime_error("assignment failed");
    }
    AssignmentThrows& operator=(AssignmentThrows&&)
    {
        value = -2;
        throw std::runtime_error("assignment failed");
    }
};

struct OwnedValue
{
    int* live;

    explicit OwnedValue(int& count) : live(&count)
    {
        ++*live;
    }
    ~OwnedValue()
    {
        --*live;
    }
};

struct NonAssignable
{
    NonAssignable() = default;
    NonAssignable(const NonAssignable&) = default;
    NonAssignable(NonAssignable&&) = default;
    NonAssignable& operator=(const NonAssignable&) = delete;
    NonAssignable& operator=(NonAssignable&&) = delete;
};

struct CopyOnly
{
    int value = 0;

    CopyOnly() = default;
    CopyOnly(const CopyOnly&) = default;
    CopyOnly(CopyOnly&&) = delete;
    CopyOnly& operator=(const CopyOnly&) = default;
    CopyOnly& operator=(CopyOnly&&) = delete;
};

struct alignas(64) AlignedValue
{
    std::array<char, 128> data{};
};

template <class Value, class Error>
using Storage = details::ResultStorage<Value, Error>;

// Unsupported assignment does not prevent construction of a result.
static_assert(std::is_copy_constructible_v<Storage<AllocatingError, AllocatingError>>);
static_assert(std::is_move_constructible_v<Storage<AllocatingError, AllocatingError>>);
static_assert(!std::is_copy_assignable_v<Storage<AllocatingError, AllocatingError>>);
static_assert(!std::is_move_assignable_v<Storage<AllocatingError, AllocatingError>>);
static_assert(std::is_copy_assignable_v<Storage<int, AllocatingError>>);
static_assert(std::is_move_assignable_v<Storage<int, AllocatingError>>);
static_assert(std::is_copy_assignable_v<Storage<AllocatingError, int>>);
static_assert(std::is_move_assignable_v<Storage<AllocatingError, int>>);
static_assert(!std::is_nothrow_move_constructible_v<Storage<int, AllocatingError>>);
static_assert(!std::is_nothrow_move_assignable_v<Storage<int, AllocatingError>>);
static_assert(std::is_copy_assignable_v<Storage<void, AllocatingError>>);
static_assert(std::is_move_assignable_v<Storage<void, AllocatingError>>);
static_assert(!std::is_copy_assignable_v<Storage<NonAssignable, int>>);
static_assert(!std::is_move_assignable_v<Storage<int, NonAssignable>>);
static_assert(!std::is_copy_constructible_v<Storage<int, std::unique_ptr<int>>>);
static_assert(!std::is_copy_assignable_v<Storage<void, std::unique_ptr<int>>>);
static_assert(std::is_nothrow_move_constructible_v<Storage<CopyOnly, int>>);
static_assert(std::is_nothrow_move_assignable_v<Storage<CopyOnly, int>>);
static_assert(!std::is_copy_assignable_v<Storage<CopyOnly, CopyOnly>>);

using OwnerResult = Result<std::unique_ptr<OwnedValue>>;
static_assert(!std::is_copy_constructible_v<OwnerResult>);
static_assert(!std::is_copy_assignable_v<OwnerResult>);
static_assert(std::is_move_constructible_v<OwnerResult>);
static_assert(std::is_move_assignable_v<OwnerResult>);
static_assert(!std::is_default_constructible_v<Result<int>>);
static_assert(std::is_default_constructible_v<Result<void>>);
static_assert(!std::is_assignable_v<Result<void>&, int>);
static_assert(!std::is_copy_assignable_v<Result<NonAssignable>>);
static_assert(!std::is_move_assignable_v<Result<NonAssignable>>);
static_assert(std::is_same_v<decltype(std::declval<Result<int>&>().getValue()), int&>);
static_assert(std::is_same_v<decltype(std::declval<const Result<int>&>().getValue()), const int&>);
static_assert(std::is_same_v<decltype(std::declval<Result<int>&&>().getValue()), int&&>);
static_assert(std::is_same_v<decltype(std::declval<const Result<int>&&>().getValue()), const int&&>);
static_assert(std::is_same_v<decltype(std::declval<Result<void>&>().getValue()), void>);
static_assert(!noexcept(std::declval<Result<int>&>().getValue()));
static_assert(!noexcept(std::declval<Result<void>&>().getValue()));

// Qualify real payloads without assuming that Status moves are noexcept on every STL.
template <class Value>
void checkProductionTraits()
{
    using Stored = details::StoredValue<Value>;
    constexpr bool canCopy =
        std::is_copy_constructible_v<Stored> && std::is_copy_assignable_v<Stored> &&
        std::is_copy_constructible_v<Status> && std::is_copy_assignable_v<Status> &&
        (std::is_nothrow_move_constructible_v<Stored> || std::is_nothrow_move_constructible_v<Status>);
    constexpr bool canMove =
        std::is_move_constructible_v<Stored> && std::is_move_assignable_v<Stored> &&
        std::is_move_constructible_v<Status> && std::is_move_assignable_v<Status> &&
        (std::is_nothrow_move_constructible_v<Stored> || std::is_nothrow_move_constructible_v<Status>);
    static_assert(std::is_copy_assignable_v<Result<Value>> == canCopy);
    static_assert(std::is_move_assignable_v<Result<Value>> == canMove);
    static_assert(std::is_nothrow_move_constructible_v<Result<Value>> ==
                  (std::is_nothrow_move_constructible_v<Stored> && std::is_nothrow_move_constructible_v<Status>));
}

Status makeFailure()
{
    return Status{ StatusCode::eDataLoss,
                   "publication failed",
                   { { "participant", std::string("physics") },
                     { "attempts", std::int64_t{ 3 } },
                     { "retry", false },
                     { "time", 2.5 } } };
}

template <class Operation>
void checkFailure(Operation&& operation)
{
    try
    {
        operation();
        FAIL("getValue must throw on a failed result");
    }
    catch (const StatusError& error)
    {
        CHECK_EQ(error.getStatus().code, StatusCode::eDataLoss);
        CHECK_EQ(error.getStatus().message, "publication failed");
        CHECK_EQ(std::string(error.what()), "publication failed");
        CHECK(error.getStatus().details == makeFailure().details);
    }
}

} // namespace

TEST_SUITE("Result")
{
    TEST_CASE("checked access retains status diagnostics for every reference category")
    {
        Result<int> value = Unexpected(makeFailure());
        const Result<int> constant = value;
        checkFailure([&] { value.getValue(); });
        checkFailure([&] { constant.getValue(); });
        checkFailure([&] { std::move(constant).getValue(); });
        CHECK(value.getError().details == makeFailure().details);
        checkFailure([&] { std::move(value).getValue(); });
        CHECK_FALSE(value.hasValue());
    }

    TEST_CASE("void access checks failure and succeeds without a payload")
    {
        Result<void> value;
        const Result<void> constant;
        CHECK_NOTHROW(value.getValue());
        CHECK_NOTHROW(constant.getValue());
        CHECK_NOTHROW(std::move(value).getValue());
        CHECK_NOTHROW(std::move(constant).getValue());
        value = Unexpected(makeFailure());
        const Result<void> failed = value;
        checkFailure([&] { value.getValue(); });
        checkFailure([&] { failed.getValue(); });
        checkFailure([&] { std::move(failed).getValue(); });
        checkFailure([&] { std::move(value).getValue(); });
        value = Result<void>();
        CHECK(value.hasValue());
        CHECK_NOTHROW(value.getValue());
    }

    TEST_CASE("failed alternative construction preserves the original result")
    {
        bool fail = false;
        Storage<int, AllocatingError> value(std::in_place_index<0>, 42);
        Storage<int, AllocatingError> error(std::in_place_index<1>, fail, "diagnostic");
        fail = true;
        CHECK_THROWS_AS(value = error, std::runtime_error);
        REQUIRE(value.hasValue());
        CHECK_EQ(value.getValue(), 42);
        CHECK_THROWS_AS(value = std::move(error), std::runtime_error);
        REQUIRE(value.hasValue());
        CHECK_EQ(value.getValue(), 42);
        REQUIRE_FALSE(error.hasValue());
        CHECK_EQ(error.getError().diagnostic, "diagnostic");
        fail = false;
        value = std::move(error);
        REQUIRE_FALSE(value.hasValue());
        CHECK_EQ(value.getError().diagnostic, "diagnostic");
        value = Storage<int, AllocatingError>(std::in_place_index<0>, 7);
        REQUIRE(value.hasValue());
        CHECK_EQ(value.getValue(), 7);

        Storage<AllocatingError, int> successful(std::in_place_index<0>, fail, "value");
        Storage<AllocatingError, int> rejected(std::in_place_index<1>, 19);
        fail = true;
        CHECK_THROWS_AS(rejected = successful, std::runtime_error);
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError(), 19);
        CHECK_THROWS_AS(rejected = std::move(successful), std::runtime_error);
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError(), 19);
        fail = false;
        rejected = successful;
        REQUIRE(rejected.hasValue());
        CHECK_EQ(rejected.getValue().diagnostic, "value");
        rejected = Storage<AllocatingError, int>(std::in_place_index<1>, 23);
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError(), 23);
    }

    TEST_CASE("staging a nothrow-movable replacement preserves the previous alternative")
    {
        Storage<CopyThrows, int> value(std::in_place_index<0>, 7);
        Storage<CopyThrows, int> error(std::in_place_index<1>, 19);
        CHECK_THROWS_AS(error = value, std::runtime_error);
        REQUIRE_FALSE(error.hasValue());
        CHECK_EQ(error.getError(), 19);
        error = std::move(value);
        REQUIRE(error.hasValue());
        CHECK_EQ(error.getValue().value, 7);

        Storage<int, CopyThrows> original(std::in_place_index<0>, 42);
        Storage<int, CopyThrows> failure(std::in_place_index<1>, 23);
        CHECK_THROWS_AS(original = failure, std::runtime_error);
        REQUIRE(original.hasValue());
        CHECK_EQ(original.getValue(), 42);
        original = std::move(failure);
        REQUIRE_FALSE(original.hasValue());
        CHECK_EQ(original.getError().value, 23);
    }

    TEST_CASE("public Result preserves full diagnostics when value construction fails")
    {
        bool fail = false;
        Result<AllocatingError> source = AllocatingError(fail, "value");
        Result<AllocatingError> rejected = Unexpected(makeFailure());
        fail = true;
        // Some STLs allow Status moves to throw. Such a combination remains
        // constructible, but cannot support result-to-result assignment.
        const auto verify = [&](auto& destination, auto& value)
        {
            using CheckedResult = std::decay_t<decltype(destination)>;
            if constexpr (std::is_copy_assignable_v<CheckedResult>)
            {
                CHECK_THROWS_AS(destination = value, std::runtime_error);
                REQUIRE_FALSE(destination.hasValue());
                CHECK(destination.getError().details == makeFailure().details);
                CHECK_THROWS_AS(destination = std::move(value), std::runtime_error);
                REQUIRE_FALSE(destination.hasValue());
                CHECK_EQ(destination.getError().message, "publication failed");
                fail = false;
                destination = value;
                REQUIRE(destination.hasValue());
                CHECK_EQ(destination.getValue().diagnostic, "value");
            }
        };
        verify(rejected, source);
    }

    TEST_CASE("void remains successful when error construction fails")
    {
        bool fail = false;
        Storage<void, AllocatingError> success(std::in_place_index<0>);
        Storage<void, AllocatingError> failure(std::in_place_index<1>, fail, "diagnostic");
        fail = true;
        CHECK_THROWS_AS(success = failure, std::runtime_error);
        CHECK(success.hasValue());
        CHECK_THROWS_AS(success = std::move(failure), std::runtime_error);
        CHECK(success.hasValue());
        fail = false;
        success = failure;
        REQUIRE_FALSE(success.hasValue());
        CHECK_EQ(success.getError().diagnostic, "diagnostic");
        success = Storage<void, AllocatingError>(std::in_place_index<0>);
        CHECK(success.hasValue());
    }

    TEST_CASE("same-alternative assignment can throw without losing the alternative")
    {
        Storage<AssignmentThrows, int> value(std::in_place_index<0>, 7);
        Storage<AssignmentThrows, int> other(std::in_place_index<0>, 8);
        CHECK_THROWS_AS(value = other, std::runtime_error);
        REQUIRE(value.hasValue());
        CHECK_EQ(value.getValue().value, -1);
        CHECK_THROWS_AS(value = std::move(other), std::runtime_error);
        REQUIRE(value.hasValue());
        CHECK_EQ(value.getValue().value, -2);

        Storage<int, AssignmentThrows> error(std::in_place_index<1>, 7);
        Storage<int, AssignmentThrows> otherError(std::in_place_index<1>, 8);
        CHECK_THROWS_AS(error = otherError, std::runtime_error);
        REQUIRE_FALSE(error.hasValue());
        CHECK_EQ(error.getError().value, -1);
        CHECK_THROWS_AS(error = std::move(otherError), std::runtime_error);
        REQUIRE_FALSE(error.hasValue());
        CHECK_EQ(error.getError().value, -2);
    }

    TEST_CASE("move construction may throw and leaves the source alternative valid")
    {
        bool fail = false;
        Storage<int, AllocatingError> source(std::in_place_index<1>, fail, "diagnostic");
        fail = true;
        CHECK_THROWS_AS((Storage<int, AllocatingError>(std::move(source))), std::runtime_error);
        REQUIRE_FALSE(source.hasValue());
        CHECK_EQ(source.getError().diagnostic, "diagnostic");
    }

    TEST_CASE("move-only payloads have exactly one owner across transitions")
    {
        int live = 0;
        {
            OwnerResult first = std::make_unique<OwnedValue>(live);
            OwnerResult second = Unexpected(makeFailure());
            CHECK_EQ(live, 1);
            second = std::move(first);
            REQUIRE(second.hasValue());
            CHECK_EQ(live, 1);
            CHECK_FALSE(first.getValue());
            second = Unexpected(makeFailure());
            CHECK_EQ(live, 0);
            second = std::make_unique<OwnedValue>(live);
            OwnerResult third = std::move(second);
            CHECK_EQ(live, 1);
            auto owner = std::move(third).getValue();
            REQUIRE(owner);
            CHECK_EQ(live, 1);
        }
        CHECK_EQ(live, 0);

        Storage<void, std::unique_ptr<int>> failure(std::in_place_index<1>, std::make_unique<int>(17));
        auto moved = std::move(failure);
        REQUIRE_FALSE(moved.hasValue());
        CHECK_EQ(*moved.getError(), 17);
        CHECK_FALSE(failure.getError());
    }

    TEST_CASE("copy move and self assignment preserve value and error tags")
    {
        Result<std::string> first = "text";
        Result<std::string> second = "old";
        second = first;
        CHECK_EQ(second.getValue(), "text");
        auto* alias = &second;
        second = *alias;
        CHECK_EQ(second.getValue(), "text");
        second = std::move(*alias);
        CHECK_EQ(second.getValue(), "text");
        second = Unexpected(makeFailure());
        first = second;
        CHECK(first.getError().details == makeFailure().details);
        second = *alias;
        CHECK(second.getError().details == makeFailure().details);
        second = std::move(*alias);
        CHECK(second.getError().details == makeFailure().details);
        first = "restored";
        second = std::move(first);
        CHECK_EQ(second.getValue(), "restored");
        const Unexpected error(makeFailure());
        second = error;
        CHECK(second.getError().details == error.getStatus().details);
    }

    TEST_CASE("copy-only payloads use the available copy fallback")
    {
        Storage<CopyOnly, int> value(std::in_place_index<0>);
        value.getValue().value = 42;
        auto copy = std::move(value);
        REQUIRE(copy.hasValue());
        CHECK_EQ(copy.getValue().value, 42);
        Storage<CopyOnly, int> error(std::in_place_index<1>, 19);
        error = std::move(copy);
        REQUIRE(error.hasValue());
        CHECK_EQ(error.getValue().value, 42);
    }

    TEST_CASE("storage overlaps alternatives and respects payload alignment")
    {
        struct SeparateSlots
        {
            std::optional<AlignedValue> value;
            std::optional<Status> error;
        };
        CHECK_LT(sizeof(Result<AlignedValue>), sizeof(SeparateSlots));
        CHECK_GE(alignof(Result<AlignedValue>), alignof(AlignedValue));
        Result<AlignedValue> result = AlignedValue{};
        CHECK_EQ(reinterpret_cast<std::uintptr_t>(&result.getValue()) % alignof(AlignedValue), 0);
        result = Unexpected(makeFailure());
        result = AlignedValue{};
        CHECK_EQ(reinterpret_cast<std::uintptr_t>(&result.getValue()) % alignof(AlignedValue), 0);
    }

    TEST_CASE("moving an error message into the value preserves its storage")
    {
        const std::string message(256, 'x');
        Result<std::string> result = Unexpected(Status{ StatusCode::eDataLoss, message, {} });
        result = std::move(result.getError().message);
        REQUIRE(result.hasValue());
        CHECK_EQ(result.getValue(), message);
    }

    TEST_CASE("production payload traits follow the platform assignment constraints")
    {
        checkProductionTraits<void>();
        checkProductionTraits<bool>();
        checkProductionTraits<Timestamp>();
        checkProductionTraits<SimulationTiming>();
        checkProductionTraits<Values>();
        checkProductionTraits<Parameter>();
        checkProductionTraits<std::optional<Timestamp>>();
        checkProductionTraits<std::vector<bool>>();
        checkProductionTraits<std::vector<VariantSets>>();
        checkProductionTraits<std::vector<VariantSelection>>();
        checkProductionTraits<std::string>();
        checkProductionTraits<std::vector<std::string>>();
        checkProductionTraits<Query>();
        checkProductionTraits<std::shared_ptr<IData>>();
        checkProductionTraits<std::unique_ptr<IWaitHandle>>();
    }
}
