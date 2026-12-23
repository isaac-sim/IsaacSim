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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace progression = isaacsim::common::interfaces::details::progression;
using isaacsim::common::interfaces::Query;
using isaacsim::common::interfaces::Result;
using isaacsim::common::interfaces::Status;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::Timestamp;
using isaacsim::common::interfaces::Unexpected;
using isaacsim::common::interfaces::Values;

namespace
{

/** @brief Data whose /__sp holds the values set in values; other attributes are not readable yet. */
class RootData final : public isaacsim::common::interfaces::IData
{
public:
    std::map<std::string, Values, std::less<>> values;
    mutable std::vector<std::string> paths;

    Result<Values> read(const Query& query, std::string_view attribute, std::optional<Timestamp> /*time*/) const override
    {
        const auto* list = isaacsim::common::interfaces::details::QueryAccess::pathList(query);
        REQUIRE(list != nullptr);
        paths.insert(paths.end(), list->begin(), list->end());
        const auto found = values.find(attribute);
        if (found == values.end())
        {
            return Unexpected(Status{ StatusCode::eOutOfRange, "not yet", {} });
        }
        return found->second;
    }
    Result<void> write(const Query& /*query*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<Timestamp> /*time*/) override
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "", {} });
    }
};

} // namespace

TEST_SUITE("isaacsim.common.interfaces.ProgressionSchema")
{
    TEST_CASE("The schema lists every attribute once, in enumerator order, with the protocol's wire names")
    {
        // The wire names of the OV Sim progression protocol, in its attribute order.
        constexpr std::string_view names[] = {
            "__sp:position",
            "__sp:reactive",
            "__sp:externalInputs",
            "__sp:inputs",
            "__sp:initOrdinal",
            "__sp:timeZeroOrdinal",
            "__sp:roleCount",
            "__sp:outputWatermarkNs",
            "__sp:outputWatermarkOrdinal",
            "__sp:outputTimesNs",
            "__sp:inputWatermarkNs",
            "__sp:nextActivationMinNs",
            "__sp:error",
            "__sp:deadlineNs",
            "__sp:latencyMinNs",
            "__sp:requestedState",
            "__sp:requestedRunUntilNs",
            "__sp:runUntilNs",
            "__sp:runState",
            "__sp:failure",
            "__sp:retentionWindowNs",
            "__sp:runAheadLimitNs",
            "__sp:holdHorizonNs",
            "__sp:holdRearmMarginNs",
            "__sp:stallBudgetNs",
            "__sp:stallCheckPeriodNs",
            "__sp:firstStallBudgetNs",
            "__sp:rateNumerator",
            "__sp:rateDenominator",
            "__sp:outputRateNumerator",
            "__sp:outputRateDenominator",
            "__sp:latencyMinDivisor",
            "__sp:trailingOutputs",
        };
        REQUIRE_EQ(std::size(names), progression::g_kAttributeCount);
        CHECK_EQ(progression::g_kAttributeCount, 33);
        const auto divisor = progression::getAttributeSchema(progression::Attribute::eLatencyMinDivisor);
        CHECK_EQ(divisor.valueType, progression::ValueType::eInt64);
        CHECK_EQ(divisor.prim, progression::PrimKind::eEndpoint);
        CHECK_EQ(progression::getAttributeSchema(progression::Attribute::eTrailingOutputs).valueType,
                 progression::ValueType::eBool);
        std::set<std::string_view> seen;
        for (size_t index = 0; index < progression::g_kAttributeCount; ++index)
        {
            const auto& row = progression::g_kAttributeSchema[index];
            CAPTURE(index);
            CHECK_EQ(static_cast<size_t>(row.attribute), index);
            CHECK_EQ(std::string(row.name), std::string(names[index]));
            CHECK(progression::isReservedAttributeName(row.name));
            CHECK(seen.insert(row.name).second);
            const auto found = progression::findAttributeSchema(row.name);
            REQUIRE(found.has_value());
            CHECK_EQ(found->attribute, row.attribute);
        }
        CHECK_FALSE(progression::findAttributeSchema("__sp:unknown").has_value());
        CHECK_FALSE(progression::findAttributeSchema("position").has_value());
    }

    TEST_CASE("Rows carry the protocol's types, prims and writers")
    {
        using progression::Attribute;
        using progression::PrimKind;
        using progression::ValueType;
        using progression::Writer;
        const auto& times = progression::getAttributeSchema(Attribute::eOutputTimesNs);
        CHECK_EQ(times.valueType, ValueType::eInt64Array);
        CHECK_EQ(times.prim, PrimKind::eEndpoint);
        CHECK_EQ(times.writer, Writer::eEndpoint);
        const auto& zero = progression::getAttributeSchema(Attribute::eTimeZeroOrdinal);
        CHECK_EQ(zero.valueType, ValueType::eInt64);
        CHECK_EQ(zero.prim, PrimKind::eRoot);
        CHECK_EQ(zero.writer, Writer::eStaging);
        CHECK_EQ(progression::getAttributeSchema(Attribute::eRunState).valueType, ValueType::eToken);
        CHECK_EQ(progression::getAttributeSchema(Attribute::eInputs).valueType, ValueType::eStringArray);
        CHECK_EQ(progression::getAttributeSchema(Attribute::eReactive).valueType, ValueType::eBool);
        CHECK_EQ(progression::getAttributeSchema(Attribute::eFailure).valueType, ValueType::eString);
        CHECK_EQ(progression::getAttributeSchema(Attribute::eRequestedState).writer, Writer::eControl);
        static_assert(progression::getAttributeSchema(Attribute::eRoleCount).name == "__sp:roleCount");
    }

    TEST_CASE("Reserved names and endpoint prims are recognized")
    {
        CHECK(progression::isReservedPrimPath("/__sp"));
        CHECK(progression::isReservedPrimPath("/__sp/physics"));
        CHECK(progression::isReservedPrimPath("/__sp/__oip"));
        CHECK_FALSE(progression::isReservedPrimPath("/__spare"));
        CHECK_FALSE(progression::isReservedPrimPath("/World/__sp"));
        CHECK_FALSE(progression::isReservedAttributeName("_sp:position"));
        CHECK_EQ(std::string(progression::getEndpointName("/__sp/physics").value()), "physics");
        CHECK_EQ(std::string(progression::getEndpointName("/__sp/World/Lidar").value()), "World/Lidar");
        CHECK_EQ(std::string(progression::getEndpointName(progression::g_kOutsideInEndpointPrimPath).value()),
                 std::string(progression::g_kOutsideInEndpointName));
        CHECK_FALSE(progression::getEndpointName("/__sp").has_value());
        CHECK_FALSE(progression::getEndpointName("/__sp/").has_value());
        CHECK_FALSE(progression::getEndpointName("/World/physics").has_value());
        // A read selects a reserved prim when its explicit paths name one; filters select none by path.
        CHECK(progression::selectsReservedPrim(Query(std::vector<std::string>{ "/World", "/__sp" })));
        CHECK(progression::selectsReservedPrim(Query(std::string("/__sp/physics"))));
        CHECK_FALSE(progression::selectsReservedPrim(Query(std::vector<std::string>{ "/World", "/__spare" })));
        CHECK_FALSE(progression::selectsReservedPrim(Query(std::vector<std::string>{})));
        Query filtered;
        filtered.has("__sp:roleCount");
        CHECK_FALSE(progression::selectsReservedPrim(filtered));
    }

    TEST_CASE("Run state tokens round-trip")
    {
        using progression::RunState;
        for (const auto state : { RunState::eRunning, RunState::ePaused, RunState::eStopped, RunState::eFailed })
        {
            CHECK_EQ(progression::parseRunStateToken(progression::getRunStateToken(state)).value(), state);
        }
        CHECK_EQ(std::string(progression::getRunStateToken(RunState::ePaused)), "paused");
        CHECK_FALSE(progression::parseRunStateToken("Running").has_value());
        CHECK_FALSE(progression::parseRunStateToken("").has_value());
    }

    TEST_CASE("Sentinels match the protocol")
    {
        CHECK_EQ(progression::g_kInitializationTimeNs, -1);
        CHECK_EQ(progression::g_kNoRunUntilNs, std::numeric_limits<int64_t>::max());
        CHECK_EQ(progression::g_kNoDeadlineNs, std::numeric_limits<int64_t>::max());
        CHECK_EQ(progression::g_kDeclarerStagedOutputWatermarkNs, std::numeric_limits<int64_t>::min());
        CHECK_EQ(progression::g_kNoNextActivationMinNs, std::numeric_limits<int64_t>::min());
    }

    TEST_CASE("The time mapping maps times and positions to ordinals and back")
    {
        const progression::TimeMapping mapping{ 10, 3 };
        REQUIRE(mapping.isValid());
        CHECK_EQ(mapping.getOrdinal(0, 0).value(), 10);
        CHECK_EQ(mapping.getOrdinal(4, 1).value(), 23);
        CHECK_EQ(mapping.getStepEnd(4).value(), 24);
        CHECK_FALSE(mapping.getOrdinal(-1, 0).has_value());
        CHECK_FALSE(mapping.getOrdinal(0, 3).has_value());
        CHECK_FALSE(mapping.getOrdinal(0, -1).has_value());
        CHECK_FALSE(mapping.getOrdinal(std::numeric_limits<int64_t>::max() / 3, 0).has_value());
        // Only step ends and step starts name a time.
        CHECK_EQ(mapping.getTimeEndingAt(24).value(), 4);
        CHECK_FALSE(mapping.getTimeEndingAt(23).has_value());
        CHECK_FALSE(mapping.getTimeEndingAt(9).has_value());
        CHECK_EQ(mapping.getTimeStartingAt(22).value(), 4);
        CHECK_FALSE(mapping.getTimeStartingAt(23).has_value());
        CHECK_FALSE(mapping.getTimeStartingAt(9).has_value());
        // Progress below a step's end leaves the previous step the latest complete one.
        CHECK_EQ(mapping.getCompletedTime(9), -1);
        CHECK_EQ(mapping.getCompletedTime(11), -1);
        CHECK_EQ(mapping.getCompletedTime(12), 0);
        CHECK_EQ(mapping.getCompletedTime(23), 3);
        CHECK_EQ(mapping.getCompletedTime(24), 4);
        CHECK_EQ(mapping.getTimeOf(9), 0);
        CHECK_EQ(mapping.getTimeOf(23), 4);
        CHECK_EQ(mapping.getPositionOf(23), 1);
        CHECK_EQ(mapping.getPositionOf(9), 0);
        for (int64_t time = 0; time < 20; ++time)
        {
            CHECK_EQ(mapping.getTimeEndingAt(mapping.getStepEnd(time).value()).value(), time);
            CHECK_EQ(mapping.getTimeStartingAt(mapping.getOrdinal(time, 0).value()).value(), time);
            CHECK_EQ(mapping.getCompletedTime(mapping.getStepEnd(time).value()), time);
        }
        CHECK_FALSE(progression::TimeMapping{ 1, 3 }.isValid());
        CHECK_FALSE(progression::TimeMapping{ 2, 0 }.isValid());
        CHECK_FALSE(progression::TimeMapping{ std::numeric_limits<int64_t>::max(), 2 }.isValid());
        CHECK_FALSE(progression::TimeMapping{ 1, 3 }.getOrdinal(0, 0).has_value());

        // The largest valid mappings end their first step at the last ordinal. Constant evaluation rejects signed
        // overflow, so these checks fail to compile if a bound overflows.
        constexpr auto maximum = std::numeric_limits<int64_t>::max();
        static_assert(progression::TimeMapping{ maximum, 1 }.getTimeEndingAt(maximum).value() == 0);
        static_assert(progression::TimeMapping{ maximum, 1 }.getCompletedTime(maximum) == 0);
        static_assert(progression::TimeMapping{ maximum - 2, 3 }.getTimeEndingAt(maximum).value() == 0);
        static_assert(progression::TimeMapping{ maximum - 2, 3 }.getCompletedTime(maximum) == 0);
        static_assert(progression::TimeMapping{ maximum - 2, 3 }.getCompletedTime(maximum - 1) == -1);
        for (const progression::TimeMapping edge :
             { progression::TimeMapping{ maximum, 1 }, progression::TimeMapping{ maximum - 2, 3 } })
        {
            CAPTURE(edge.roleCount);
            REQUIRE(edge.isValid());
            CHECK_EQ(edge.getStepEnd(0).value(), maximum);
            CHECK_FALSE(edge.getStepEnd(1).has_value());
            CHECK_EQ(edge.getTimeEndingAt(maximum).value(), 0);
            CHECK_EQ(edge.getCompletedTime(maximum), 0);
            CHECK_EQ(edge.getCompletedTime(maximum - 1), -1);
            CHECK_EQ(edge.getTimeStartingAt(edge.timeZeroOrdinal).value(), 0);
            CHECK_EQ(edge.getTimeOf(maximum), 0);
        }
    }

    TEST_CASE("The time mapping is read from /__sp")
    {
        RootData data;
        data.values.insert_or_assign(
            "__sp:timeZeroOrdinal", Values(isaacsim::common::array::Array(std::vector<int64_t>{ 17 })));
        data.values.insert_or_assign("__sp:roleCount", Values(isaacsim::common::array::Array(std::vector<int64_t>{ 4 })));
        auto mapping = progression::readTimeMapping(data);
        REQUIRE(mapping);
        CHECK_EQ(mapping.getValue().timeZeroOrdinal, 17);
        CHECK_EQ(mapping.getValue().roleCount, 4);
        CHECK(data.paths == std::vector<std::string>{ "/__sp", "/__sp" });

        data.values.insert_or_assign(
            "__sp:roleCount", Values(isaacsim::common::array::Array(std::vector<double>{ 4.0 })));
        CHECK_EQ(progression::readTimeMapping(data).getError().code, StatusCode::eDataLoss);
        data.values.insert_or_assign("__sp:roleCount", Values(isaacsim::common::array::Array(std::vector<int64_t>{ 0 })));
        CHECK_EQ(progression::readTimeMapping(data).getError().code, StatusCode::eDataLoss);
        data.values.erase("__sp:roleCount");
        CHECK_EQ(progression::readTimeMapping(data).getError().code, StatusCode::eOutOfRange);
    }

    TEST_CASE("Output rates reduce to lowest terms and must fit the signed progression attributes")
    {
        using isaacsim::common::interfaces::RationalRate;
        std::optional<RationalRate> none;
        auto unrestricted = progression::normalizeOutputRate(none);
        REQUIRE(unrestricted);
        CHECK_FALSE(unrestricted.getValue().has_value());

        std::optional<RationalRate> rate = RationalRate{ 60, 2 };
        auto period = progression::normalizeOutputRate(rate);
        REQUIRE(period);
        CHECK(period.getValue().has_value());
        CHECK_EQ(rate->numerator, 30);
        CHECK_EQ(rate->denominator, 1);

        std::optional<RationalRate> zero = RationalRate{ 0, 1 };
        const auto zeroRejected = progression::normalizeOutputRate(zero);
        REQUIRE_FALSE(zeroRejected);
        CHECK_EQ(zeroRejected.getError().code, StatusCode::eInvalidArgument);

        // Coprime parts with a period of about 2 ns: valid as a period, but the numerator exceeds INT64_MAX.
        const RationalRate huge{ (uint64_t{ 1 } << 63) + 1, 18'000'000'001 };
        std::optional<RationalRate> overflowing = huge;
        auto rejected = progression::normalizeOutputRate(overflowing);
        REQUIRE_FALSE(rejected);
        CHECK_EQ(rejected.getError().code, StatusCode::eInvalidArgument);
        CHECK(rejected.getError().message.find("progression range") != std::string::npos);
        CHECK_EQ(overflowing->numerator, huge.numerator);
    }
}
