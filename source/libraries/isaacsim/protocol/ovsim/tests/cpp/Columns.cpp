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
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
namespace protocol = isaacsim::protocol::ovsim;

using interfaces::StatusCode;
using interfaces::details::QueryAccess;
using interfaces::details::QueryOperation;
using interfaces::details::QueryPredicate;
std::vector<QueryPredicate> roundTrip(const interfaces::Query& query)
{
    wire::Filter filter;
    REQUIRE(protocol::encodeQuery(query, filter).hasValue());
    auto decoded = protocol::decodeFilter(filter);
    REQUIRE(decoded.hasValue());
    return QueryAccess::predicates(decoded.getValue());
}

wire::Filter singlePredicate(wire::FilterOp op, wire::ValueColumn values)
{
    wire::Filter filter;
    auto* predicate = filter.add_predicates();
    predicate->set_attribute("a");
    predicate->set_op(op);
    *predicate->mutable_values() = std::move(values);
    return filter;
}

wire::ValueColumn strings(const std::vector<std::string>& values)
{
    wire::ValueColumn column;
    REQUIRE(protocol::encodeValues(interfaces::Values(values), column).hasValue());
    return column;
}

} // namespace

TEST_SUITE("isaacsim.protocol.ovsim.Columns")
{
    TEST_CASE("Every Query predicate survives a filter round trip, in order and negated")
    {
        interfaces::Query query(std::vector<std::string>{ "/B", "/A", "/B" });
        query.has("mass").negate().contains("tags", "rigid").prefix("name", "cube").lt("x", 1.5).le("y", -2.0);
        query.gt("z", 0.25).ge("w", 3.0);
        const auto predicates = roundTrip(query);
        REQUIRE_EQ(predicates.size(), 8);
        CHECK_EQ(predicates[0].attribute, "usd-path");
        CHECK_EQ(predicates[0].operation, QueryOperation::eIn);
        CHECK_EQ(std::get<std::vector<std::string>>(predicates[0].operand), std::vector<std::string>{ "/B", "/A", "/B" });
        CHECK_EQ(predicates[1].operation, QueryOperation::eHas);
        CHECK(predicates[1].negated);
        CHECK_FALSE(predicates[2].negated);
        CHECK_EQ(std::get<std::vector<std::string>>(predicates[2].operand), std::vector<std::string>{ "rigid" });
        CHECK_EQ(predicates[3].operation, QueryOperation::ePrefix);
        CHECK_EQ(predicates[4].operation, QueryOperation::eLess);
        CHECK_EQ(std::get<double>(predicates[4].operand), 1.5);
        CHECK_EQ(std::get<double>(predicates[5].operand), -2.0);
        CHECK_EQ(predicates[6].operation, QueryOperation::eGreater);
        CHECK_EQ(predicates[7].operation, QueryOperation::eGreaterEqual);
        CHECK(roundTrip(interfaces::Query()).empty());

        // A path list stays recognizable as one after the round trip.
        wire::Filter filter;
        REQUIRE(protocol::encodeQuery(interfaces::Query(std::vector<std::string>{ "/A" }), filter).hasValue());
        const auto decoded = protocol::decodeFilter(filter);
        REQUIRE(decoded.hasValue());
        CHECK(QueryAccess::pathList(decoded.getValue()) != nullptr);
    }

    TEST_CASE("Filters a Query cannot express are rejected")
    {
        interfaces::Query invalid;
        invalid.negate();
        wire::Filter filter;
        CHECK_EQ(protocol::encodeQuery(invalid, filter).getError().code, StatusCode::eInvalidArgument);
        // A text operand that is not UTF-8 fails to encode, and no partial filter is left behind.
        interfaces::Query notUtf8;
        notUtf8.has("mass").contains("tags", "\xff");
        const auto unencodable = protocol::encodeQuery(notUtf8, filter);
        REQUIRE_FALSE(unencodable.hasValue());
        CHECK_EQ(unencodable.getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(unencodable.getError().message, "Text values must be UTF-8");
        CHECK_EQ(filter.predicates_size(), 0);

        wire::ValueColumn numbers;
        numbers.mutable_packed_int()->add_values(1);
        CHECK_EQ(
            protocol::decodeFilter(singlePredicate(wire::IN, numbers)).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::CONTAINS, strings({ "a", "b" }))).getError().code,
                 StatusCode::eNotSupported);
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::IN, strings({}))).getError().code,
                 StatusCode::eInvalidArgument);
        // An operand of the wrong type is malformed; a second CONTAINS operand is a capability this lacks.
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::LT, strings({ "a" }))).getError().code,
                 StatusCode::eInvalidArgument);
        // `*` selects every attribute only in a read's select list.
        auto star = singlePredicate(wire::IN, strings({ "a" }));
        star.mutable_predicates(0)->set_attribute("*");
        CHECK_EQ(protocol::decodeFilter(star).getError().code, StatusCode::eInvalidArgument);
        star.mutable_predicates(0)->set_attribute("prefix*");
        CHECK_EQ(protocol::decodeFilter(star).getError().code, StatusCode::eInvalidArgument);
        wire::ValueColumn two;
        two.mutable_packed_double()->add_values(1.0);
        two.mutable_packed_double()->add_values(2.0);
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::GT, two)).getError().code, StatusCode::eInvalidArgument);
        // A comparison operand that does not decode reports the decoding error.
        const auto undecodable = protocol::decodeFilter(singlePredicate(wire::LT, {}));
        REQUIRE_FALSE(undecodable.hasValue());
        CHECK_EQ(undecodable.getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(undecodable.getError().message, "The value column holds no values");
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::FILTER_OP_UNSPECIFIED, {})).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(protocol::decodeFilter(singlePredicate(wire::HAS, strings({ "a" }))).getError().code,
                 StatusCode::eInvalidArgument);

        // An integer comparison operand is accepted as a number.
        wire::ValueColumn integer;
        integer.mutable_packed_int64()->add_values(7);
        const auto compared = protocol::decodeFilter(singlePredicate(wire::GE, integer));
        REQUIRE(compared.hasValue());
        CHECK_EQ(std::get<double>(QueryAccess::predicates(compared.getValue()).front().operand), 7.0);
    }

    TEST_CASE("Rows of value columns combine only with the same encoding")
    {
        wire::ValueColumn source;
        REQUIRE(protocol::encodeValues(interfaces::Values::StringList{ "a", "b", "c" }, source).hasValue());
        wire::ValueColumn gathered;
        REQUIRE(protocol::appendRows(source, { 2, 0, 2 }, gathered).hasValue());
        CHECK_EQ(protocol::rowCount(gathered), 3);
        CHECK_EQ(gathered.packed_string().values(0), "c");
        CHECK_EQ(gathered.packed_string().values(1), "a");
        CHECK_EQ(protocol::appendRows(source, { 3 }, gathered).getError().code, StatusCode::eOutOfRange);

        wire::ValueColumn tokens;
        tokens.mutable_packed_token()->add_values("t");
        CHECK_EQ(protocol::appendRows(tokens, { 0 }, gathered).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(protocol::appendRows(wire::ValueColumn{}, {}, gathered).getError().code, StatusCode::eInvalidArgument);

        wire::ValueColumn colors;
        colors.set_type_name("color3f");
        colors.mutable_packed_float3()->add_values()->set_x(1.f);
        wire::ValueColumn plain;
        plain.mutable_packed_float3()->add_values()->set_y(2.f);
        wire::ValueColumn combined;
        REQUIRE(protocol::appendRows(colors, { 0 }, combined).hasValue());
        CHECK_EQ(combined.type_name(), "color3f");
        CHECK_EQ(protocol::appendRows(plain, { 0 }, combined).getError().code, StatusCode::eInvalidArgument);
        CHECK_EQ(protocol::rowCount(wire::ValueColumn{}), 0);
    }

    TEST_CASE("Rows of every scalar field type copy unchanged")
    {
        const std::vector<interfaces::Values> inputs{
            isaacsim::common::array::Array(std::vector<bool>{ true, false, false }),
            isaacsim::common::array::Array(std::vector<int32_t>{ -1, 2, 3 }),
            isaacsim::common::array::Array(std::vector<uint32_t>{ 4, 5, 6 }),
            isaacsim::common::array::Array(std::vector<int64_t>{ -7, 8, 9 }),
            isaacsim::common::array::Array(std::vector<uint64_t>{ 10, 11, 12 }),
            isaacsim::common::array::Array(std::vector<float>{ 1.5f, 2.5f, 3.5f }),
            isaacsim::common::array::Array(std::vector<double>{ 4.5, 5.5, 6.5 }),
        };
        for (const auto& input : inputs)
        {
            wire::ValueColumn source;
            REQUIRE(protocol::encodeValues(input, source).hasValue());
            wire::ValueColumn reversed;
            REQUIRE(protocol::appendRows(source, { 2, 1, 0 }, reversed).hasValue());
            wire::ValueColumn twice;
            REQUIRE(protocol::appendRows(reversed, { 2, 1, 0 }, twice).hasValue());
            CHECK_EQ(twice.SerializeAsString(), source.SerializeAsString());
            CHECK_NE(reversed.SerializeAsString(), source.SerializeAsString());
        }
    }
}
