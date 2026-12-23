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

#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

namespace
{

namespace array = common::array;
namespace interfaces = common::interfaces;
namespace protobuf = google::protobuf;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using Operation = interfaces::details::QueryOperation;

interfaces::Status invalid(std::string message)
{
    return interfaces::Status{ interfaces::StatusCode::eInvalidArgument, std::move(message), {} };
}

interfaces::Status unsupported(std::string message)
{
    return interfaces::Status{ interfaces::StatusCode::eNotSupported, std::move(message), {} };
}

constexpr std::pair<Operation, wire::FilterOp> g_kOperations[] = {
    { Operation::eHas, wire::HAS },           { Operation::eIn, wire::IN },
    { Operation::eContains, wire::CONTAINS }, { Operation::ePrefix, wire::PREFIX },
    { Operation::eLess, wire::LT },           { Operation::eLessEqual, wire::LE },
    { Operation::eGreater, wire::GT },        { Operation::eGreaterEqual, wire::GE },
};

/** @brief The packed message of a column, or null when the column holds no values. */
const protobuf::Message* packedMessage(const wire::ValueColumn& column)
{
    if (column.packed_case() == wire::ValueColumn::PACKED_NOT_SET)
    {
        return nullptr;
    }
    const auto* field = wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()));
    return &column.GetReflection()->GetMessage(column, field);
}

/** @brief Text operands of a predicate. */
std::vector<std::string> textOperands(const wire::FilterPredicate& predicate)
{
    auto values = decodeValues(predicate.values());
    if (!values)
    {
        throw std::move(values.getError());
    }
    const auto* strings = std::get_if<interfaces::Values::StringList>(&values.getValue().getStorage());
    if (!strings)
    {
        // An operand of the wrong type is a malformed request, not a missing capability.
        throw invalid("A '" + predicate.attribute() + "' predicate of this operator needs text operands");
    }
    return *strings;
}

/** @brief The one numeric scalar operand of a comparison. */
double numericOperand(const wire::FilterPredicate& predicate)
{
    auto values = decodeValues(predicate.values());
    if (!values)
    {
        throw std::move(values.getError());
    }
    const auto* numbers = std::get_if<array::Array>(&values.getValue().getStorage());
    if (!numbers)
    {
        throw invalid("A comparison of '" + predicate.attribute() + "' needs a numeric operand");
    }
    if (numbers->size() != 1)
    {
        throw invalid("A comparison of '" + predicate.attribute() + "' takes exactly one scalar value");
    }
    return numbers->item<double>();
}

} // namespace

interfaces::Result<void> encodeQuery(const interfaces::Query& query, wire::Filter& filter)
{
    filter.Clear();
    auto valid = interfaces::details::QueryAccess::validateStructure(query);
    if (!valid)
    {
        return valid;
    }
    for (const auto& predicate : interfaces::details::QueryAccess::predicates(query))
    {
        auto* encoded = filter.add_predicates();
        encoded->set_attribute(predicate.attribute);
        encoded->set_negate(predicate.negated);
        for (const auto& [operation, op] : g_kOperations)
        {
            if (operation == predicate.operation)
            {
                encoded->set_op(op);
            }
        }
        if (const auto* strings = std::get_if<std::vector<std::string>>(&predicate.operand))
        {
            auto encodedValues = encodeValues(interfaces::Values(*strings), *encoded->mutable_values());
            if (!encodedValues)
            {
                filter.Clear();
                return encodedValues;
            }
        }
        else if (const auto* number = std::get_if<double>(&predicate.operand))
        {
            encoded->mutable_values()->mutable_packed_double()->add_values(*number);
        }
    }
    return {};
}

interfaces::Result<interfaces::Query> decodeFilter(const wire::Filter& filter)
{
    try
    {
        interfaces::Query query;
        for (const auto& predicate : filter.predicates())
        {
            const auto& attribute = predicate.attribute();
            // `*` selects every attribute only in a read's select list.
            if (attribute.empty() || attribute.find('*') != std::string::npos)
            {
                throw invalid("A filter predicate must name one attribute");
            }
            switch (predicate.op())
            {
            case wire::HAS:
                if (predicate.has_values() && predicate.values().packed_case() != wire::ValueColumn::PACKED_NOT_SET)
                {
                    throw invalid("A HAS predicate of '" + attribute + "' takes no values");
                }
                query.has(attribute);
                break;
            case wire::IN:
            {
                auto operands = textOperands(predicate);
                if (operands.empty())
                {
                    throw invalid("An IN predicate of '" + attribute + "' needs at least one value");
                }
                query.in(attribute, std::move(operands));
                break;
            }
            case wire::CONTAINS:
            case wire::PREFIX:
            {
                const auto operands = textOperands(predicate);
                if (operands.size() != 1)
                {
                    throw unsupported("A CONTAINS or PREFIX predicate of '" + attribute + "' supports one value");
                }
                predicate.op() == wire::CONTAINS ? query.contains(attribute, operands.front()) :
                                                   query.prefix(attribute, operands.front());
                break;
            }
            case wire::LT:
                query.lt(attribute, numericOperand(predicate));
                break;
            case wire::LE:
                query.le(attribute, numericOperand(predicate));
                break;
            case wire::GT:
                query.gt(attribute, numericOperand(predicate));
                break;
            case wire::GE:
                query.ge(attribute, numericOperand(predicate));
                break;
            default:
                throw invalid("A filter predicate of '" + attribute + "' has no operator");
            }
            if (predicate.negate())
            {
                query.negate();
            }
        }
        return query;
    }
    catch (interfaces::Status& status)
    {
        return interfaces::Unexpected(std::move(status));
    }
}

int rowCount(const wire::ValueColumn& column)
{
    const auto* packed = packedMessage(column);
    return packed ? packed->GetReflection()->FieldSize(*packed, packed->GetDescriptor()->FindFieldByNumber(1)) : 0;
}

bool sameEncoding(const wire::ValueColumn& first, const wire::ValueColumn& second)
{
    return first.packed_case() == second.packed_case() && first.has_type_name() == second.has_type_name() &&
           first.type_name() == second.type_name();
}

interfaces::Result<void> appendRows(const wire::ValueColumn& source,
                                    const std::vector<int>& rows,
                                    wire::ValueColumn& destination)
{
    const auto* from = packedMessage(source);
    if (!from)
    {
        return interfaces::Unexpected(invalid("The value column holds no values"));
    }
    const auto* field = wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(source.packed_case()));
    if (destination.packed_case() == wire::ValueColumn::PACKED_NOT_SET)
    {
        destination.GetReflection()->MutableMessage(&destination, field);
        if (source.has_type_name())
        {
            destination.set_type_name(source.type_name());
        }
    }
    else if (!sameEncoding(destination, source))
    {
        return interfaces::Unexpected(invalid("Value columns of different types cannot be combined"));
    }
    const int count = rowCount(source);
    for (const int row : rows)
    {
        if (row < 0 || row >= count)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eOutOfRange, "Row " + std::to_string(row) + " is outside the value column", {} });
        }
    }

    auto* to = destination.GetReflection()->MutableMessage(&destination, field);
    const auto* values = from->GetDescriptor()->FindFieldByNumber(1);
    const auto* in = from->GetReflection();
    const auto* out = to->GetReflection();
    for (const int row : rows)
    {
        switch (values->cpp_type())
        {
        case protobuf::FieldDescriptor::CPPTYPE_MESSAGE:
            out->AddMessage(to, values)->CopyFrom(in->GetRepeatedMessage(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_BOOL:
            out->AddBool(to, values, in->GetRepeatedBool(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_INT32:
            out->AddInt32(to, values, in->GetRepeatedInt32(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_UINT32:
            out->AddUInt32(to, values, in->GetRepeatedUInt32(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_INT64:
            out->AddInt64(to, values, in->GetRepeatedInt64(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_UINT64:
            out->AddUInt64(to, values, in->GetRepeatedUInt64(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_FLOAT:
            out->AddFloat(to, values, in->GetRepeatedFloat(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_DOUBLE:
            out->AddDouble(to, values, in->GetRepeatedDouble(*from, values, row));
            break;
        case protobuf::FieldDescriptor::CPPTYPE_STRING:
            out->AddString(to, values, in->GetRepeatedString(*from, values, row));
            break;
        default:
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::eInternalError, "Unexpected World State value field", {} });
        }
    }
    return {};
}

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
