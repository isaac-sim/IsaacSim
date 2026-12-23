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
#include <google/protobuf/descriptor.h>
#include <google/protobuf/message.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Protocol.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <nvidia/omniverse/simulation/v1/simulation.pb.h>

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
using isaacsim::protocol::ovsim::decodeRows;
using isaacsim::protocol::ovsim::decodeValues;
using isaacsim::protocol::ovsim::decodeWrittenValues;
using isaacsim::protocol::ovsim::encodeRows;
using isaacsim::protocol::ovsim::encodeValues;
using isaacsim::protocol::ovsim::nameRowType;

interfaces::Values typed(interfaces::Values values, std::optional<std::string> name)
{
    values.setTypeName(std::move(name));
    return values;
}

/** @brief Numbers 1, 2, 3, ... of a dtype, in a shape. */
array::Array counting(const std::vector<int64_t>& shape, array::Dtype dtype)
{
    size_t count = 1;
    for (const auto size : shape)
    {
        count *= static_cast<size_t>(size);
    }
    std::vector<double> numbers(count);
    for (size_t index = 0; index < count; ++index)
    {
        // Keep booleans mixed and every number exact in half precision.
        numbers[index] = dtype == array::Dtype::Bool() ? static_cast<double>(index % 2) : static_cast<double>(index + 1);
    }
    return array::Array(numbers).reshape(array::Shape(shape)).toDtype(dtype);
}

wire::ValueColumn encoded(const interfaces::Values& values)
{
    wire::ValueColumn column;
    const auto result = encodeValues(values, column);
    REQUIRE_MESSAGE(result.hasValue(), (result.hasValue() ? std::string() : result.getError().message));
    return column;
}

interfaces::Values decoded(const wire::ValueColumn& column)
{
    auto result = decodeValues(column);
    REQUIRE_MESSAGE(result.hasValue(), (result.hasValue() ? std::string() : result.getError().message));
    return std::move(result.getValue());
}

interfaces::StatusCode encodeError(const interfaces::Values& values)
{
    wire::ValueColumn column;
    const auto result = encodeValues(values, column);
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

interfaces::StatusCode decodeError(const wire::ValueColumn& column)
{
    const auto result = decodeValues(column);
    REQUIRE_FALSE(result.hasValue());
    return result.getError().code;
}

const array::Array& numbers(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage());
}

bool sameNumbers(const array::Array& actual, const array::Array& expected)
{
    const auto left = actual.contiguous();
    const auto right = expected.contiguous();
    return left.dtype() == right.dtype() && left.shape().shape() == right.shape().shape() &&
           std::memcmp(left.data(), right.data(), left.nbytes()) == 0;
}

/** @brief A numeric structural type, its element type and its numbers per value. */
struct NumericType
{
    std::string name;
    array::Dtype dtype;
    int64_t components;
};

std::vector<NumericType> numericTypes()
{
    std::vector<NumericType> types{
        { "bool", array::Dtype::Bool(), 1 },        { "uchar", array::Dtype::UInt8(), 1 },
        { "int", array::Dtype::Int32(), 1 },        { "uint", array::Dtype::UInt32(), 1 },
        { "int64", array::Dtype::Int64(), 1 },      { "uint64", array::Dtype::UInt64(), 1 },
        { "half", array::Dtype::Float16(), 1 },     { "float", array::Dtype::Float32(), 1 },
        { "double", array::Dtype::Float64(), 1 },   { "timecode", array::Dtype::Float64(), 1 },
        { "quatf", array::Dtype::Float32(), 4 },    { "quatd", array::Dtype::Float64(), 4 },
        { "quath", array::Dtype::Float16(), 4 },    { "matrix2d", array::Dtype::Float64(), 4 },
        { "matrix3d", array::Dtype::Float64(), 9 }, { "matrix4d", array::Dtype::Float64(), 16 },
    };
    for (const int64_t components : { 2, 3, 4 })
    {
        const auto suffix = std::to_string(components);
        types.push_back({ "float" + suffix, array::Dtype::Float32(), components });
        types.push_back({ "double" + suffix, array::Dtype::Float64(), components });
        types.push_back({ "int" + suffix, array::Dtype::Int32(), components });
        types.push_back({ "half" + suffix, array::Dtype::Float16(), components });
    }
    return types;
}

std::vector<int64_t> valueShape(int64_t rows, std::optional<int64_t> length, int64_t components)
{
    std::vector<int64_t> shape{ rows };
    if (length)
    {
        shape.push_back(*length);
    }
    if (components > 1)
    {
        shape.push_back(components);
    }
    return shape;
}

/**
 * @brief Every number of a message read by reflection: fields in declaration order, repeated fields in element order.
 * @details This is the order of the protocol: rows, then the elements of an array value, then components.
 */
void collectNumbers(const google::protobuf::Message& message, std::vector<double>& numbers)
{
    using Field = google::protobuf::FieldDescriptor;
    const auto* reflection = message.GetReflection();
    const auto* descriptor = message.GetDescriptor();
    for (int index = 0; index < descriptor->field_count(); ++index)
    {
        const auto* field = descriptor->field(index);
        const bool repeated = field->is_repeated();
        const int count = repeated ? reflection->FieldSize(message, field) : 1;
        for (int element = 0; element < count; ++element)
        {
            switch (field->cpp_type())
            {
            case Field::CPPTYPE_MESSAGE:
                collectNumbers(repeated ? reflection->GetRepeatedMessage(message, field, element) :
                                          reflection->GetMessage(message, field),
                               numbers);
                break;
            case Field::CPPTYPE_BOOL:
                numbers.push_back(repeated ? reflection->GetRepeatedBool(message, field, element) :
                                             reflection->GetBool(message, field));
                break;
            case Field::CPPTYPE_INT32:
                numbers.push_back(repeated ? reflection->GetRepeatedInt32(message, field, element) :
                                             reflection->GetInt32(message, field));
                break;
            case Field::CPPTYPE_UINT32:
                numbers.push_back(repeated ? reflection->GetRepeatedUInt32(message, field, element) :
                                             reflection->GetUInt32(message, field));
                break;
            case Field::CPPTYPE_INT64:
                numbers.push_back(static_cast<double>(repeated ? reflection->GetRepeatedInt64(message, field, element) :
                                                                 reflection->GetInt64(message, field)));
                break;
            case Field::CPPTYPE_UINT64:
                numbers.push_back(static_cast<double>(repeated ? reflection->GetRepeatedUInt64(message, field, element) :
                                                                 reflection->GetUInt64(message, field)));
                break;
            case Field::CPPTYPE_FLOAT:
                numbers.push_back(repeated ? reflection->GetRepeatedFloat(message, field, element) :
                                             reflection->GetFloat(message, field));
                break;
            case Field::CPPTYPE_DOUBLE:
                numbers.push_back(repeated ? reflection->GetRepeatedDouble(message, field, element) :
                                             reflection->GetDouble(message, field));
                break;
            default:
                FAIL("Unexpected field " << field->full_name());
            }
        }
    }
}

/** @brief The numbers of an array in storage order, with half values as their bit pattern, as the protocol carries
 * them. */
std::vector<double> storedNumbers(const array::Array& values)
{
    const auto host = values.contiguous();
    const auto* data = static_cast<const std::byte*>(host.data());
    const size_t itemSize = host.dtype().size();
    std::vector<double> numbers;
    for (size_t index = 0; index < host.nbytes() / itemSize; ++index)
    {
        const std::byte* item = data + index * itemSize;
        const auto load = [item](auto value)
        {
            std::memcpy(&value, item, sizeof(value));
            return static_cast<double>(value);
        };
        switch (host.dtype().kind())
        {
        case array::Dtype::Kind::eBool:
        case array::Dtype::Kind::eUInt8:
            numbers.push_back(load(uint8_t{}));
            break;
        case array::Dtype::Kind::eFloat16:
            numbers.push_back(load(uint16_t{}));
            break;
        case array::Dtype::Kind::eInt32:
            numbers.push_back(load(int32_t{}));
            break;
        case array::Dtype::Kind::eUInt32:
            numbers.push_back(load(uint32_t{}));
            break;
        case array::Dtype::Kind::eInt64:
            numbers.push_back(load(int64_t{}));
            break;
        case array::Dtype::Kind::eUInt64:
            numbers.push_back(load(uint64_t{}));
            break;
        case array::Dtype::Kind::eFloat32:
            numbers.push_back(load(float{}));
            break;
        default:
            numbers.push_back(load(double{}));
            break;
        }
    }
    return numbers;
}
} // namespace

TEST_SUITE("isaacsim.protocol.ovsim.ValueCodec")
{
    TEST_CASE("The protocol identity names the packages of the generated services")
    {
        CHECK_EQ(wire::ValueColumn::descriptor()->file()->package(), isaacsim::protocol::ovsim::g_kWorldStatePackage);
        CHECK_EQ(nvidia::omniverse::simulation::v1::Simulation::descriptor()->file()->package(),
                 isaacsim::protocol::ovsim::g_kControlPlanePackage);
    }

    TEST_CASE("Every numeric type round-trips, one value and one array value per prim")
    {
        for (const auto& type : numericTypes())
        {
            for (const bool isArray : { false, true })
            {
                const std::string name = type.name + (isArray ? "_array" : "");
                CAPTURE(name);
                const auto shape = valueShape(3, isArray ? std::optional<int64_t>(2) : std::nullopt, type.components);
                const auto input = counting(shape, type.dtype);
                const auto column = encoded(typed(input, name));
                CHECK_EQ(
                    std::string(
                        wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()))->name()),
                    "packed_" + name);
                CHECK_FALSE(column.has_type_name());
                const auto output = decoded(column);
                CHECK_EQ(output.getTypeName(), std::optional<std::string>(name));
                CHECK(sameNumbers(numbers(output), input));
            }
        }
    }

    TEST_CASE("Long byte and half arrays, such as images, round-trip every value exactly")
    {
        // An odd length, longer than any vector a compiler copies with, holding every byte value.
        constexpr int64_t kLength = 4099;
        std::vector<double> bytes(kLength);
        std::vector<double> halves(kLength);
        for (int64_t index = 0; index < kLength; ++index)
        {
            bytes[index] = static_cast<double>((index * 37) % 256);
            // Integers up to 2048 are exact in half precision.
            halves[index] = static_cast<double>(index % 2049) * (index % 2 == 0 ? 1.0 : -1.0);
        }
        for (const auto& [values, dtype, name] : { std::tuple{ bytes, array::Dtype::UInt8(), "uchar_array" },
                                                   std::tuple{ halves, array::Dtype::Float16(), "half_array" } })
        {
            CAPTURE(name);
            const auto input = array::Array(values).reshape(array::Shape{ 1, kLength }).toDtype(dtype);
            const auto output = decoded(encoded(typed(input, name)));
            CHECK_EQ(output.getTypeName(), std::optional<std::string>(name));
            CHECK(sameNumbers(numbers(output), input));
        }
    }

    TEST_CASE("Rows of different lengths round-trip as per-prim arrays, and scalar rows as scalars")
    {
        const std::vector<array::Array> rows{ array::Array(std::vector<float>{ 1, 2, 3 }),
                                              array::Array(std::vector<float>{ 4, 5, 6, 7, 8 }),
                                              array::Array(std::vector<float>{}) };
        wire::ValueColumn column;
        REQUIRE(encodeRows(rows, std::nullopt, column));
        CHECK_EQ(column.packed_case(), wire::ValueColumn::kPackedFloatArray);
        const auto decoded = decodeRows(column);
        REQUIRE(decoded);
        REQUIRE_EQ(decoded.getValue().size(), 3);
        CHECK(decoded.getValue()[0].get<std::vector<float>>() == std::vector<float>{ 1, 2, 3 });
        CHECK(decoded.getValue()[1].get<std::vector<float>>() == std::vector<float>{ 4, 5, 6, 7, 8 });
        CHECK_EQ(decoded.getValue()[2].size(), 0);
        // The dense decoding cannot hold them.
        CHECK_FALSE(decodeValues(column));

        // A scalar type: each row is one element.
        const std::vector<array::Array> scalars{ array::Array(std::vector<double>{ 7 }),
                                                 array::Array(std::vector<double>{ 9 }) };
        REQUIRE(encodeRows(scalars, std::string("double"), column));
        CHECK_EQ(column.packed_case(), wire::ValueColumn::kPackedDouble);
        const auto values = decodeRows(column);
        REQUIRE(values);
        CHECK(values.getValue()[1].shape().shape() == std::vector<int64_t>{ 1 });
        CHECK(values.getValue()[1].get<std::vector<double>>() == std::vector<double>{ 9 });

        // Rows of different element types cannot share a column, nor can text decode to rows.
        CHECK_FALSE(encodeRows(
            { array::Array(std::vector<float>{ 1 }), array::Array(std::vector<double>{ 1 }) }, std::nullopt, column));
        REQUIRE(encodeValues(interfaces::Values(interfaces::Values::StringList{ "a" }), column));
        CHECK_EQ(decodeRows(column).getError().code, interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("Point clouds of three-component points round-trip as rows, ragged or of one size")
    {
        const auto cloud = [](int64_t points, float first)
        {
            std::vector<float> values(static_cast<size_t>(points * 3));
            for (size_t index = 0; index < values.size(); ++index)
            {
                values[index] = first + static_cast<float>(index);
            }
            return array::Array(values).reshape(array::Shape({ points, int64_t{ 3 } }));
        };
        for (const bool ragged : { true, false })
        {
            const std::vector<array::Array> rows{ cloud(2, 0), cloud(ragged ? 4 : 2, 100) };
            wire::ValueColumn column;
            REQUIRE(encodeRows(rows, std::string("float3[]"), column));
            const auto decoded = decodeRows(column);
            REQUIRE_MESSAGE(decoded.hasValue(), (decoded ? std::string() : decoded.getError().message));
            REQUIRE_EQ(decoded.getValue().size(), 2);
            for (size_t row = 0; row < rows.size(); ++row)
            {
                CHECK(decoded.getValue()[row].shape() == rows[row].shape());
                CHECK(decoded.getValue()[row].get<std::vector<std::vector<float>>>() ==
                      rows[row].get<std::vector<std::vector<float>>>());
            }
            // Rows of one size decode as one array too; rows of different sizes cannot.
            CHECK_EQ(decodeValues(column).hasValue(), !ragged);
        }
    }

    TEST_CASE("A row without a declared type is named by its shape and element type, and round-trips in that shape")
    {
        const auto shaped = [](auto values, std::vector<int64_t> shape)
        { return array::Array(std::move(values)).reshape(array::Shape(std::move(shape))); };
        const std::vector<std::pair<array::Array, std::optional<std::string>>> cases{
            // Arrays of tuples, the plain tuple before a quaternion or a matrix of as many components.
            { shaped(std::vector<float>{ 1, 2, 3, 4, 5, 6 }, { 2, 3 }), "float3[]" },
            { shaped(std::vector<double>{ 1, 2, 3 }, { 1, 3 }), "double3[]" },
            { shaped(std::vector<int32_t>{ 1, 2, 3, 4 }, { 2, 2 }), "int2[]" },
            { shaped(std::vector<float>{ 1, 2, 3, 4, 5, 6, 7, 8 }, { 2, 4 }), "float4[]" },
            { shaped(std::vector<double>{ 1, 2, 3, 4, 5, 6, 7, 8 }, { 2, 4 }), "double4[]" },
            // Matrices, as they decode: their entries in one axis.
            { shaped(std::vector<double>(32, 1.5), { 2, 16 }), "matrix4d[]" },
            { shaped(std::vector<double>(9, 2.5), { 1, 9 }), "matrix3d[]" },
            // An array of one-component values.
            { shaped(std::vector<int32_t>{ 1, 2, 3 }, { 3, 1 }), "int[]" },
            { shaped(std::vector<double>{ 1, 2 }, { 2, 1 }), "double[]" },
            // Rows of rank zero or one travel untyped; no type carries the others.
            { array::Array(std::vector<float>{ 1, 2, 3 }), std::nullopt },
            { shaped(std::vector<float>{ 1 }, {}), std::nullopt },
            { shaped(std::vector<int64_t>{ 1, 2, 3 }, { 1, 3 }), std::nullopt },
            { shaped(std::vector<float>{ 1, 2, 3, 4, 5 }, { 1, 5 }), std::nullopt },
            { shaped(std::vector<float>(16, 1.0f), { 1, 16 }), std::nullopt },
            { shaped(std::vector<double>(16, 1.0), { 1, 4, 4 }), std::nullopt },
        };
        for (const auto& [row, name] : cases)
        {
            CAPTURE(row.shape().toString());
            CAPTURE(row.dtype().toString());
            CHECK_EQ(nameRowType(row), name);
            if (!name)
            {
                continue;
            }
            wire::ValueColumn column;
            REQUIRE(encodeRows({ row }, name, column));
            CHECK_FALSE(column.has_type_name());
            const auto decoded = decodeRows(column);
            REQUIRE_MESSAGE(decoded.hasValue(), (decoded ? std::string() : decoded.getError().message));
            REQUIRE_EQ(decoded.getValue().size(), 1);
            const auto& back = decoded.getValue().front();
            CHECK(back.dtype() == row.dtype());
            // An array of one-component values decodes without its unit axis.
            auto shape = row.shape().shape();
            if (shape.back() == 1)
            {
                shape.pop_back();
            }
            CHECK(back.shape().shape() == shape);
            CHECK(back.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>() ==
                  row.toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>());
        }
    }

    TEST_CASE("A column larger than 8 MiB decodes in parts, and every row keeps its own values")
    {
        // 200 rows of 64 KiB, of one size or of two alternating sizes.
        for (const bool ragged : { false, true })
        {
            CAPTURE(ragged);
            std::vector<array::Array> rows;
            for (size_t row = 0; row < 200; ++row)
            {
                std::vector<float> values(ragged && row % 2 ? 8 * 1024 : 16 * 1024, 0.0F);
                values.front() = static_cast<float>(row);
                values.back() = static_cast<float>(row) + 0.5F;
                rows.emplace_back(values);
            }
            wire::ValueColumn column;
            REQUIRE(encodeRows(rows, std::nullopt, column));
            const auto decoded = decodeRows(column);
            REQUIRE_MESSAGE(decoded.hasValue(), (decoded ? std::string() : decoded.getError().message));
            REQUIRE_EQ(decoded.getValue().size(), rows.size());
            for (size_t row = 0; row < rows.size(); ++row)
            {
                CAPTURE(row);
                CHECK(decoded.getValue()[row].shape() == rows[row].shape());
                const auto values = decoded.getValue()[row].get<std::vector<float>>();
                CHECK(values.front() == static_cast<float>(row));
                CHECK(values.back() == static_cast<float>(row) + 0.5F);
            }
            if (!ragged)
            {
                // Rows of one part share its array; the parts are separate arrays.
                CHECK(decoded.getValue()[0].buffer() == decoded.getValue()[1].buffer());
                CHECK(decoded.getValue()[0].buffer() != decoded.getValue()[199].buffer());
            }
        }
    }

    TEST_CASE("Every numeric type travels in row, element and component order")
    {
        for (const auto& type : numericTypes())
        {
            for (const bool isArray : { false, true })
            {
                const std::string name = type.name + (isArray ? "_array" : "");
                CAPTURE(name);
                const auto input = counting(
                    valueShape(3, isArray ? std::optional<int64_t>(2) : std::nullopt, type.components), type.dtype);
                const auto column = encoded(typed(input, name));
                const auto* field =
                    wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()));
                std::vector<double> carried;
                collectNumbers(column.GetReflection()->GetMessage(column, field), carried);
                CHECK_EQ(carried, storedNumbers(input));
            }
        }
    }

    TEST_CASE("Values keep their components in protocol order")
    {
        const auto points = encoded(typed(counting({ 2, 3 }, array::Dtype::Float32()), "float3"));
        REQUIRE_EQ(points.packed_float3().values_size(), 2);
        CHECK_EQ(points.packed_float3().values(1).x(), 4.f);
        CHECK_EQ(points.packed_float3().values(1).z(), 6.f);

        // Quaternions are stored imaginary components first, as the protocol orders them.
        const auto rotation = encoded(typed(counting({ 1, 4 }, array::Dtype::Float64()), "quatd"));
        CHECK_EQ(rotation.packed_quatd().values(0).i(), 1.0);
        CHECK_EQ(rotation.packed_quatd().values(0).r(), 4.0);

        // Half values travel as their raw bit pattern.
        const auto half = encoded(typed(array::Array(std::vector<float>{ 1.f, -2.f }, array::Dtype::Float16()), "half"));
        CHECK_EQ(half.packed_half().values(0), 0x3C00u);
        CHECK_EQ(half.packed_half().values(1), 0xC000u);

        const auto lists = encoded(typed(counting({ 2, 2, 3 }, array::Dtype::Int32()), "int3_array"));
        REQUIRE_EQ(lists.packed_int3_array().values_size(), 2);
        REQUIRE_EQ(lists.packed_int3_array().values(1).values_size(), 2);
        CHECK_EQ(lists.packed_int3_array().values(1).values(0).x(), 7);
        CHECK_EQ(lists.packed_int3_array().values(1).values(1).z(), 12);
    }

    TEST_CASE("Matrices accept square rows and decode with their entries flattened, as OVStage reads them")
    {
        const auto input = counting({ 2, 4, 4 }, array::Dtype::Float64());
        const auto column = encoded(typed(input, "matrix4d"));
        REQUIRE_EQ(column.packed_matrix4d().values_size(), 2);
        CHECK_EQ(column.packed_matrix4d().values(1).values(0), 17.0);
        const auto output = decoded(column);
        CHECK(sameNumbers(numbers(output), input.reshape(array::Shape({ 2, 16 }))));
    }

    TEST_CASE("Semantic types travel as their structural type and name the semantic type")
    {
        const std::vector<std::tuple<std::string, std::string, std::vector<int64_t>, array::Dtype>> cases{
            { "color3f", "packed_float3", { 2, 3 }, array::Dtype::Float32() },
            { "color4d", "packed_double4", { 2, 4 }, array::Dtype::Float64() },
            { "point3f_array", "packed_float3_array", { 2, 2, 3 }, array::Dtype::Float32() },
            { "normal3h", "packed_half3", { 2, 3 }, array::Dtype::Float16() },
            { "vector3d", "packed_double3", { 2, 3 }, array::Dtype::Float64() },
            { "texCoord2f_array", "packed_float2_array", { 2, 1, 2 }, array::Dtype::Float32() },
            { "texCoord3h", "packed_half3", { 2, 3 }, array::Dtype::Float16() },
            { "frame4d", "packed_matrix4d", { 2, 16 }, array::Dtype::Float64() },
        };
        for (const auto& [name, field, shape, dtype] : cases)
        {
            CAPTURE(name);
            const auto input = counting(shape, dtype);
            const auto column = encoded(typed(input, name));
            CHECK_EQ(
                std::string(
                    wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()))->name()),
                field);
            CHECK_EQ(column.type_name(), name);
            const auto output = decoded(column);
            CHECK_EQ(output.getTypeName(), std::optional<std::string>(name));
            CHECK(sameNumbers(numbers(output), input));
        }
    }

    TEST_CASE("Untyped numbers follow the OVStage world-state rule: a scalar or a scalar array per prim")
    {
        const auto scalars = encoded(array::Array(std::vector<double>{ 1.0, 2.0 }));
        CHECK(scalars.has_packed_double());
        CHECK_EQ(decoded(scalars).getTypeName(), std::optional<std::string>("double"));

        const auto rows = encoded(counting({ 2, 3 }, array::Dtype::Float32()));
        REQUIRE(rows.has_packed_float_array());
        CHECK_EQ(rows.packed_float_array().values(1).values_size(), 3);
        CHECK_EQ(decoded(rows).getTypeName(), std::optional<std::string>("float_array"));

        // A zero-dimensional array is one value.
        const auto single =
            encoded(array::Array(std::vector<int64_t>{ 5 }).reshape(array::Shape(std::vector<int64_t>{})));
        REQUIRE_EQ(single.packed_int64().values_size(), 1);
        CHECK_EQ(single.packed_int64().values(0), 5);

        CHECK_EQ(encodeError(counting({ 2, 2, 3 }, array::Dtype::Float32())), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(array::Array(std::vector<int16_t>{ 1, 2 })), interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("Text values round-trip as strings, tokens and assets")
    {
        const auto strings = encoded(interfaces::Values::StringList{ "a", "b" });
        REQUIRE(strings.has_packed_string());
        CHECK_EQ(strings.packed_string().values(1), "b");
        const auto plain = decoded(strings);
        CHECK_EQ(plain.getTypeName(), std::optional<std::string>("string"));
        CHECK_EQ(
            std::get<interfaces::Values::StringList>(plain.getStorage()), interfaces::Values::StringList{ "a", "b" });

        const auto single = encoded(interfaces::Values(std::string("only")));
        REQUIRE_EQ(single.packed_string().values_size(), 1);

        const auto tokens = encoded(typed(interfaces::Values::StringList{ "x" }, "token"));
        CHECK(tokens.has_packed_token());
        CHECK_EQ(decoded(tokens).getTypeName(), std::optional<std::string>("token"));

        const interfaces::Values::NestedStringList lists{ { "/a.usd", "/b.usd" }, {}, { "/c.usd" } };
        const auto assets = encoded(typed(lists, "asset_array"));
        REQUIRE(assets.has_packed_asset_array());
        const auto output = decoded(assets);
        CHECK_EQ(output.getTypeName(), std::optional<std::string>("asset_array"));
        CHECK_EQ(std::get<interfaces::Values::NestedStringList>(output.getStorage()), lists);

        const auto untypedLists = encoded(interfaces::Values::NestedStringList{ { "p" } });
        CHECK(untypedLists.has_packed_string_array());
    }

    TEST_CASE("Encoding rejects values its type cannot describe, and leaves the column cleared")
    {
        wire::ValueColumn column;
        column.mutable_packed_bool()->add_values(true);
        column.set_type_name("stale");
        const auto rejected = encodeValues(typed(counting({ 2, 2 }, array::Dtype::Float32()), "float3"), column);
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(column.packed_case(), wire::ValueColumn::PACKED_NOT_SET);
        CHECK_FALSE(column.has_type_name());

        const auto floats = counting({ 2, 3 }, array::Dtype::Float32());
        CHECK_EQ(encodeError(typed(floats, "double3")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(counting({ 2, 2 }, array::Dtype::Float32()), "float3_array")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(floats, "token")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(floats, "colour3f")), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(interfaces::Values::StringList{ "a" }, "float")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(interfaces::Values::StringList{ "a" }, "token_array")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(interfaces::Values::NestedStringList{ { "a" } }, "token")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(
            encodeError(typed(interfaces::Values::StringList{ "a" }, "opaque")), interfaces::StatusCode::eNotSupported);
        CHECK_EQ(encodeError(interfaces::Values::ArrayList{ floats }), interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("Encoding accepts the type spellings and row layouts an OVStage world-state write accepts")
    {
        // The USD array suffix and path expressions, which OVStage reads back as strings.
        const auto usdArray = encoded(typed(counting({ 2, 1, 3 }, array::Dtype::Float32()), "float3[]"));
        REQUIRE(usdArray.has_packed_float3_array());
        CHECK_FALSE(usdArray.has_type_name());
        CHECK(encoded(typed(interfaces::Values::NestedStringList{ { "a" } }, "token[]")).has_packed_token_array());
        CHECK(encoded(typed(interfaces::Values::StringList{ "/World/*" }, "pathExpression")).has_packed_string());
        CHECK(encoded(typed(interfaces::Values::NestedStringList{ { "/A" } }, "pathExpression_array"))
                  .has_packed_string_array());

        // Array elements flattened into one axis encode as the same column as their unflattened rows.
        const auto rows = counting({ 2, 2, 3 }, array::Dtype::Float32());
        const auto flattened = encoded(typed(rows.reshape(array::Shape({ 2, 6 })), "point3f_array"));
        CHECK_EQ(flattened.SerializeAsString(), encoded(typed(rows, "point3f_array")).SerializeAsString());
        CHECK_EQ(encodeError(typed(counting({ 2, 5 }, array::Dtype::Float32()), "float3_array")),
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Encoding accepts the numeric layouts an OVStage write to a new attribute accepts")
    {
        struct Case
        {
            std::optional<std::string> name; ///< Declared type, or no value for an untyped write.
            std::vector<int64_t> shape; ///< Input shape, with the prim axis first.
            std::string field; ///< Expected packed field, or empty when the input is rejected.
            int elements; ///< Expected values in the first row of an array column.
        };
        const std::vector<Case> cases{
            { "float3", { 2, 3 }, "packed_float3", 0 },
            { "float3", { 2, 3, 1 }, "packed_float3", 0 },
            { "float3", { 2, 2 }, "", 0 },
            { "float3", { 2 }, "", 0 },
            { "matrix3d", { 2, 3, 3 }, "packed_matrix3d", 0 },
            { "matrix3d", { 2, 9 }, "packed_matrix3d", 0 },
            { "float3_array", { 2, 4, 3 }, "packed_float3_array", 4 },
            { "float3_array", { 2, 12 }, "packed_float3_array", 4 },
            { "float3_array", { 2, 3 }, "packed_float3_array", 1 },
            { "float3_array", { 2, 0 }, "packed_float3_array", 0 },
            { "float3_array", { 2, 4 }, "", 0 },
            { "float3_array", { 2 }, "", 0 },
            { "float_array", { 2, 5 }, "packed_float_array", 5 },
            { "float3[]", { 2, 6 }, "packed_float3_array", 2 },
            { std::nullopt, { 2 }, "packed_float", 0 },
            { std::nullopt, { 2, 3 }, "packed_float_array", 3 },
            { std::nullopt, { 2, 2, 3 }, "", 0 },
        };
        for (const auto& [name, shape, field, elements] : cases)
        {
            CAPTURE(name.value_or("untyped"));
            CAPTURE(array::Shape(shape).toString());
            const auto dtype = name && name->rfind("matrix", 0) == 0 ? array::Dtype::Float64() : array::Dtype::Float32();
            const auto values = typed(counting(shape, dtype), name);
            if (field.empty())
            {
                CHECK_EQ(encodeError(values), interfaces::StatusCode::eInvalidArgument);
                continue;
            }
            const auto column = encoded(values);
            const auto* packed =
                wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()));
            CHECK_EQ(std::string(packed->name()), field);
            const bool isArray = field.size() > 6 && field.substr(field.size() - 6) == "_array";
            if (isArray)
            {
                const auto& message = column.GetReflection()->GetMessage(column, packed);
                const auto* rows = message.GetDescriptor()->FindFieldByNumber(1);
                REQUIRE_EQ(message.GetReflection()->FieldSize(message, rows), 2);
                const auto& first = message.GetReflection()->GetRepeatedMessage(message, rows, 0);
                CHECK_EQ(first.GetReflection()->FieldSize(first, first.GetDescriptor()->FindFieldByNumber(1)), elements);
            }
        }
        CHECK(
            encoded(typed(interfaces::Values::NestedStringList{ { "/A" } }, "pathExpression[]")).has_packed_string_array());

        // A one-component array type without an element axis holds one element per prim, in prim order.
        const auto rankOne = encoded(typed(counting({ 2 }, array::Dtype::Float32()), "float_array"));
        REQUIRE_EQ(rankOne.packed_float_array().values_size(), 2);
        CHECK_EQ(rankOne.packed_float_array().values(0).values_size(), 1);
        CHECK_EQ(rankOne.packed_float_array().values(0).values(0), 1.f);
        CHECK_EQ(rankOne.packed_float_array().values(1).values_size(), 1);
        CHECK_EQ(rankOne.packed_float_array().values(1).values(0), 2.f);
        const auto scalar = array::Array(std::vector<float>{ 7.f }).reshape(array::Shape(std::vector<int64_t>{}));
        const auto single = encoded(typed(scalar, "float_array"));
        REQUIRE_EQ(single.packed_float_array().values_size(), 1);
        CHECK_EQ(single.packed_float_array().values(0).values(0), 7.f);
        CHECK_EQ(numbers(decoded(single)).shape().shape(), std::vector<int64_t>{ 1, 1 });
        CHECK_EQ(encodeError(typed(scalar, "float3_array")), interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("Encoding copies device, broadcast and strided values to host rows")
    {
        const auto row = counting({ 1, 3 }, array::Dtype::Float32());
        const auto broadcast = row.broadcastTo(array::Shape({ 2, 3 }));
        const auto column = encoded(typed(broadcast, "float3"));
        REQUIRE_EQ(column.packed_float3().values_size(), 2);
        CHECK_EQ(column.packed_float3().values(1).x(), 1.f);
        CHECK_EQ(column.packed_float3().values(1).z(), 3.f);

        // A transposed view walks its buffer with strides, so its rows are not contiguous.
        const auto transposed = array::transpose(counting({ 3, 2 }, array::Dtype::Float64()));
        REQUIRE_FALSE(transposed.isContiguous());
        const auto strided = encoded(typed(transposed, "double3"));
        REQUIRE_EQ(strided.packed_double3().values_size(), 2);
        CHECK_EQ(strided.packed_double3().values(0).y(), 3.0);
        CHECK_EQ(strided.packed_double3().values(1).z(), 6.0);

        const auto cuda = array::Device::Cuda();
        if (!cuda.isAvailable())
        {
            MESSAGE("Skipping CUDA input: no CUDA device available");
            return;
        }
        const auto onDevice = counting({ 2, 3 }, array::Dtype::Float32()).toDevice(cuda);
        const auto fromDevice = decoded(encoded(typed(onDevice, "float3")));
        CHECK(sameNumbers(numbers(fromDevice), counting({ 2, 3 }, array::Dtype::Float32())));
    }

    TEST_CASE("Text must be UTF-8, as protocol strings are")
    {
        wire::ValueColumn column;
        const auto rejected = encodeValues(interfaces::Values::StringList{ "ok", "\xff\xfe" }, column);
        REQUIRE_FALSE(rejected.hasValue());
        CHECK_EQ(rejected.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(column.packed_case(), wire::ValueColumn::PACKED_NOT_SET);
        CHECK_EQ(encodeError(interfaces::Values(std::string("\xc3"))), interfaces::StatusCode::eInvalidArgument);
        CHECK_EQ(encodeError(typed(interfaces::Values::NestedStringList{ { "a" }, { "\x80" } }, "token_array")),
                 interfaces::StatusCode::eInvalidArgument);
        CHECK(encoded(interfaces::Values::StringList{ "caf\xc3\xa9" }).has_packed_string());
    }

    TEST_CASE("Empty columns keep their element shape")
    {
        const auto none = decoded(encoded(typed(counting({ 0, 3 }, array::Dtype::Float32()), "float3")));
        CHECK_EQ(numbers(none).shape().shape(), std::vector<int64_t>{ 0, 3 });

        wire::ValueColumn emptyRows;
        emptyRows.mutable_packed_double3_array()->add_values();
        emptyRows.mutable_packed_double3_array()->add_values();
        const auto rows = decoded(emptyRows);
        CHECK_EQ(numbers(rows).shape().shape(), std::vector<int64_t>{ 2, 0, 3 });
        CHECK_EQ(rows.getBatchSize(), 2);
    }

    TEST_CASE("Decoding rejects columns attribute values cannot hold")
    {
        CHECK_EQ(decodeError(wire::ValueColumn{}), interfaces::StatusCode::eInvalidArgument);

        // Field 200 stands for an encoding a later protocol revision adds.
        wire::ValueColumn future;
        REQUIRE(future.ParseFromString(std::string("\xC0\x0C\x01", 3)));
        CHECK_EQ(decodeError(future), interfaces::StatusCode::eNotSupported);

        wire::ValueColumn ragged;
        ragged.mutable_packed_float_array()->add_values()->add_values(1.f);
        auto* longer = ragged.mutable_packed_float_array()->add_values();
        longer->add_values(2.f);
        longer->add_values(3.f);
        CHECK_EQ(decodeError(ragged), interfaces::StatusCode::eNotSupported);

        wire::ValueColumn shortMatrix;
        shortMatrix.mutable_packed_matrix3d()->add_values()->add_values(1.0);
        CHECK_EQ(decodeError(shortMatrix), interfaces::StatusCode::eInvalidArgument);
        wire::ValueColumn shortMatrixInArray;
        shortMatrixInArray.mutable_packed_matrix2d_array()->add_values()->add_values()->add_values(1.0);
        CHECK_EQ(decodeError(shortMatrixInArray), interfaces::StatusCode::eInvalidArgument);

        wire::ValueColumn opaque;
        opaque.mutable_packed_opaque()->add_values("bytes");
        CHECK_EQ(decodeError(opaque), interfaces::StatusCode::eNotSupported);

        // uchar and half travel in 32-bit fields but hold 8 and 16 bits.
        wire::ValueColumn wideUchar;
        wideUchar.mutable_packed_uchar()->add_values(300);
        CHECK_EQ(decodeError(wideUchar), interfaces::StatusCode::eInvalidArgument);
        wire::ValueColumn wideHalf;
        wideHalf.mutable_packed_half_array()->add_values()->add_values(0x13C00);
        CHECK_EQ(decodeError(wideHalf), interfaces::StatusCode::eInvalidArgument);
        wire::ValueColumn wideComponent;
        wideComponent.mutable_packed_quath()->add_values()->set_r(0x10000);
        CHECK_EQ(decodeError(wideComponent), interfaces::StatusCode::eInvalidArgument);
        // A long array is refused for any value out of range, and the error names the first one.
        wire::ValueColumn wideAfterMany;
        auto* row = wideAfterMany.mutable_packed_uchar_array()->add_values();
        for (uint32_t index = 0; index < 4099; ++index)
        {
            row->add_values(index % 256);
        }
        row->add_values(256);
        row->add_values(1000);
        const auto refused = decodeValues(wideAfterMany);
        REQUIRE_FALSE(refused.hasValue());
        CHECK_EQ(refused.getError().code, interfaces::StatusCode::eInvalidArgument);
        CHECK_NE(refused.getError().message.find("value 256 is out of range"), std::string::npos);

        wire::ValueColumn mismatched;
        mismatched.mutable_packed_float4()->add_values();
        mismatched.set_type_name("color3f");
        CHECK_EQ(decodeError(mismatched), interfaces::StatusCode::eInvalidArgument);
        mismatched.set_type_name("color4f_array");
        CHECK_EQ(decodeError(mismatched), interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("A semantic type this library does not know decodes as the structural type")
    {
        wire::ValueColumn column;
        column.mutable_packed_float3()->add_values()->set_y(2.f);
        column.set_type_name("velocity3f");
        const auto values = decoded(column);
        CHECK_EQ(values.getTypeName(), std::optional<std::string>("float3"));
        CHECK_EQ(numbers(values).reshape(array::Shape({ 3 })).get<std::vector<float>>(),
                 std::vector<float>{ 0.f, 2.f, 0.f });
    }

    TEST_CASE("A written column declares only a type its writer named or that its values cannot show")
    {
        // Untyped values travel in the arm their element type and rank give, and decode written untyped, as host code
        // writes them; decodeValues() names that arm's structural type.
        const std::vector<interfaces::Values> untyped{
            interfaces::Values(array::Array(std::vector<double>{ 1.0, 2.0 })),
            interfaces::Values(counting({ 2, 16 }, array::Dtype::Float64())),
            interfaces::Values(counting({ 1, 3 }, array::Dtype::Float32())),
            interfaces::Values(counting({ 2, 1 }, array::Dtype::Float64())),
            interfaces::Values(counting({ 2 }, array::Dtype::UInt64())),
            interfaces::Values(counting({ 1, 1 }, array::Dtype::UInt64())),
            interfaces::Values(counting({ 2 }, array::Dtype::Int32())),
            interfaces::Values(counting({ 2, 2 }, array::Dtype::Bool())),
            interfaces::Values(interfaces::Values::StringList{ "a", "b" }),
            interfaces::Values(interfaces::Values::NestedStringList{ { "a" }, {} }),
        };
        for (const auto& input : untyped)
        {
            const auto column = encoded(input);
            CAPTURE(column.ShortDebugString());
            REQUIRE(decoded(column).getTypeName());
            auto written = decodeWrittenValues(column);
            REQUIRE(written.hasValue());
            CHECK_FALSE(written.getValue().getTypeName());
            CHECK_EQ(written.getValue().getStorage().index(), input.getStorage().index());
            if (const auto* expected = std::get_if<array::Array>(&input.getStorage()))
            {
                CHECK(sameNumbers(numbers(written.getValue()), *expected));
            }
        }

        // An arm that says more than the values' layout keeps its name: a tuple, a tuple array, a matrix, a time
        // code, token or asset, and so does any type a column names, even a structural one.
        const std::vector<std::pair<interfaces::Values, std::string>> named{
            { typed(counting({ 2, 3 }, array::Dtype::Float32()), "float3"), "float3" },
            { typed(counting({ 2, 2, 3 }, array::Dtype::Float64()), "double3[]"), "double3_array" },
            { typed(counting({ 1, 2, 4 }, array::Dtype::Float32()), "quatf[]"), "quatf_array" },
            { typed(counting({ 1, 2, 4 }, array::Dtype::Float64()), "matrix2d[]"), "matrix2d_array" },
            { typed(counting({ 1, 2, 3 }, array::Dtype::Float32()), "point3f[]"), "point3f_array" },
            { typed(counting({ 1, 16 }, array::Dtype::Float64()), "matrix4d"), "matrix4d" },
            { typed(counting({ 2, 4 }, array::Dtype::Float32()), "quatf"), "quatf" },
            { typed(counting({ 2 }, array::Dtype::Float64()), "timecode"), "timecode" },
            { typed(interfaces::Values::StringList{ "x" }, "token"), "token" },
            { typed(interfaces::Values::NestedStringList{ { "/a.usd" } }, "asset_array"), "asset_array" },
            { typed(counting({ 2, 3 }, array::Dtype::Float32()), "color3f"), "color3f" },
        };
        for (const auto& [input, name] : named)
        {
            CAPTURE(name);
            auto written = decodeWrittenValues(encoded(input));
            REQUIRE(written.hasValue());
            CHECK_EQ(written.getValue().getTypeName(), std::optional<std::string>(name));
        }
        wire::ValueColumn declared = encoded(array::Array(std::vector<double>{ 1.0, 2.0 }));
        declared.set_type_name("double");
        CHECK_EQ(decodeWrittenValues(declared).getValue().getTypeName(), std::optional<std::string>("double"));

        // A column it cannot decode fails as decodeValues() fails.
        wire::ValueColumn empty;
        const auto refused = decodeWrittenValues(empty);
        REQUIRE_FALSE(refused.hasValue());
        CHECK_EQ(refused.getError().code, interfaces::StatusCode::eInvalidArgument);
    }
}
