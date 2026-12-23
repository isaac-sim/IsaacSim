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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/TypeNaming.hpp>

#include <cstddef>
#include <cstdint>
#include <ostream> // IWYU pragma: keep
#include <string>
#include <vector>

using namespace isaacsim::common;
using namespace isaacsim::common::interfaces;

namespace
{

Values numbers(const std::vector<int64_t>& shape, array::Dtype dtype)
{
    int64_t count = 1;
    for (const auto axis : shape)
    {
        count *= axis;
    }
    return Values(
        array::Array(std::vector<double>(static_cast<size_t>(count), 0.5)).reshape(array::Shape(shape)).toDtype(dtype));
}

} // namespace

TEST_SUITE("TypeNaming")
{
    TEST_CASE("A type is named on values of rank three or more only when it keeps their shape")
    {
        const auto f32 = array::Dtype::Float32();
        const auto f64 = array::Dtype::Float64();
        struct Case
        {
            std::vector<int64_t> shape;
            array::Dtype dtype;
            std::string type;
            bool named;
        };
        const std::vector<Case> cases{
            // Rank two or less is named as nameValuesType() names it.
            { { 1, 7 }, f32, "float_array", true },
            { { 2, 3 }, f32, "color3f", true },
            // An array per prim of values whose components are on the last axis.
            { { 1, 2, 4 }, f32, "quatf_array", true },
            { { 1, 1, 4 }, f64, "matrix2d_array", true },
            { { 2, 1, 3 }, f32, "color3f_array", true },
            { { 1, 3, 2 }, f32, "texCoord2f_array", true },
            // A one-component array with its components' axis, as host reads return it.
            { { 1, 2, 1 }, f32, "float_array", true },
            // Square matrices, one per prim or an array per prim.
            { { 2, 4, 4 }, f64, "matrix4d", true },
            { { 1, 2, 3, 3 }, f64, "matrix3d_array", true },
            // Shapes that a type named per prim would flatten.
            { { 1, 1, 1, 7 }, f32, "float_array", false },
            { { 1, 1, 1, 3 }, f32, "color3f_array", false },
            { { 1, 1, 3 }, f32, "float_array", false },
            { { 1, 2, 4 }, f32, "quatf", false },
            { { 1, 2, 3 }, f32, "quatf_array", false },
            { { 1, 1, 16 }, f64, "matrix4d", false },
            { { 1, 1, 2 }, f64, "int64_array", false },
        };
        for (const auto& [shape, dtype, type, named] : cases)
        {
            CAPTURE(type);
            CAPTURE(array::Shape(shape).toString());
            const auto typed = details::nameValuesTypeKeepingShape(numbers(shape, dtype), type);
            REQUIRE_EQ(typed.has_value(), named);
            if (named)
            {
                CHECK_EQ(typed->getTypeName(), type);
                CHECK_EQ(std::get<array::Array>(typed->getStorage()).shape(), array::Shape(shape));
            }
        }
        // Values that cannot hold the type are refused whatever their shape, as nameValuesType() refuses them.
        CHECK_FALSE(details::nameValuesTypeKeepingShape(numbers({ 1, 2, 4 }, array::Dtype::Int32()), "quatf_array"));
    }

    TEST_CASE("Naming a type converts numbers within their family only when the element represents them")
    {
        // Converted: the element holds every value.
        const auto byte = details::nameValuesType(Values(array::Array(std::vector<int32_t>{ 7 })), "uchar");
        REQUIRE(byte.has_value());
        CHECK(std::get<array::Array>(byte->getStorage()).dtype() == array::Dtype::UInt8());
        const auto wide = details::nameValuesType(Values(array::Array(std::vector<uint64_t>{ 5 })), "int64");
        REQUIRE(wide.has_value());
        CHECK(std::get<array::Array>(wide->getStorage()).dtype() == array::Dtype::Int64());
        const auto narrow = details::nameValuesType(Values(array::Array(std::vector<double>{ 0.5 })), "color3f");
        REQUIRE(narrow.has_value());
        CHECK(std::get<array::Array>(narrow->getStorage()).dtype() == array::Dtype::Float32());
        // Refused rather than wrapped, truncated or overflowed to infinity.
        for (const int32_t value : { 300, -1 })
        {
            CAPTURE(value);
            CHECK_FALSE(details::nameValuesType(Values(array::Array(std::vector<int32_t>{ value })), "uchar"));
        }
        // An unsigned value of 2^63 or more does not fit a signed element.
        CHECK_FALSE(details::nameValuesType(Values(array::Array(std::vector<uint64_t>{ uint64_t{ 1 } << 63 })), "int64"));
        CHECK_FALSE(details::nameValuesType(Values(array::Array(std::vector<double>{ 1e300 })), "float"));
    }

    TEST_CASE("A type name's base drops only an _array suffix")
    {
        CHECK(details::baseTypeName("float3_array") == "float3");
        CHECK(details::baseTypeName("color3f") == "color3f");
        CHECK(details::baseTypeName("_array") == "_array");
        CHECK(details::baseTypeName("") == "");
    }

    TEST_CASE("Naming a type keeps the element type of text, and of numbers in the type's element dtype")
    {
        struct Case
        {
            const char* type;
            array::Dtype dtype;
            bool keeps;
        };
        const std::vector<Case> cases{
            { "bool", array::Dtype::Bool(), true },
            { "bool", array::Dtype::Int64(), false },
            { "half", array::Dtype::Float16(), true },
            { "half", array::Dtype::Float32(), false },
            { "uint", array::Dtype::UInt32(), true },
            { "uint", array::Dtype::Int64(), false },
            { "uint64", array::Dtype::UInt64(), true },
            { "uint64", array::Dtype::Int64(), false },
            { "timecode", array::Dtype::Float64(), true },
            { "color3f", array::Dtype::Float32(), true },
            { "color3f", array::Dtype::Float64(), false },
            { "matrix4d", array::Dtype::Float64(), true },
            { "float3_array", array::Dtype::Float32(), true },
            { "float3_array", array::Dtype::Float64(), false },
            { "_array", array::Dtype::Float32(), false },
            { "token", array::Dtype::Float32(), false },
        };
        for (const auto& item : cases)
        {
            CAPTURE(item.type);
            CAPTURE(item.dtype.toString());
            CHECK(details::keepsElementType(numbers({ 1 }, item.dtype), item.type) == item.keeps);
        }
        // Text always keeps its type; a list of numeric arrays never does.
        CHECK(details::keepsElementType(Values(Values::StringList{ "a" }), "token"));
        CHECK(details::keepsElementType(Values(std::string("a")), "float"));
        CHECK_FALSE(details::keepsElementType(
            Values(Values::ArrayList{ array::Array(std::vector<float>{ 1.f }) }), "float_array"));
    }
}
