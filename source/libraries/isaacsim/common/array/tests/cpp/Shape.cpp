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
#include <isaacsim/common/array/Shape.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <type_traits>
#include <vector>

using namespace isaacsim::common::array;

template <typename T>
void scalarConstructorTest(int64_t dimension)
{
    Shape shape;
    shape = Shape(static_cast<T>(dimension));
    CHECK_EQ(shape.ndim(), 1);
    CHECK_EQ(shape.size(), dimension);
    CHECK_EQ(shape[0], dimension);
    CHECK_EQ(shape.shape(), std::vector<int64_t>{ dimension });
}

template <typename T>
void vectorConstructorTest(std::vector<T> dimensions)
{
    Shape shape;
    shape = Shape(dimensions);
    CHECK_EQ(shape.ndim(), dimensions.size());
    CHECK_EQ(shape.size(), std::accumulate(dimensions.begin(), dimensions.end(), size_t{ 1 }, std::multiplies<size_t>()));
    CHECK_EQ(shape.shape(), std::vector<int64_t>(dimensions.begin(), dimensions.end()));
}

TEST_SUITE("Shape")
{

    TEST_CASE("Shape::Shape()")
    {
        Shape shape;

        SUBCASE("Default constructor yields 0-dim shape")
        {
            shape = Shape();
            CHECK_EQ(shape.ndim(), 0);
            CHECK_EQ(shape.size(), 1);
            CHECK_EQ(shape.shape(), std::vector<int64_t>{});
        }

        SUBCASE("Scalar constructor")
        {
            scalarConstructorTest<int8_t>(1);
            scalarConstructorTest<int16_t>(2);
            scalarConstructorTest<int32_t>(3);
            scalarConstructorTest<int64_t>(4);
            scalarConstructorTest<uint8_t>(5);
            scalarConstructorTest<uint16_t>(6);
            scalarConstructorTest<uint32_t>(7);
            scalarConstructorTest<uint64_t>(8);
        }

        SUBCASE("Vector constructor")
        {
            vectorConstructorTest<int8_t>(std::vector<int8_t>{ 1 });
            vectorConstructorTest<int16_t>(std::vector<int16_t>{ 1, 2 });
            vectorConstructorTest<int32_t>(std::vector<int32_t>{ 1, 2, 3 });
            vectorConstructorTest<int64_t>(std::vector<int64_t>{ 1, 2, 3, 4 });
            vectorConstructorTest<uint8_t>(std::vector<uint8_t>{ 1, 2, 3, 4, 5 });
            vectorConstructorTest<uint16_t>(std::vector<uint16_t>{ 1, 2, 3, 4, 5, 6 });
            vectorConstructorTest<uint32_t>(std::vector<uint32_t>{ 1, 2, 3, 4, 5, 6, 7 });
            vectorConstructorTest<uint64_t>(std::vector<uint64_t>{ 1, 2, 3, 4, 5, 6, 7, 8 });
        }

        SUBCASE("List initializer constructor")
        {
            CHECK_EQ(Shape({ int8_t{ 1 } }).shape(), std::vector<int64_t>{ 1 });
            CHECK_EQ(Shape({ int16_t{ 1 }, int16_t{ 2 } }).shape(), std::vector<int64_t>{ 1, 2 });
            CHECK_EQ(Shape({ 1, 2, 3 }).shape(), std::vector<int64_t>{ 1, 2, 3 });
            CHECK_EQ(Shape({ int64_t{ 1 }, int64_t{ 2 } }).shape(), std::vector<int64_t>{ 1, 2 });
            CHECK_EQ(Shape({ uint8_t{ 1 }, uint8_t{ 5 } }).shape(), std::vector<int64_t>{ 1, 5 });
            CHECK_EQ(Shape({ uint16_t{ 6 } }).shape(), std::vector<int64_t>{ 6 });
            CHECK_EQ(Shape({ 1u, 7u }).shape(), std::vector<int64_t>{ 1, 7 });
            CHECK_EQ(Shape({ uint64_t{ 8 }, uint64_t{ 2 } }).shape(), std::vector<int64_t>{ 8, 2 });
            CHECK_EQ(Shape({ -1, 3 }).shape(), std::vector<int64_t>{ -1, 3 });
        }

        SUBCASE("List initializer constructor accepts mixed integral types")
        {
            const int64_t count = 4;
            const size_t size = 6;
            const uint32_t width = 2;
            CHECK_EQ(Shape({ count, 3 }).shape(), std::vector<int64_t>{ 4, 3 });
            CHECK_EQ(Shape({ size, 1 }).shape(), std::vector<int64_t>{ 6, 1 });
            CHECK_EQ(Shape({ -1, width, size }).shape(), std::vector<int64_t>{ -1, 2, 6 });
        }

        SUBCASE("List initializer constructor rejects unsigned dimensions beyond int64")
        {
            const auto largest = static_cast<uint64_t>(std::numeric_limits<int64_t>::max());
            CHECK_EQ(Shape({ largest }).shape(), std::vector<int64_t>{ std::numeric_limits<int64_t>::max() });
            CHECK_THROWS_AS(Shape({ largest + 1, uint64_t{ 1 } }), std::overflow_error);
        }

        SUBCASE("List initializer constructor accepts only integral dimensions")
        {
            static_assert(std::is_constructible_v<Shape, std::initializer_list<details::ShapeDimension>>);
            static_assert(!std::is_convertible_v<bool, details::ShapeDimension>);
            static_assert(!std::is_convertible_v<double, details::ShapeDimension>);
            static_assert(!std::is_constructible_v<Shape, std::initializer_list<bool>>);
            static_assert(!std::is_constructible_v<Shape, std::initializer_list<double>>);
        }
    }

    TEST_CASE("Shape braced lists convert implicitly")
    {
        const auto toShape = [](const Shape& shape) { return shape; };
        const size_t rows = 3;
        CHECK_EQ(toShape({ rows, 1 }), Shape({ 3, 1 }));
        CHECK_EQ(toShape({}), Shape());
    }

    TEST_CASE("Shape::size()")
    {
        SUBCASE("Dimensions multiply to the element count")
        {
            CHECK_EQ(Shape({ 2, 3, 4 }).size(), 24);
        }

        SUBCASE("A zero dimension yields an empty shape")
        {
            CHECK_EQ(Shape({ 8, 0, 4 }).size(), 0);
        }

        SUBCASE("A negative dimension is rejected")
        {
            CHECK_THROWS_AS(Shape({ 2, -1, 4 }).size(), std::invalid_argument);
        }

        SUBCASE("A product that exceeds size_t is rejected")
        {
            CHECK_THROWS_AS(Shape({ std::numeric_limits<int64_t>::max(), int64_t{ 3 } }).size(), std::overflow_error);
        }

        SUBCASE("A product that exactly fits size_t is accepted")
        {
            const int64_t half = static_cast<int64_t>(std::numeric_limits<size_t>::max() / 2);
            CHECK_EQ(Shape({ half, int64_t{ 2 } }).size(), static_cast<size_t>(half) * 2);
        }
    }

    TEST_CASE("Shape::operator[]")
    {
        Shape shape({ 2, 3, 4 });
        // Positive index
        CHECK_EQ(shape[0], 2);
        CHECK_EQ(shape[1], 3);
        CHECK_EQ(shape[2], 4);
        // Negative index
        CHECK_EQ(shape[-1], 4);
        CHECK_EQ(shape[-2], 3);
        CHECK_EQ(shape[-3], 2);
        CHECK_THROWS_AS(shape[-4], std::out_of_range);
        CHECK_THROWS_AS(shape[3], std::out_of_range);
        CHECK_THROWS_AS(Shape()[0], std::out_of_range);
        CHECK_THROWS_AS(Shape()[-1], std::out_of_range);
    }

    TEST_CASE("Shape::operator==() | Shape::operator!=()")
    {
        SUBCASE("Equal shapes")
        {
            CHECK_EQ(Shape(), Shape());
            CHECK_EQ(Shape({ 5 }), Shape(uint16_t{ 5 }));
            CHECK_EQ(Shape({ 2, 3 }), Shape({ 2, 3 }));
        }

        SUBCASE("Unequal shapes")
        {
            CHECK_NE(Shape(), Shape({ 1 }));
            CHECK_NE(Shape({ 2, 3 }), Shape({ 3, 2 }));
            CHECK_NE(Shape({ 2, 3 }), Shape({ 2, 3, 1 }));
        }
    }

    TEST_CASE("Shape::canBroadcastTo()")
    {
        SUBCASE("Compatible broadcasts")
        {
            // Scalar (0-dim) broadcasts to anything
            CHECK_UNARY(Shape().canBroadcastTo(Shape()));
            CHECK_UNARY(Shape().canBroadcastTo(Shape({ 3 })));
            CHECK_UNARY(Shape().canBroadcastTo(Shape({ 2, 3 })));
            // Exact match
            CHECK_UNARY(Shape({ 3 }).canBroadcastTo(Shape({ 3 })));
            CHECK_UNARY(Shape({ 2, 3 }).canBroadcastTo(Shape({ 2, 3 })));
            // Dim-1 broadcasts along that axis
            CHECK_UNARY(Shape({ 1 }).canBroadcastTo(Shape({ 3 })));
            CHECK_UNARY(Shape({ 1, 1 }).canBroadcastTo(Shape({ 2, 3 })));
            CHECK_UNARY(Shape({ 1, 3 }).canBroadcastTo(Shape({ 2, 3 })));
            CHECK_UNARY(Shape({ 2, 1 }).canBroadcastTo(Shape({ 2, 3 })));
            // Fewer dims: missing leading dims are treated as 1
            CHECK_UNARY(Shape({ 1 }).canBroadcastTo(Shape({ 2, 3 })));
            CHECK_UNARY(Shape({ 3 }).canBroadcastTo(Shape({ 2, 3 })));
            CHECK_UNARY(Shape({ 3 }).canBroadcastTo(Shape({ 4, 2, 3 })));
            CHECK_UNARY(Shape({ 1, 3 }).canBroadcastTo(Shape({ 4, 2, 3 })));
            CHECK_UNARY(Shape({ 4, 1, 1 }).canBroadcastTo(Shape({ 4, 2, 3 })));
        }

        SUBCASE("Incompatible broadcasts")
        {
            // More dims than destination
            CHECK_UNARY_FALSE(Shape({ 2, 3 }).canBroadcastTo(Shape({ 3 })));
            CHECK_UNARY_FALSE(Shape({ 4, 2, 3 }).canBroadcastTo(Shape({ 2, 3 })));
            // Mismatched non-1 dimensions
            CHECK_UNARY_FALSE(Shape({ 2 }).canBroadcastTo(Shape({ 3 })));
            CHECK_UNARY_FALSE(Shape({ 2, 3 }).canBroadcastTo(Shape({ 2, 4 })));
            CHECK_UNARY_FALSE(Shape({ 3, 1 }).canBroadcastTo(Shape({ 2, 3 })));
        }
    }

    TEST_CASE("Shape::resolve()")
    {
        // Exact match: no -1, compatible size
        CHECK_EQ(Shape(6).resolve(Shape(6)), Shape(6));
        CHECK_EQ(Shape(6).resolve(Shape({ 2, 3 })), Shape({ 2, 3 }));
        CHECK_EQ(Shape({ 2, 3 }).resolve(Shape(6)), Shape(6));
        CHECK_EQ(Shape({ 2, 3 }).resolve(Shape({ 2, 3 })), Shape({ 2, 3 }));

        // Inferred dimension
        CHECK_EQ(Shape(6).resolve(Shape({ -1, 3 })), Shape({ 2, 3 }));
        CHECK_EQ(Shape(6).resolve(Shape({ 2, -1 })), Shape({ 2, 3 }));
        // - Sole -1 flattens
        CHECK_EQ(Shape({ 2, 3 }).resolve(Shape(-1)), Shape(6));
        // - Zero-size: -1 inferred as 0 when total is 0
        CHECK_EQ(Shape(std::vector<int64_t>{ 0 }).resolve(Shape({ 0, -1 })), Shape({ 0, 0 }));
        // - Scalar source: size-1 shape resolves to 0-dim
        CHECK_EQ(Shape(1).resolve(Shape()), Shape());

        // Exceptions
        // - Undefined source shape
        CHECK_THROWS_AS(Shape(std::vector<int64_t>{ -1 }).resolve(Shape(1)), std::invalid_argument);
        // - Incompatible size
        CHECK_THROWS_AS(Shape(6).resolve(Shape({ 2, 4 })), std::invalid_argument);
        CHECK_THROWS_AS(Shape(6).resolve(Shape(7)), std::invalid_argument);
        // - Multiple -1
        CHECK_THROWS_AS(Shape(6).resolve(Shape({ -1, -1 })), std::invalid_argument);
        // - Non-divisible -1 inference
        CHECK_THROWS_AS(Shape(6).resolve(Shape({ -1, 4 })), std::invalid_argument);
        // - Negative dim other than -1
        CHECK_THROWS_AS(Shape(6).resolve(Shape({ -2, 3 })), std::invalid_argument);
        // - Zero-size known dim with non-zero total
        CHECK_THROWS_AS(Shape(3).resolve(Shape({ 0, -1 })), std::invalid_argument);
    }

    TEST_CASE("Shape::toString()")
    {
        CHECK_EQ(Shape().toString(), "()");
        CHECK_EQ(Shape({ 1 }).toString(), "(1)");
        CHECK_EQ(Shape({ -2, -3 }).toString(), "(-2, -3)");
        CHECK_EQ(Shape({ 4, 5, 6 }).toString(), "(4, 5, 6)");
    }
}
