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

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/array/details/CudaIndexedCopy.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

using namespace isaacsim::common::array;

namespace
{

// Detects whether `Target Op Operand` compiles, for one compound assignment operator.
#define DEFINE_SUPPORTS_IN_PLACE(Name, Op)                                                                             \
    template <typename Target, typename Operand, typename = void>                                                      \
    struct Name : std::false_type                                                                                      \
    {                                                                                                                  \
    };                                                                                                                 \
    template <typename Target, typename Operand>                                                                       \
    struct Name<Target, Operand, std::void_t<decltype(std::declval<Target>() Op std::declval<Operand>())>>             \
        : std::true_type                                                                                               \
    {                                                                                                                  \
    }

DEFINE_SUPPORTS_IN_PLACE(SupportsPlusAssign, +=);
DEFINE_SUPPORTS_IN_PLACE(SupportsMinusAssign, -=);
DEFINE_SUPPORTS_IN_PLACE(SupportsTimesAssign, *=);
DEFINE_SUPPORTS_IN_PLACE(SupportsDivideAssign, /=);

#undef DEFINE_SUPPORTS_IN_PLACE

// As with assignment, only a named array can be updated in place: `a.at(0) += b` would otherwise update a temporary
// copy when the index is advanced, and leave the array unchanged. This holds for Array and value operands alike.
template <template <typename, typename, typename> class Supports, typename Operand>
constexpr bool g_kOnlyNamedArrays = Supports<Array&, Operand, void>::value && !Supports<Array, Operand, void>::value;

static_assert(g_kOnlyNamedArrays<SupportsPlusAssign, const Array&>);
static_assert(g_kOnlyNamedArrays<SupportsPlusAssign, float>);
static_assert(g_kOnlyNamedArrays<SupportsMinusAssign, const Array&>);
static_assert(g_kOnlyNamedArrays<SupportsMinusAssign, float>);
static_assert(g_kOnlyNamedArrays<SupportsTimesAssign, const Array&>);
static_assert(g_kOnlyNamedArrays<SupportsTimesAssign, float>);
static_assert(g_kOnlyNamedArrays<SupportsDivideAssign, const Array&>);
static_assert(g_kOnlyNamedArrays<SupportsDivideAssign, float>);

// Detects whether a reduction accepts an axis argument of type `Axis`.
template <typename Axis, typename = void>
struct AcceptsAxis : std::false_type
{
};
template <typename Axis>
struct AcceptsAxis<Axis, std::void_t<decltype(sum(std::declval<const Array&>(), std::declval<Axis>()))>> : std::true_type
{
};

static_assert(AcceptsAxis<std::vector<int64_t>>::value);
static_assert(AcceptsAxis<std::vector<int>>::value);
static_assert(AcceptsAxis<std::vector<size_t>>::value);
static_assert(!AcceptsAxis<std::vector<bool>>::value);
static_assert(AcceptsAxis<std::optional<std::vector<int64_t>>>::value);
static_assert(AcceptsAxis<std::nullopt_t>::value);
// A bare integer of any integral type is a single axis, as in NumPy.
static_assert(AcceptsAxis<int>::value);
static_assert(AcceptsAxis<int64_t>::value);
static_assert(AcceptsAxis<size_t>::value);
// A bool would read as keepdims, and a floating-point value would truncate, so neither compiles.
static_assert(!AcceptsAxis<bool>::value);
static_assert(!AcceptsAxis<double>::value);

} // namespace

#define SKIP_IF_CUDA_UNAVAILABLE(device)                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if ((device) == Device::Cuda() && !(device).isAvailable())                                                     \
        {                                                                                                              \
            MESSAGE("Skipping: no CUDA device available (" << (device).toString() << ")");                             \
            return;                                                                                                    \
        }                                                                                                              \
    } while (false)

TEST_SUITE("Functions")
{

    TEST_CASE("add()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Same shape and dtype")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 10.f, 20.f, 30.f }, Dtype::Float32(), device);
            Array result = add(a, b);
            CHECK_EQ(result.shape(), Shape(3));
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 11.f, 22.f, 33.f });
        }

        SUBCASE("Operands are left unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 3.f, 4.f }, Dtype::Float32(), device);
            add(a, b);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
            CHECK_EQ(b.get<std::vector<float>>(), std::vector<float>{ 3.f, 4.f });
        }

        SUBCASE("0-D operands")
        {
            Array a(2.f, Dtype::Float32(), device);
            Array b(3.f, Dtype::Float32(), device);
            Array result = add(a, b);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.item<float>(), 5.f);
        }

        SUBCASE("Booleans add as a logical OR")
        {
            Array a(std::vector<bool>{ true, true, false, false }, Dtype::Bool(), device);
            Array b(std::vector<bool>{ true, false, true, false }, Dtype::Bool(), device);
            Array result = add(a, b);
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, true, true, false });
        }
    }

    TEST_CASE("subtract()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Same shape and dtype")
        {
            Array a(std::vector<int32_t>{ 10, 20, 30 }, Dtype::Int32(), device);
            Array b(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            Array result = subtract(a, b);
            CHECK_EQ(result.dtype(), Dtype::Int32());
            CHECK_EQ(result.get<std::vector<int32_t>>(), std::vector<int32_t>{ 9, 18, 27 });
        }

        SUBCASE("Boolean operands are rejected, as in NumPy")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            Array b(std::vector<bool>{ false, true }, Dtype::Bool(), device);
            CHECK_THROWS_AS(subtract(a, b), std::invalid_argument);
        }

        SUBCASE("A single boolean operand is allowed: only the promoted dtype matters")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            Array b(std::vector<int32_t>{ 5, 5 }, Dtype::Int32(), device);
            Array result = subtract(a, b);
            CHECK_EQ(result.dtype(), Dtype::Int32());
            CHECK_EQ(result.get<std::vector<int32_t>>(), std::vector<int32_t>{ -4, -5 });
        }
    }

    TEST_CASE("multiply()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Same shape and dtype")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            Array b(std::vector<std::vector<float>>{ { 5.f, 6.f }, { 7.f, 8.f } }, Dtype::Float32(), device);
            Array result = multiply(a, b);
            CHECK_EQ(result.shape(), Shape({ 2, 2 }));
            CHECK_EQ(result.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 5.f, 12.f }, { 21.f, 32.f } });
        }

        SUBCASE("Booleans multiply as a logical AND")
        {
            Array a(std::vector<bool>{ true, true, false, false }, Dtype::Bool(), device);
            Array b(std::vector<bool>{ true, false, true, false }, Dtype::Bool(), device);
            Array result = multiply(a, b);
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, false, false, false });
        }
    }

    TEST_CASE("divide()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Integer operands divide as true division into float64")
        {
            Array a(std::vector<int32_t>{ 1, 7, 9 }, Dtype::Int32(), device);
            Array b(std::vector<int32_t>{ 2, 2, 3 }, Dtype::Int32(), device);
            Array result = divide(a, b);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<double>>(), std::vector<double>{ 0.5, 3.5, 3.0 });
        }

        SUBCASE("Boolean operands divide into float64")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            Array b(std::vector<bool>{ true, true }, Dtype::Bool(), device);
            Array result = divide(a, b);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<double>>(), std::vector<double>{ 1.0, 0.0 });
        }

        SUBCASE("Float32 operands stay float32")
        {
            Array a(std::vector<float>{ 1.f, 3.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 2.f, 2.f }, Dtype::Float32(), device);
            Array result = divide(a, b);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 0.5f, 1.5f });
        }

        SUBCASE("Division by zero yields infinity rather than being undefined")
        {
            Array a(std::vector<int32_t>{ 1, -1 }, Dtype::Int32(), device);
            Array b(std::vector<int32_t>{ 0, 0 }, Dtype::Int32(), device);
            auto result = divide(a, b).get<std::vector<double>>();
            CHECK(std::isinf(result[0]));
            CHECK_GT(result[0], 0.0);
            CHECK(std::isinf(result[1]));
            CHECK_LT(result[1], 0.0);
        }
    }

    TEST_CASE("Broadcasting")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Row vector against a matrix")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 10.f, 20.f, 30.f }, Dtype::Float32(), device);
            Array result = add(a, b);
            CHECK_EQ(result.shape(), Shape({ 2, 3 }));
            CHECK_EQ(result.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 11.f, 22.f, 33.f }, { 14.f, 25.f, 36.f } });
        }

        SUBCASE("Column against row: both operands are broadcast")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f }, { 2.f }, { 3.f } }, Dtype::Float32(),
                    device); // (3, 1)
            Array b(std::vector<float>{ 10.f, 20.f }, Dtype::Float32(), device); // (2,)
            Array result = multiply(a, b);
            CHECK_EQ(result.shape(), Shape({ 3, 2 }));
            CHECK_EQ(result.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 10.f, 20.f }, { 20.f, 40.f }, { 30.f, 60.f } });
        }

        SUBCASE("0-D operand against an array")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array b(10.f, Dtype::Float32(), device);
            Array result = subtract(a, b);
            CHECK_EQ(result.shape(), Shape(3));
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ -9.f, -8.f, -7.f });
        }

        SUBCASE("Zero-sized dimension")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device); // (0,)
            Array b(std::vector<float>{ 10.f }, Dtype::Float32(), device); // (1,)
            Array result = add(a, b);
            CHECK_EQ(result.shape(), Shape(0));
            CHECK_EQ(result.size(), 0);
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{});
        }

        SUBCASE("Incompatible shapes")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            CHECK_THROWS_AS(add(a, b), std::invalid_argument);
        }
    }

    TEST_CASE("Element counts spanning several CUDA blocks")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // 1000 elements exceeds the kernel's 256-thread block, exercising a multi-block launch.
        constexpr size_t count = 1000;
        std::vector<float> values(count);
        for (size_t i = 0; i < count; ++i)
        {
            values[i] = static_cast<float>(i);
        }
        Array a(values, Dtype::Float32(), device);
        Array b(2.f, Dtype::Float32(), device);

        auto result = multiply(a, b).get<std::vector<float>>();
        REQUIRE_EQ(result.size(), count);
        CHECK_EQ(result.front(), 0.f);
        CHECK_EQ(result[count / 2], static_cast<float>(count / 2) * 2.f);
        CHECK_EQ(result.back(), static_cast<float>(count - 1) * 2.f);
    }

    TEST_CASE("Type promotion")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Boolean yields to the other operand")
        {
            Array a(std::vector<bool>{ true, true }, Dtype::Bool(), device);
            Array b(std::vector<int32_t>{ 5, 7 }, Dtype::Int32(), device);
            Array result = add(a, b);
            CHECK_EQ(result.dtype(), Dtype::Int32());
            CHECK_EQ(result.get<std::vector<int32_t>>(), std::vector<int32_t>{ 6, 8 });
        }

        SUBCASE("Integer and float widen to the smallest exact float")
        {
            Array f32(std::vector<float>{ 1.5f }, Dtype::Float32(), device);
            // float32 holds every int16 value exactly, but not every int32 one.
            CHECK_EQ(add(f32, Array(std::vector<int16_t>{ 2 }, Dtype::Int16(), device)).dtype(), Dtype::Float32());
            CHECK_EQ(add(f32, Array(std::vector<int32_t>{ 2 }, Dtype::Int32(), device)).dtype(), Dtype::Float64());
            CHECK_EQ(add(f32, Array(std::vector<double>{ 2.0 }, Dtype::Float64(), device)).dtype(), Dtype::Float64());
        }

        SUBCASE("Same signedness widens to the wider type")
        {
            Array a(std::vector<int16_t>{ 300 }, Dtype::Int16(), device);
            Array b(std::vector<int64_t>{ 4 }, Dtype::Int64(), device);
            Array result = multiply(a, b);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.item<int64_t>(), 1200);
        }

        SUBCASE("Signed and unsigned widen to a signed type holding both ranges")
        {
            Array i8(std::vector<int8_t>{ -1 }, Dtype::Int8(), device);
            Array u8(std::vector<uint8_t>{ 200 }, Dtype::UInt8(), device);
            Array result = add(i8, u8);
            CHECK_EQ(result.dtype(), Dtype::Int16());
            CHECK_EQ(result.item<int16_t>(), 199);

            CHECK_EQ(add(Array(std::vector<int16_t>{ 1 }, Dtype::Int16(), device),
                         Array(std::vector<uint16_t>{ 2 }, Dtype::UInt16(), device))
                         .dtype(),
                     Dtype::Int32());
            CHECK_EQ(add(Array(std::vector<int32_t>{ 1 }, Dtype::Int32(), device),
                         Array(std::vector<uint32_t>{ 2 }, Dtype::UInt32(), device))
                         .dtype(),
                     Dtype::Int64());
            // No signed type holds the full uint64 range.
            CHECK_EQ(add(Array(std::vector<int8_t>{ 1 }, Dtype::Int8(), device),
                         Array(std::vector<uint64_t>{ 2 }, Dtype::UInt64(), device))
                         .dtype(),
                     Dtype::Float64());
        }

        SUBCASE("Int64 and uint64 fall back to float64")
        {
            Array a(std::vector<int64_t>{ 1 }, Dtype::Int64(), device);
            Array b(std::vector<uint64_t>{ 2 }, Dtype::UInt64(), device);
            Array result = add(a, b);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.item<double>(), 3.0);
        }
    }

    TEST_CASE("Operators")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
        Array b(std::vector<float>{ 10.f, 20.f, 30.f }, Dtype::Float32(), device);

        CHECK_EQ((a + b).get<std::vector<float>>(), std::vector<float>{ 11.f, 22.f, 33.f });
        CHECK_EQ((a - b).get<std::vector<float>>(), std::vector<float>{ -9.f, -18.f, -27.f });
        CHECK_EQ((a * b).get<std::vector<float>>(), std::vector<float>{ 10.f, 40.f, 90.f });
        CHECK_EQ((a / b).get<std::vector<float>>(), std::vector<float>{ 0.1f, 0.1f, 0.1f });
    }

    TEST_CASE("In-place operators")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a(std::vector<float>{ 1.f, 2.f, 4.f }, Dtype::Float32(), device);
        Array b(std::vector<float>{ 4.f, 8.f, 16.f }, Dtype::Float32(), device);

        SUBCASE("Array operands")
        {
            CHECK_EQ(&(a += b), &a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 5.f, 10.f, 20.f });
            CHECK_EQ(&(a -= b), &a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 4.f });
            CHECK_EQ(&(a *= b), &a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 4.f, 16.f, 64.f });
            CHECK_EQ(&(a /= b), &a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 4.f });
            CHECK_EQ(a.dtype(), Dtype::Float32());
            CHECK_EQ(a.device(), device);
            CHECK_EQ(b.get<std::vector<float>>(), std::vector<float>{ 4.f, 8.f, 16.f });
        }

        SUBCASE("Scalar and vector operands")
        {
            a += 1;
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 2.f, 3.f, 5.f });
            a -= 0.5;
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.5f, 2.5f, 4.5f });
            a *= 2.f;
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 3.f, 5.f, 9.f });
            a /= std::vector<float>{ 3.f, 5.f, 9.f };
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 1.f, 1.f });
            CHECK_EQ(a.dtype(), Dtype::Float32());
        }

        SUBCASE("Writes through the shared buffer, as NumPy's in-place operators do")
        {
            Array alias = a;
            a += 1.f;
            CHECK_EQ(alias.get<std::vector<float>>(), std::vector<float>{ 2.f, 3.f, 5.f });

            Array matrix(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int32(), device);
            Array row = matrix.at(1);
            row *= 10;
            CHECK_EQ(matrix.get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 1, 2 }, { 30, 40 } });

            Array column = matrix.at({ slice(), 0 });
            column -= 1;
            CHECK_EQ(matrix.get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 0, 2 }, { 29, 40 } });
        }

        SUBCASE("An overlapping operand is read before it is overwritten")
        {
            Array matrix(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int32(), device);
            matrix += transpose(matrix);
            CHECK_EQ(matrix.get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 2, 5 }, { 5, 8 } });

            a += a;
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f, 8.f });

            Array values(std::vector<int32_t>{ 1, 2, 3, 4 }, Dtype::Int32(), device);
            Array head = values.at(slice(0, 3));
            Array tail = values.at(slice(1, 4));
            tail += head;
            CHECK_EQ(values.get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 3, 5, 7 });

            Array first = values.at(slice(0, 1));
            values += first;
            CHECK_EQ(values.get<std::vector<int32_t>>(), std::vector<int32_t>{ 2, 4, 6, 8 });
        }

        SUBCASE("A strided array updated with its own view")
        {
            Array matrix(
                std::vector<std::vector<float>>{ { 1.f, 9.f }, { 2.f, 9.f }, { 3.f, 9.f } }, Dtype::Float32(), device);
            Array column = matrix.at({ slice(), 0 });
            column += column;
            CHECK_EQ(matrix.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 2.f, 9.f }, { 4.f, 9.f }, { 6.f, 9.f } });
        }

        SUBCASE("Overlapping borrowed aliases of one allocation are read before they are overwritten")
        {
            // Two borrowed views of one buffer, as two DLPack imports of overlapping views are: their allocations look
            // unrelated, but their bytes overlap.
            Array owner(std::vector<int32_t>{ 1, 2, 3, 4 }, Dtype::Int32(), device);
            auto* bytes = static_cast<std::byte*>(owner.data());
            const auto borrow = [&device](std::byte* pointer)
            {
                return Array::fromBuffer(std::shared_ptr<std::byte[]>(pointer, [](std::byte*) {}), 3 * sizeof(int32_t),
                                         Shape({ 3 }), Dtype::Int32(), device);
            };
            Array head = borrow(bytes);
            Array tail = borrow(bytes + sizeof(int32_t));

            tail += head;
            CHECK_EQ(tail.get<std::vector<int32_t>>(), std::vector<int32_t>{ 3, 5, 7 });

            tail.set(head);
            CHECK_EQ(tail.get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 3, 5 });

            // The scatter form of set() reads its source in full before writing too.
            tail.set(std::vector<int64_t>{ 0, 1, 2 }, head);
            CHECK_EQ(tail.get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 1, 3 });
        }

        SUBCASE("A strided array whose result is cast is still written in place")
        {
            Array matrix = zeros({ 3, 2 }, Dtype::Float32(), device);
            Array column = matrix.at({ slice(), 0 });
            column += Array(std::vector<double>{ 1.5, 2.5, 3.5 }, Dtype::Float64(), device);
            column -= a;
            CHECK_EQ(column.dtype(), Dtype::Float32());
            CHECK_EQ(matrix.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 0.5f, 0.f }, { 0.5f, 0.f }, { -0.5f, 0.f } });
        }

        SUBCASE("The operand broadcasts to the array, but may not enlarge it")
        {
            Array matrix(
                std::vector<std::vector<float>>{ { 1.f, 2.f, 4.f }, { 8.f, 16.f, 32.f } }, Dtype::Float32(), device);
            matrix -= a;
            CHECK_EQ(matrix.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 0.f, 0.f, 0.f }, { 7.f, 14.f, 28.f } });

            Array column(std::vector<std::vector<float>>{ { 1.f }, { 2.f } }, Dtype::Float32(), device);
            CHECK_THROWS_AS(a += column, std::invalid_argument);
            CHECK_THROWS_AS(a += Array(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device), std::invalid_argument);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 4.f });

            Array scalar(1.f, Dtype::Float32(), device);
            CHECK_THROWS_AS(scalar += a, std::invalid_argument);
            CHECK_EQ(scalar.item<float>(), 1.f);
        }

        SUBCASE("The result casts to the array's dtype under NumPy's same_kind rule")
        {
            Array integers(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            integers += Array(std::vector<int64_t>{ 10, 20, 30 }, Dtype::Int64(), device);
            CHECK_EQ(integers.dtype(), Dtype::Int32());
            CHECK_EQ(integers.get<std::vector<int32_t>>(), std::vector<int32_t>{ 11, 22, 33 });

            CHECK_THROWS_AS(integers += 0.5, std::invalid_argument);
            CHECK_THROWS_AS(integers *= b, std::invalid_argument);
            CHECK_THROWS_AS(integers /= 1, std::invalid_argument);
            CHECK_EQ(integers.get<std::vector<int32_t>>(), std::vector<int32_t>{ 11, 22, 33 });

            a += Array(std::vector<double>{ 1.0, 1.0, 1.0 }, Dtype::Float64(), device);
            CHECK_EQ(a.dtype(), Dtype::Float32());
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 2.f, 3.f, 5.f });

            Array bytes(std::vector<uint8_t>{ 1, 2, 3 }, Dtype::UInt8(), device);
            bytes += 1;
            CHECK_EQ(bytes.get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 2, 3, 4 });
            CHECK_THROWS_AS(bytes -= Array(std::vector<int8_t>{ 1, 1, 1 }, Dtype::Int8(), device), std::invalid_argument);
            CHECK_THROWS_AS(bytes += 300, std::overflow_error);
            CHECK_EQ(bytes.get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 2, 3, 4 });

            Array shorts(std::vector<int16_t>{ 1, 2, 3 }, Dtype::Int16(), device);
            shorts += bytes;
            CHECK_EQ(shorts.get<std::vector<int16_t>>(), std::vector<int16_t>{ 3, 5, 7 });

            Array flags(std::vector<bool>{ true, false, false }, Dtype::Bool(), device);
            flags += Array(std::vector<bool>{ false, false, true }, Dtype::Bool(), device);
            CHECK_EQ(flags.get<std::vector<bool>>(), std::vector<bool>{ true, false, true });
            CHECK_THROWS_AS(flags += 1, std::invalid_argument);
            CHECK_THROWS_AS(flags -= flags, std::invalid_argument);
        }

        SUBCASE("A float16 array takes a scalar, which computes in float32, but not a float16 array")
        {
            Array halves(std::vector<float>{ 1.f, 2.f, 4.f }, Dtype::Float16(), device);
            halves += 1.0;
            halves /= 2;
            CHECK_EQ(halves.dtype(), Dtype::Float16());
            CHECK_EQ(halves.get<std::vector<float>>(), std::vector<float>{ 1.f, 1.5f, 2.5f });

            Array other(std::vector<float>{ 1.f, 1.f, 1.f }, Dtype::Float16(), device);
            CHECK_THROWS_AS(halves += other, std::invalid_argument);
            CHECK_THROWS_AS(halves /= other, std::invalid_argument);
            CHECK_EQ(halves.get<std::vector<float>>(), std::vector<float>{ 1.f, 1.5f, 2.5f });
        }

        SUBCASE("A read-only array is rejected before anything is computed")
        {
            Array readOnly = a.asReadOnly();
            CHECK_THROWS_AS(readOnly += 1.f, std::runtime_error);
            CHECK_THROWS_AS(readOnly -= b, std::runtime_error);
            CHECK_THROWS_AS(readOnly *= 2.f, std::runtime_error);
            CHECK_THROWS_AS(readOnly /= b, std::runtime_error);

            Array broadcast = a.broadcastTo({ 2, 3 });
            CHECK_THROWS_AS(broadcast += 1.f, std::runtime_error);

            // The value operand would overflow uint8; the read-only check comes first.
            Array readOnlyBytes = zeros({ 3 }, Dtype::UInt8(), device).asReadOnly();
            CHECK_THROWS_AS(readOnlyBytes += 300, std::runtime_error);
            CHECK_THROWS_AS(readOnlyBytes -= 300, std::runtime_error);
            CHECK_THROWS_AS(readOnlyBytes *= 300, std::runtime_error);
            Array readOnlyFlags = zeros({ 3 }, Dtype::Bool(), device).asReadOnly();
            CHECK_THROWS_AS(readOnlyFlags /= std::numeric_limits<uint64_t>::max(), std::runtime_error);

            // The mismatched shape would throw std::invalid_argument; the read-only check comes first.
            CHECK_THROWS_AS(
                readOnly += Array(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device), std::runtime_error);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 4.f });
        }

        SUBCASE("Operands on different devices")
        {
            if (device == Device::Cpu())
            {
                return;
            }
            Array cpu(std::vector<float>{ 1.f, 1.f, 1.f }, Dtype::Float32(), Device::Cpu());
            CHECK_THROWS_AS(a += cpu, std::invalid_argument);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 4.f });
        }
    }

    TEST_CASE("Broadcast and strided operands are read in place")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("A column broadcasts against a row")
        {
            Array column(std::vector<std::vector<int32_t>>{ { 10 }, { 20 } }, Dtype::Int32(), device);
            Array row(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            CHECK_EQ(add(column, row).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 11, 12, 13 }, { 21, 22, 23 } });
            CHECK_EQ(subtract(row, column).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { -9, -8, -7 }, { -19, -18, -17 } });
            CHECK_EQ(less(row, Array(std::vector<std::vector<int32_t>>{ { 2 }, { 4 } }, Dtype::Int32(), device))
                         .get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { true, false, false }, { true, true, true } });
        }

        SUBCASE("A 0-D operand broadcasts to every element")
        {
            Array matrix(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            Array scale(2.f, Dtype::Float32(), device);
            CHECK_EQ(multiply(matrix, scale).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 2.f, 4.f }, { 6.f, 8.f } });
            CHECK_EQ(equal(scale, matrix).get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { false, true }, { false, false } });
        }

        SUBCASE("Transposed and stepped views")
        {
            Array matrix(std::vector<std::vector<int64_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }, Dtype::Int64(), device);
            Array transposed = transpose(matrix);
            Array ones3x2(std::vector<std::vector<int64_t>>{ { 1, 1 }, { 1, 1 }, { 1, 1 } }, Dtype::Int64(), device);
            CHECK_EQ(add(transposed, ones3x2).get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 2, 5 }, { 3, 6 }, { 4, 7 } });

            Array values(std::vector<double>{ 0.0, 1.0, 2.0, 3.0, 4.0, 5.0 }, Dtype::Float64(), device);
            Array even = values.at(slice(std::nullopt, std::nullopt, 2));
            Array odd = values.at(slice(1, std::nullopt, 2));
            CHECK_EQ(multiply(even, odd).get<std::vector<double>>(), std::vector<double>{ 0.0, 6.0, 20.0 });
            CHECK_EQ(greater(odd, even).get<std::vector<bool>>(), std::vector<bool>{ true, true, true });
        }

        SUBCASE("Operands of different dtypes broadcast after the cast")
        {
            Array column(std::vector<std::vector<int32_t>>{ { 1 }, { 2 } }, Dtype::Int32(), device);
            Array row(std::vector<double>{ 0.5, 0.25 }, Dtype::Float64(), device);
            Array result = add(column, row);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<std::vector<double>>>(),
                     std::vector<std::vector<double>>{ { 1.5, 1.25 }, { 2.5, 2.25 } });
        }

        SUBCASE("The exact signed and unsigned comparison broadcasts")
        {
            Array signedColumn(std::vector<std::vector<int64_t>>{ { -1 }, { 5 } }, Dtype::Int64(), device);
            Array unsignedRow(std::vector<uint64_t>{ 0, 5 }, Dtype::UInt64(), device);
            CHECK_EQ(less(signedColumn, unsignedRow).get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { true, true }, { false, false } });
        }

        SUBCASE("An empty broadcast shape")
        {
            Array empty2d = zeros({ 0, 3 }, Dtype::Float32(), device);
            Array row(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            CHECK_EQ(add(empty2d, row).shape(), Shape({ 0, 3 }));
            CHECK_EQ(less(row, empty2d).shape(), Shape({ 0, 3 }));
        }

        SUBCASE("Many rows against one, past a single kernel block")
        {
            // 1000 x 3 elements span several 256-thread blocks.
            std::vector<std::vector<float>> rows(1000, std::vector<float>{ 1.f, 2.f, 3.f });
            Array points(rows, Dtype::Float32(), device);
            Array offset(std::vector<float>{ 10.f, 20.f, 30.f }, Dtype::Float32(), device);
            Array sums = sum(add(points, offset));
            CHECK_EQ(sums.item<double>(), doctest::Approx(1000.0 * (11.0 + 22.0 + 33.0)));
        }

        SUBCASE("Several outer axes wrap at once")
        {
            // transpose() of a (2, 3, 4) array reads with strides (1, 4, 12), so every outer axis wraps.
            std::vector<int32_t> values(24);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<int32_t>(i);
            }
            Array cube = Array(values, Dtype::Int32(), device).reshape(Shape({ 2, 3, 4 }));
            Array row(std::vector<int32_t>{ 100, 200 }, Dtype::Int32(), device);
            Array result = add(transpose(cube), row);
            std::vector<std::vector<std::vector<int32_t>>> expected(
                4, std::vector<std::vector<int32_t>>(3, std::vector<int32_t>(2)));
            std::vector<std::vector<std::vector<bool>>> expectedLess(
                4, std::vector<std::vector<bool>>(3, std::vector<bool>(2)));
            for (int32_t i = 0; i < 4; ++i)
            {
                for (int32_t j = 0; j < 3; ++j)
                {
                    for (int32_t k = 0; k < 2; ++k)
                    {
                        const int32_t element = k * 12 + j * 4 + i;
                        expected[i][j][k] = element + (k == 0 ? 100 : 200);
                        expectedLess[i][j][k] = element < 10;
                    }
                }
            }
            CHECK_EQ(result.get<std::vector<std::vector<std::vector<int32_t>>>>(), expected);
            CHECK_EQ(less(transpose(cube), Array(int32_t{ 10 }, Dtype::Int32(), device))
                         .get<std::vector<std::vector<std::vector<bool>>>>(),
                     expectedLess);
        }

        SUBCASE("Axes that every layout traverses as one are merged, and the others are kept")
        {
            // The middle operand replicates its first and last axes, so only the destination's axes could merge.
            std::vector<int32_t> values(24);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<int32_t>(i);
            }
            Array cube = Array(values, Dtype::Int32(), device).reshape(Shape({ 2, 3, 4 }));
            Array middle =
                Array(std::vector<int32_t>{ 100, 200, 300 }, Dtype::Int32(), device).reshape(Shape({ 1, 3, 1 }));
            const Shape shape({ 2, 3, 4 });
            CHECK(all(equal(add(cube, middle), add(cube, middle.broadcastTo(shape).contiguous()))).item<bool>());

            // Rows of a padded matrix are not contiguous with each other, so its two axes stay apart.
            Array padded =
                Array(std::vector<std::vector<int32_t>>{ { 1, 2, 3, 9 }, { 4, 5, 6, 9 } }, Dtype::Int32(), device);
            Array left = padded.at({ slice(), slice(0, 3) });
            CHECK_EQ(multiply(left, left).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 1, 4, 9 }, { 16, 25, 36 } });
        }

        SUBCASE("A layout too long to pass to the kernel by value")
        {
            // 23 axes that cannot merge, because the second operand replicates every other one, need 92 layout
            // values: more than the kernel takes by value.
            std::vector<int64_t> dimensions(23, 2);
            std::vector<int64_t> alternating(23, 1);
            for (size_t axis = 1; axis < alternating.size(); axis += 2)
            {
                alternating[axis] = 2;
            }
            const Shape shape(dimensions);
            Array full = ones(shape, Dtype::Int32(), device);
            std::vector<int32_t> pattern(static_cast<size_t>(Shape(alternating).size()));
            for (size_t i = 0; i < pattern.size(); ++i)
            {
                pattern[i] = static_cast<int32_t>(i);
            }
            Array replicated = Array(pattern, Dtype::Int32(), device).reshape(Shape(alternating));
            const Array expanded = replicated.broadcastTo(shape).contiguous();
            CHECK(all(equal(add(full, replicated), add(full, expanded))).item<bool>());
            CHECK(all(equal(less(replicated, full * 1000), less(expanded, full * 1000))).item<bool>());
        }
    }

    TEST_CASE("ArrayLike operands")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);

        SUBCASE("Functions")
        {
            CHECK_EQ(add(a, 10.f).get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f });
            CHECK_EQ(add(10.f, a).get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f });
            CHECK_EQ(subtract(a, 1.f).get<std::vector<float>>(), std::vector<float>{ 0.f, 1.f, 2.f });
            CHECK_EQ(subtract(1.f, a).get<std::vector<float>>(), std::vector<float>{ 0.f, -1.f, -2.f });
            CHECK_EQ(multiply(a, 2.f).get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f, 6.f });
            CHECK_EQ(multiply(2.f, a).get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f, 6.f });
            CHECK_EQ(divide(a, 2.f).get<std::vector<float>>(), std::vector<float>{ 0.5f, 1.f, 1.5f });
            CHECK_EQ(divide(6.f, a).get<std::vector<float>>(), std::vector<float>{ 6.f, 3.f, 2.f });
        }

        SUBCASE("Operators")
        {
            CHECK_EQ((a + 10.f).get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f });
            CHECK_EQ((10.f + a).get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f });
            CHECK_EQ((a - 1.f).get<std::vector<float>>(), std::vector<float>{ 0.f, 1.f, 2.f });
            CHECK_EQ((1.f - a).get<std::vector<float>>(), std::vector<float>{ 0.f, -1.f, -2.f });
            CHECK_EQ((a * 2.f).get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f, 6.f });
            CHECK_EQ((2.f * a).get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f, 6.f });
            CHECK_EQ((a / 2.f).get<std::vector<float>>(), std::vector<float>{ 0.5f, 1.f, 1.5f });
            CHECK_EQ((6.f / a).get<std::vector<float>>(), std::vector<float>{ 6.f, 3.f, 2.f });
        }

        SUBCASE("Vector operand")
        {
            CHECK_EQ(add(a, std::vector<float>{ 10.f, 20.f, 30.f }).get<std::vector<float>>(),
                     std::vector<float>{ 11.f, 22.f, 33.f });
        }

        SUBCASE("Nested std::array operands convert on the array's device")
        {
            const Array sum1 = add(a, std::array<float, 3>{ 10.f, 20.f, 30.f });
            CHECK_EQ(sum1.device(), a.device());
            CHECK_EQ(sum1.get<std::vector<float>>(), std::vector<float>{ 11.f, 22.f, 33.f });

            const Array sum2 = std::array<std::array<float, 1>, 2>{ { { 10.f }, { 20.f } } } + a;
            CHECK_EQ(sum2.shape(), Shape({ 2, 3 }));
            CHECK_EQ(sum2.flatten().get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f, 21.f, 22.f, 23.f });

            CHECK_EQ(less(a, std::array<std::array<std::array<std::array<float, 1>, 1>, 1>, 1>{}).shape(),
                     Shape({ 1, 1, 1, 3 }));
        }

        SUBCASE("A zero-length std::array operand keeps the lengths below it")
        {
            // Read as a nested std::vector, the operand would have shape (0, 0) and not broadcast against (0, 3).
            const Array empty = zeros(Shape({ 0, 3 }), Dtype::Float32(), device);
            const Array sum = add(empty, std::array<std::array<float, 3>, 0>{});
            CHECK_EQ(sum.shape(), Shape({ 0, 3 }));
            CHECK_EQ(sum.device(), device);
        }

        SUBCASE("3-D and 4-D vector operands broadcast against the array")
        {
            const Array sum3 = add(a, std::vector<std::vector<std::vector<float>>>{ { { 10.f } }, { { 20.f } } });
            CHECK_EQ(sum3.shape(), Shape({ 2, 1, 3 }));
            CHECK_EQ(sum3.flatten().get<std::vector<float>>(), std::vector<float>{ 11.f, 12.f, 13.f, 21.f, 22.f, 23.f });

            const Array sum4 = add(std::vector<std::vector<std::vector<std::vector<float>>>>{ { { { 1.f } } } }, a);
            CHECK_EQ(sum4.shape(), Shape({ 1, 1, 1, 3 }));
            CHECK_EQ(sum4.flatten().get<std::vector<float>>(), std::vector<float>{ 2.f, 3.f, 4.f });
        }
    }

    TEST_CASE("Scalar operands are weak, as in NumPy")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("A floating-point scalar takes a floating-point array's dtype")
        {
            Array a(std::vector<float>{ 0.1f }, Dtype::Float32(), device);
            Array sum = a + 0.1;
            CHECK_EQ(sum.dtype(), Dtype::Float32());
            CHECK_EQ(sum.get<std::vector<float>>(), std::vector<float>{ 0.1f + 0.1f });
            CHECK_EQ((0.1 * a).dtype(), Dtype::Float32());
        }

        SUBCASE("An integer scalar takes an integer or floating-point array's dtype")
        {
            Array bytes(std::vector<int32_t>{ 1, 200 }, Dtype::UInt8(), device);
            Array sum = bytes + 1;
            CHECK_EQ(sum.dtype(), Dtype::UInt8());
            CHECK_EQ(sum.get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 2, 201 });
            // Arithmetic in uint8 wraps, as in NumPy.
            CHECK_EQ((1 - bytes).get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 0, 57 });
            CHECK_EQ((Array(std::vector<float>{ 0.5f }, Dtype::Float32(), device) + 1).dtype(), Dtype::Float32());
            // True division still computes in floating point.
            Array integers(std::vector<int32_t>{ 1 }, Dtype::Int32(), device);
            CHECK_EQ((integers / 2).dtype(), Dtype::Float64());
            CHECK_EQ((integers / 2).get<std::vector<double>>(), std::vector<double>{ 0.5 });
        }

        SUBCASE("A floating-point scalar promotes an integer array to float64")
        {
            Array a(std::vector<int32_t>{ 1, -5 }, Dtype::Int8(), device);
            Array product = a * 2.5f;
            CHECK_EQ(product.dtype(), Dtype::Float64());
            CHECK_EQ(product.get<std::vector<double>>(), std::vector<double>{ 2.5, -12.5 });
        }

        SUBCASE("Scalars against a boolean array")
        {
            Array flags(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_EQ((flags + 1).dtype(), Dtype::Int64());
            CHECK_EQ((flags + 1).get<std::vector<int64_t>>(), std::vector<int64_t>{ 2, 1 });
            CHECK_EQ((flags + 1.5).dtype(), Dtype::Float64());
            CHECK_EQ((flags + true).dtype(), Dtype::Bool());
        }

        SUBCASE("An integer scalar out of range raises in arithmetic")
        {
            Array bytes(std::vector<int32_t>{ 1, 200 }, Dtype::UInt8(), device);
            CHECK_THROWS_AS(bytes + 300, std::overflow_error);
            CHECK_THROWS_AS(bytes + (-1), std::overflow_error);
            CHECK_THROWS_AS(300 - bytes, std::overflow_error);
            Array integers(std::vector<int32_t>{ 1 }, Dtype::Int32(), device);
            CHECK_THROWS_AS(integers * (int64_t{ 1 } << 40), std::overflow_error);
            Array wide(std::vector<uint64_t>{ 1 }, Dtype::UInt64(), device);
            CHECK_THROWS_AS(wide + (-1), std::overflow_error);
        }

        SUBCASE("An integer scalar out of range compares by value")
        {
            Array bytes(std::vector<int32_t>{ 1, 200 }, Dtype::UInt8(), device);
            CHECK_EQ((bytes < 300).get<std::vector<bool>>(), std::vector<bool>{ true, true });
            CHECK_EQ((300 > bytes).get<std::vector<bool>>(), std::vector<bool>{ true, true });
            CHECK_EQ((bytes > -1).get<std::vector<bool>>(), std::vector<bool>{ true, true });
            CHECK_EQ((bytes == 300).get<std::vector<bool>>(), std::vector<bool>{ false, false });
            CHECK_EQ((bytes <= -1).get<std::vector<bool>>(), std::vector<bool>{ false, false });
            CHECK_EQ((bytes >= 300).get<std::vector<bool>>(), std::vector<bool>{ false, false });
            CHECK_EQ((bytes != 300).get<std::vector<bool>>(), std::vector<bool>{ true, true });
            // A uint64 scalar beyond int64 against a signed array, and a negative scalar against uint64, go through
            // the exact signed/unsigned comparison.
            Array signedValues(std::vector<int64_t>{ std::numeric_limits<int64_t>::max() }, Dtype::Int64(), device);
            const uint64_t beyond = uint64_t{ 1 } << 63;
            CHECK_EQ((signedValues < beyond).get<std::vector<bool>>(), std::vector<bool>{ true });
            CHECK_EQ((signedValues == beyond).get<std::vector<bool>>(), std::vector<bool>{ false });
            Array wide(std::vector<uint64_t>{ 0 }, Dtype::UInt64(), device);
            CHECK_EQ((wide < -1).get<std::vector<bool>>(), std::vector<bool>{ false });
            CHECK_EQ((wide >= -1).get<std::vector<bool>>(), std::vector<bool>{ true });
            CHECK_EQ((wide == -1).get<std::vector<bool>>(), std::vector<bool>{ false });
        }

        SUBCASE("A scalar computes in float32 against a float16 array, and compares in float16")
        {
            Array half(std::vector<float>{ 0.5f }, Dtype::Float16(), device);
            Array sum = half + 1;
            CHECK_EQ(sum.dtype(), Dtype::Float32());
            CHECK_EQ(sum.get<std::vector<float>>(), std::vector<float>{ 1.5f });
            CHECK_EQ((half * 2.0).get<std::vector<float>>(), std::vector<float>{ 1.0f });
            CHECK_EQ((half / 2).dtype(), Dtype::Float32());
            Array tenth(std::vector<float>{ 0.1f }, Dtype::Float16(), device);
            CHECK_EQ((tenth == 0.1).get<std::vector<bool>>(), std::vector<bool>{ true });
        }

        SUBCASE("True division never raises for an integer scalar, as in NumPy")
        {
            Array bytes(std::vector<int32_t>{ 3, 6 }, Dtype::UInt8(), device);
            Array quotient = bytes / 300;
            CHECK_EQ(quotient.dtype(), Dtype::Float64());
            CHECK_EQ(quotient.get<std::vector<double>>(), std::vector<double>{ 0.01, 0.02 });
            CHECK_EQ((bytes / -1).get<std::vector<double>>(), std::vector<double>{ -3.0, -6.0 });
            CHECK_EQ((600 / bytes).get<std::vector<double>>(), std::vector<double>{ 200.0, 100.0 });
        }

        SUBCASE("An integer scalar out of range raises in power")
        {
            Array bytes(std::vector<int32_t>{ 1 }, Dtype::UInt8(), device);
            CHECK_THROWS_AS(power(bytes, 300), std::overflow_error);
        }

        SUBCASE("An integer scalar beyond int64 raises against a boolean array, as in NumPy")
        {
            Array flags(std::vector<bool>{ true }, Dtype::Bool(), device);
            const uint64_t beyond = uint64_t{ 1 } << 63;
            CHECK_THROWS_AS(flags + beyond, std::overflow_error);
            CHECK_THROWS_AS(flags < beyond, std::overflow_error);
            CHECK_THROWS_AS(flags / beyond, std::overflow_error);
        }

        SUBCASE("A double scalar beyond float32's range is infinity")
        {
            Array a(std::vector<float>{ 1.f }, Dtype::Float32(), device);
            CHECK_EQ((a < 1e300).get<std::vector<bool>>(), std::vector<bool>{ true });
            CHECK_EQ(
                (a + -1e300).get<std::vector<float>>(), std::vector<float>{ -std::numeric_limits<float>::infinity() });
        }

        SUBCASE("A vector operand keeps its own dtype")
        {
            Array a(std::vector<float>{ 0.1f }, Dtype::Float32(), device);
            CHECK_EQ(add(a, std::vector<double>{ 0.1 }).dtype(), Dtype::Float64());
        }
    }

    TEST_CASE("logicalNot()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Boolean operand")
        {
            Array a(std::vector<bool>{ true, false, true }, Dtype::Bool(), device);
            Array result = logicalNot(a);
            CHECK_EQ(result.shape(), Shape(3));
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
        }

        SUBCASE("Non-zero is true for any dtype, as in NumPy")
        {
            Array integers(std::vector<int32_t>{ 0, 1, -2 }, Dtype::Int32(), device);
            CHECK_EQ(logicalNot(integers).dtype(), Dtype::Bool());
            CHECK_EQ(logicalNot(integers).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });

            Array floats(std::vector<float>{ 0.f, -0.f, 0.5f }, Dtype::Float32(), device);
            CHECK_EQ(logicalNot(floats).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
        }

        SUBCASE("NaN is true, so its negation is false")
        {
            Array a(std::vector<float>{ std::nanf("") }, Dtype::Float32(), device);
            CHECK_EQ(logicalNot(a).get<std::vector<bool>>(), std::vector<bool>{ false });
        }

        SUBCASE("Float16 operand, as in NumPy")
        {
            Array a(std::vector<float>{ 0.0f, 2.0f, std::nanf("") }, Dtype::Float16(), device);
            Array result = logicalNot(a);
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            logicalNot(a);
            CHECK_EQ(a.get<std::vector<bool>>(), std::vector<bool>{ true, false });
        }

        SUBCASE("Shape is preserved")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 0, 1 }, { 2, 0 } }, Dtype::Int32(), device);
            CHECK_EQ(logicalNot(a).shape(), Shape({ 2, 2 }));
        }

        SUBCASE("0-D operand")
        {
            Array a(0.f, Dtype::Float32(), device);
            Array result = logicalNot(a);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.item<bool>(), true);
        }

        SUBCASE("Zero-sized dimension")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_EQ(logicalNot(a).size(), 0);
        }
    }

    TEST_CASE("negative()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Float operand keeps its dtype")
        {
            Array a(std::vector<float>{ 1.f, -2.f, 0.f }, Dtype::Float32(), device);
            Array result = negative(a);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ -1.f, 2.f, -0.f });
        }

        SUBCASE("Signed integer operand")
        {
            Array a(std::vector<int32_t>{ 3, -4 }, Dtype::Int32(), device);
            CHECK_EQ(negative(a).get<std::vector<int32_t>>(), std::vector<int32_t>{ -3, 4 });
        }

        SUBCASE("Unsigned negation wraps around, as in NumPy")
        {
            Array a(std::vector<uint8_t>{ 0, 1, 200 }, Dtype::UInt8(), device);
            CHECK_EQ(negative(a).dtype(), Dtype::UInt8());
            CHECK_EQ(negative(a).get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 0, 255, 56 });
        }

        SUBCASE("Signed overflow reproduces the minimum value, as in NumPy")
        {
            Array a(std::vector<int8_t>{ -128 }, Dtype::Int8(), device);
            CHECK_EQ(negative(a).get<std::vector<int8_t>>(), std::vector<int8_t>{ -128 });
        }

        SUBCASE("Boolean operands are rejected, as in NumPy")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_THROWS_AS(negative(a), std::invalid_argument);
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            negative(a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
        }
    }

    TEST_CASE("sqrt()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Floating-point operands keep their dtype")
        {
            Array a(std::vector<float>{ 4.f, 9.f, 0.f }, Dtype::Float32(), device);
            Array result = sqrt(a);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 2.f, 3.f, 0.f });
        }

        SUBCASE("Integer and boolean operands are computed in floating point")
        {
            Array a(std::vector<int32_t>{ 4, 16 }, Dtype::Int32(), device);
            Array result = sqrt(a);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<double>>(), std::vector<double>{ 2.0, 4.0 });

            Array flags(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_EQ(sqrt(flags).dtype(), Dtype::Float64());
            CHECK_EQ(sqrt(flags).get<std::vector<double>>(), std::vector<double>{ 1.0, 0.0 });
        }

        SUBCASE("A negative operand yields NaN rather than throwing")
        {
            Array a(std::vector<double>{ -1.0 }, Dtype::Float64(), device);
            CHECK(std::isnan(sqrt(a).toDevice(Device::Cpu()).item<double>()));
        }

        SUBCASE("The operand is left unchanged")
        {
            Array a(std::vector<double>{ 4.0, 9.0 }, Dtype::Float64(), device);
            sqrt(a);
            CHECK_EQ(a.get<std::vector<double>>(), std::vector<double>{ 4.0, 9.0 });
        }
    }

    TEST_CASE("power()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Element-wise exponentiation")
        {
            Array a(std::vector<double>{ 2.0, 3.0, 4.0 }, Dtype::Float64(), device);
            Array b(std::vector<double>{ 3.0, 2.0, 0.5 }, Dtype::Float64(), device);
            CHECK_EQ(power(a, b).get<std::vector<double>>(), std::vector<double>{ 8.0, 9.0, 2.0 });
        }

        SUBCASE("Integer operands are computed in floating point")
        {
            Array a(std::vector<int32_t>{ 2, 3 }, Dtype::Int32(), device);
            Array result = power(a, 2);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<double>>(), std::vector<double>{ 4.0, 9.0 });
        }

        SUBCASE("A scalar operand broadcasts on either side")
        {
            Array a(std::vector<double>{ 2.0, 3.0 }, Dtype::Float64(), device);
            CHECK_EQ(power(a, 2.0).get<std::vector<double>>(), std::vector<double>{ 4.0, 9.0 });
            CHECK_EQ(power(2.0, a).get<std::vector<double>>(), std::vector<double>{ 4.0, 8.0 });
        }

        SUBCASE("A negative exponent is a reciprocal rather than an error")
        {
            Array a(std::vector<double>{ 2.0, 4.0 }, Dtype::Float64(), device);
            CHECK_EQ(power(a, -1.0).get<std::vector<double>>(), std::vector<double>{ 0.5, 0.25 });
        }
    }

    TEST_CASE("absolute()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Float operand keeps its dtype")
        {
            Array a(std::vector<float>{ 1.f, -2.5f, 0.f }, Dtype::Float32(), device);
            Array result = absolute(a);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.5f, 0.f });
        }

        SUBCASE("Negative zero becomes positive zero")
        {
            Array a(std::vector<double>{ -0.0 }, Dtype::Float64(), device);
            // Distinguishes +0.0 from -0.0, which compare equal.
            CHECK_UNARY_FALSE(std::signbit(absolute(a).get<std::vector<double>>().front()));
        }

        SUBCASE("Signed integer operand")
        {
            Array a(std::vector<int32_t>{ 3, -4, 0 }, Dtype::Int32(), device);
            CHECK_EQ(absolute(a).get<std::vector<int32_t>>(), std::vector<int32_t>{ 3, 4, 0 });
        }

        SUBCASE("Unsigned and boolean operands are the identity")
        {
            Array unsignedArray(std::vector<uint8_t>{ 0, 200 }, Dtype::UInt8(), device);
            CHECK_EQ(absolute(unsignedArray).get<std::vector<uint8_t>>(), std::vector<uint8_t>{ 0, 200 });

            Array booleans(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_EQ(absolute(booleans).dtype(), Dtype::Bool());
            CHECK_EQ(absolute(booleans).get<std::vector<bool>>(), std::vector<bool>{ true, false });
        }

        SUBCASE("Signed overflow reproduces the minimum value, as in NumPy")
        {
            Array a(std::vector<int8_t>{ -128 }, Dtype::Int8(), device);
            CHECK_EQ(absolute(a).get<std::vector<int8_t>>(), std::vector<int8_t>{ -128 });
        }
    }

    TEST_CASE("Unary operators")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a(std::vector<float>{ 1.f, -2.f, 0.f }, Dtype::Float32(), device);
        CHECK_EQ((-a).get<std::vector<float>>(), std::vector<float>{ -1.f, 2.f, -0.f });
        CHECK_EQ((!a).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
    }

    TEST_CASE("Unary element counts spanning several CUDA blocks")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // 1000 elements exceeds the kernel's 256-thread block, exercising a multi-block launch.
        constexpr size_t count = 1000;
        std::vector<float> values(count);
        for (size_t i = 0; i < count; ++i)
        {
            values[i] = -static_cast<float>(i);
        }
        Array a(values, Dtype::Float32(), device);

        auto result = absolute(a).get<std::vector<float>>();
        REQUIRE_EQ(result.size(), count);
        CHECK_EQ(result.front(), 0.f);
        CHECK_EQ(result[count / 2], static_cast<float>(count / 2));
        CHECK_EQ(result.back(), static_cast<float>(count - 1));

        // Only element 0 is zero, so exactly one element negates to true.
        auto mask = logicalNot(a).get<std::vector<bool>>();
        REQUIRE_EQ(mask.size(), count);
        CHECK_EQ(std::count(mask.begin(), mask.end(), true), 1);
    }

    TEST_CASE("isFinite(), isNan(), and isInfinite()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const double infinity = std::numeric_limits<double>::infinity();
        const double nan = std::numeric_limits<double>::quiet_NaN();

        SUBCASE("Floating-point operands")
        {
            auto dtype = GENERATE(Dtype::Float32(), Dtype::Float64(), Dtype::Float16());
            Array a(std::vector<double>{ 1.5, -infinity, nan, infinity, 0.0 }, dtype, device);
            Array finite = isFinite(a);
            CHECK_EQ(finite.dtype(), Dtype::Bool());
            CHECK_EQ(finite.device(), device);
            CHECK_EQ(finite.get<std::vector<bool>>(), std::vector<bool>{ true, false, false, false, true });
            CHECK_EQ(isNan(a).get<std::vector<bool>>(), std::vector<bool>{ false, false, true, false, false });
            CHECK_EQ(isInfinite(a).get<std::vector<bool>>(), std::vector<bool>{ false, true, false, true, false });
        }

        SUBCASE("Boolean and integer values are always finite, as in NumPy")
        {
            auto dtype = GENERATE(Dtype::Bool(), Dtype::Int32(), Dtype::UInt8(), Dtype::Int64());
            Array a(std::vector<int32_t>{ 0, 1, 1 }, dtype, device);
            CHECK_EQ(isFinite(a).get<std::vector<bool>>(), std::vector<bool>{ true, true, true });
            CHECK_EQ(isNan(a).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(isInfinite(a).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
        }

        SUBCASE("Shape is preserved")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            CHECK_EQ(isFinite(a).shape(), Shape({ 2, 3 }));
            CHECK_EQ(isNan(a.at(0)).shape(), Shape(3));
            CHECK_EQ(isInfinite(Array(1.f, Dtype::Float32(), device)).ndim(), 0);
        }

        SUBCASE("Non-contiguous operand")
        {
            Array a(std::vector<std::vector<double>>{ { 1.0, nan }, { infinity, 2.0 } }, Dtype::Float64(), device);
            CHECK_EQ(isFinite(transpose(a)).get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { true, false }, { false, true } });
        }

        SUBCASE("Zero-sized dimension")
        {
            Array a = zeros(Shape({ 0, 3 }), Dtype::Float32(), device);
            for (const Array& result : { isFinite(a), isNan(a), isInfinite(a) })
            {
                CHECK_EQ(result.shape(), Shape({ 0, 3 }));
                CHECK_EQ(result.dtype(), Dtype::Bool());
            }
        }
    }

    TEST_CASE("Comparisons")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Every comparison")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 2.f, 2.f, 2.f }, Dtype::Float32(), device);
            Array result = less(a, b);
            CHECK_EQ(result.shape(), Shape(3));
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ(lessEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
            CHECK_EQ(greater(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
            CHECK_EQ(greaterEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, true, true });
            CHECK_EQ(equal(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ(notEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ true, false, true });
        }

        SUBCASE("Operators")
        {
            Array a(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            Array b(std::vector<int32_t>{ 2, 2, 2 }, Dtype::Int32(), device);
            CHECK_EQ((a < b).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ((a <= b).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
            CHECK_EQ((a > b).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
            CHECK_EQ((a >= b).get<std::vector<bool>>(), std::vector<bool>{ false, true, true });
            CHECK_EQ((a == b).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ((a != b).get<std::vector<bool>>(), std::vector<bool>{ true, false, true });
        }

        SUBCASE("Scalar operands on either side")
        {
            Array a(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            CHECK_EQ(less(a, 2).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ(less(2, a).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
            CHECK_EQ((a <= 2).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
            CHECK_EQ((2 <= a).get<std::vector<bool>>(), std::vector<bool>{ false, true, true });
            CHECK_EQ((a > 2).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
            CHECK_EQ((2 > a).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ((a >= 2).get<std::vector<bool>>(), std::vector<bool>{ false, true, true });
            CHECK_EQ((2 >= a).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
            CHECK_EQ((a == 2).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ((2 == a).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ((a != 2).get<std::vector<bool>>(), std::vector<bool>{ true, false, true });
            CHECK_EQ((2 != a).get<std::vector<bool>>(), std::vector<bool>{ true, false, true });
            CHECK_EQ(equal(a, std::vector<int32_t>{ 1, 0, 3 }).get<std::vector<bool>>(),
                     std::vector<bool>{ true, false, true });
        }

        SUBCASE("A double scalar compares a float32 array in float32, as in NumPy")
        {
            Array a(std::vector<float>{ 0.1f }, Dtype::Float32(), device);
            CHECK_EQ((a == 0.1).get<std::vector<bool>>(), std::vector<bool>{ true });
            CHECK_EQ((a == 0.1f).get<std::vector<bool>>(), std::vector<bool>{ true });
            // A 0-D Array is typed, as NumPy's np.float64(0.1) is, so it still compares in float64.
            CHECK_EQ((a == Array(0.1, Dtype::Float64(), device)).get<std::vector<bool>>(), std::vector<bool>{ false });
        }

        SUBCASE("Column against row: both operands are broadcast")
        {
            Array column(std::vector<std::vector<int32_t>>{ { 1 }, { 2 }, { 3 } }, Dtype::Int32(), device);
            Array row(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            Array result = column < row;
            CHECK_EQ(result.shape(), Shape({ 3, 3 }));
            CHECK_EQ(
                result.get<std::vector<std::vector<bool>>>(),
                std::vector<std::vector<bool>>{ { false, true, true }, { false, false, true }, { false, false, false } });
        }

        SUBCASE("Every comparison with NaN is false, except not-equal")
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            Array a(std::vector<float>{ nan, nan, 1.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ nan, 1.f, nan }, Dtype::Float32(), device);
            CHECK_EQ(less(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(lessEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(greater(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(greaterEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(equal(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ(notEqual(a, b).get<std::vector<bool>>(), std::vector<bool>{ true, true, true });
        }

        SUBCASE("Operands of different dtypes compare in their promoted dtype")
        {
            Array integers(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            Array floats(std::vector<double>{ 1.5, 2.0, 2.5 }, Dtype::Float64(), device);
            CHECK_EQ((integers < floats).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ((integers == floats).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
        }

        SUBCASE("Boolean operands compare false before true")
        {
            Array a(std::vector<bool>{ true, false, true }, Dtype::Bool(), device);
            Array b(std::vector<bool>{ false, true, true }, Dtype::Bool(), device);
            CHECK_EQ((a < b).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ((a == b).get<std::vector<bool>>(), std::vector<bool>{ false, false, true });
        }

        SUBCASE("Float16 operands are compared rather than rejected")
        {
            Array a(std::vector<float>{ 0.5f, 1.0f, 2.0f }, Dtype::Float16(), device);
            Array b(std::vector<float>{ 1.0f, 1.0f, 1.0f }, Dtype::Float16(), device);
            CHECK_EQ((a < b).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ((a == b).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            // An 8-bit integer promotes with float16 to float16, which is compared in float32 too.
            Array narrow(std::vector<int32_t>{ 1, 1, 1 }, Dtype::Int8(), device);
            CHECK_EQ((a < narrow).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
        }

        SUBCASE("Scalar operands compare exactly against uint64, as in NumPy")
        {
            Array u(std::vector<uint64_t>{ 0, 5, std::numeric_limits<uint64_t>::max() }, Dtype::UInt64(), device);
            CHECK_EQ((u < -1).get<std::vector<bool>>(), std::vector<bool>{ false, false, false });
            CHECK_EQ((-1 < u).get<std::vector<bool>>(), std::vector<bool>{ true, true, true });
            CHECK_EQ((u == 5).get<std::vector<bool>>(), std::vector<bool>{ false, true, false });
            CHECK_EQ((u != -1).get<std::vector<bool>>(), std::vector<bool>{ true, true, true });
        }

        SUBCASE("Signed and unsigned 64-bit integers compare exactly, as in NumPy")
        {
            // float64, the promoted dtype of the pair, cannot tell 2^53 + 1 from 2^53, or 2^64 - 1 from 2^64 - 2.
            constexpr int64_t twoTo53 = int64_t{ 1 } << 53;
            Array s(std::vector<int64_t>{ -1, twoTo53 + 1, twoTo53, std::numeric_limits<int64_t>::max() },
                    Dtype::Int64(), device);
            Array u(std::vector<uint64_t>{ std::numeric_limits<uint64_t>::max(), static_cast<uint64_t>(twoTo53),
                                           static_cast<uint64_t>(twoTo53),
                                           static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + 1 },
                    Dtype::UInt64(), device);
            Array result = s < u;
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, false, false, true });
            CHECK_EQ((s <= u).get<std::vector<bool>>(), std::vector<bool>{ true, false, true, true });
            CHECK_EQ((s > u).get<std::vector<bool>>(), std::vector<bool>{ false, true, false, false });
            CHECK_EQ((s >= u).get<std::vector<bool>>(), std::vector<bool>{ false, true, true, false });
            CHECK_EQ((s == u).get<std::vector<bool>>(), std::vector<bool>{ false, false, true, false });
            CHECK_EQ((s != u).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, true });
            // The same comparisons with the unsigned operand on the left.
            CHECK_EQ((u < s).get<std::vector<bool>>(), std::vector<bool>{ false, true, false, false });
            CHECK_EQ((u <= s).get<std::vector<bool>>(), std::vector<bool>{ false, true, true, false });
            CHECK_EQ((u > s).get<std::vector<bool>>(), std::vector<bool>{ true, false, false, true });
            CHECK_EQ((u >= s).get<std::vector<bool>>(), std::vector<bool>{ true, false, true, true });
            CHECK_EQ((u == s).get<std::vector<bool>>(), std::vector<bool>{ false, false, true, false });
            CHECK_EQ((u != s).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, true });
        }

        SUBCASE("A narrow signed operand broadcasts against uint64")
        {
            Array s(std::vector<std::vector<int32_t>>{ { -1 }, { 5 } }, Dtype::Int8(), device);
            Array u(std::vector<uint64_t>{ 0, 5, 10 }, Dtype::UInt64(), device);
            Array result = s >= u;
            CHECK_EQ(result.shape(), Shape({ 2, 3 }));
            CHECK_EQ(result.get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { false, false, false }, { true, true, false } });
        }

        SUBCASE("Zero-sized dimension")
        {
            Array a = zeros(Shape({ 0, 3 }), Dtype::Float32(), device);
            Array result = a < 1.f;
            CHECK_EQ(result.shape(), Shape({ 0, 3 }));
            CHECK_EQ(result.dtype(), Dtype::Bool());
        }

        SUBCASE("Incompatible shapes")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            CHECK_THROWS_AS(less(a, b), std::invalid_argument);
            Array s(std::vector<int64_t>{ 1, 2, 3 }, Dtype::Int64(), device);
            Array u(std::vector<uint64_t>{ 1, 2 }, Dtype::UInt64(), device);
            CHECK_THROWS_AS(less(s, u), std::invalid_argument);
        }

        SUBCASE("Operands on different devices")
        {
            if (device == Device::Cuda())
            {
                Array a(std::vector<float>{ 1.f }, Dtype::Float32(), device);
                Array b(std::vector<float>{ 1.f }, Dtype::Float32(), Device::Cpu());
                CHECK_THROWS_AS(equal(a, b), std::invalid_argument);
                Array s(std::vector<int64_t>{ 1 }, Dtype::Int64(), device);
                Array u(std::vector<uint64_t>{ 1 }, Dtype::UInt64(), Device::Cpu());
                CHECK_THROWS_AS(equal(s, u), std::invalid_argument);
            }
        }

        SUBCASE("Operands are left unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            Array b(std::vector<float>{ 2.f, 1.f }, Dtype::Float32(), device);
            static_cast<void>(a < b);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
            CHECK_EQ(b.get<std::vector<float>>(), std::vector<float>{ 2.f, 1.f });
        }
    }

    TEST_CASE("Logical operations")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a(std::vector<bool>{ true, true, false, false }, Dtype::Bool(), device);
        Array b(std::vector<bool>{ true, false, true, false }, Dtype::Bool(), device);

        SUBCASE("Truth tables")
        {
            Array result = logicalAnd(a, b);
            CHECK_EQ(result.shape(), Shape(4));
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<std::vector<bool>>(), std::vector<bool>{ true, false, false, false });
            CHECK_EQ(logicalOr(a, b).get<std::vector<bool>>(), std::vector<bool>{ true, true, true, false });
            CHECK_EQ(logicalXor(a, b).get<std::vector<bool>>(), std::vector<bool>{ false, true, true, false });
        }

        SUBCASE("Operators")
        {
            CHECK_EQ((a && b).get<std::vector<bool>>(), std::vector<bool>{ true, false, false, false });
            CHECK_EQ((a || b).get<std::vector<bool>>(), std::vector<bool>{ true, true, true, false });
        }

        SUBCASE("Scalar operands on either side")
        {
            CHECK_EQ(logicalAnd(a, true).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, false });
            CHECK_EQ(logicalOr(false, a).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, false });
            CHECK_EQ(logicalXor(a, true).get<std::vector<bool>>(), std::vector<bool>{ false, false, true, true });
            CHECK_EQ(logicalXor(true, a).get<std::vector<bool>>(), std::vector<bool>{ false, false, true, true });
            CHECK_EQ((a && false).get<std::vector<bool>>(), std::vector<bool>{ false, false, false, false });
            CHECK_EQ((true && a).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, false });
            CHECK_EQ((a || true).get<std::vector<bool>>(), std::vector<bool>{ true, true, true, true });
            CHECK_EQ((false || a).get<std::vector<bool>>(), std::vector<bool>{ true, true, false, false });
        }

        SUBCASE("Vector operands")
        {
            CHECK_EQ(logicalAnd(a, std::vector<int32_t>{ 1, 0, 1, 0 }).get<std::vector<bool>>(),
                     std::vector<bool>{ true, false, false, false });
            CHECK_EQ(logicalOr(std::vector<bool>{ false, false, false, true }, a).get<std::vector<bool>>(),
                     std::vector<bool>{ true, true, false, true });
        }

        SUBCASE("Non-zero is true for any dtype, including NaN, as in NumPy")
        {
            const double nan = std::numeric_limits<double>::quiet_NaN();
            auto dtype = GENERATE(Dtype::Float64(), Dtype::Float32(), Dtype::Float16());
            Array floats(std::vector<double>{ nan, 0.0, -2.0, 0.0 }, dtype, device);
            Array integers(std::vector<int32_t>{ 1, 1, 0, 0 }, Dtype::UInt8(), device);
            CHECK_EQ(
                logicalAnd(floats, integers).get<std::vector<bool>>(), std::vector<bool>{ true, false, false, false });
            CHECK_EQ(logicalOr(floats, integers).get<std::vector<bool>>(), std::vector<bool>{ true, true, true, false });
            CHECK_EQ(
                logicalXor(floats, integers).get<std::vector<bool>>(), std::vector<bool>{ false, true, true, false });
        }

        SUBCASE("Column against row: both operands are broadcast")
        {
            Array column(std::vector<std::vector<bool>>{ { true }, { false } }, Dtype::Bool(), device);
            Array row(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            Array result = column || row;
            CHECK_EQ(result.shape(), Shape({ 2, 2 }));
            CHECK_EQ(result.get<std::vector<std::vector<bool>>>(),
                     std::vector<std::vector<bool>>{ { true, true }, { true, false } });
        }

        SUBCASE("Incompatible shapes")
        {
            Array c(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_THROWS_AS(logicalAnd(a, c), std::invalid_argument);
        }

        SUBCASE("Zero-sized dimension")
        {
            Array rows = zeros(Shape({ 0, 4 }), Dtype::Bool(), device);
            Array result = logicalXor(rows, a);
            CHECK_EQ(result.shape(), Shape({ 0, 4 }));
            CHECK_EQ(result.dtype(), Dtype::Bool());
        }

        SUBCASE("Operands on different devices")
        {
            if (device == Device::Cuda())
            {
                Array cpu(std::vector<bool>{ true, true, false, false }, Dtype::Bool(), Device::Cpu());
                CHECK_THROWS_AS(logicalAnd(a, cpu), std::invalid_argument);
                CHECK_THROWS_AS(logicalOr(cpu, a), std::invalid_argument);
                CHECK_THROWS_AS(logicalXor(a, cpu), std::invalid_argument);
            }
        }

        SUBCASE("Combined with comparisons and reductions")
        {
            Array values(std::vector<float>{ -1.f, 0.5f, 2.f }, Dtype::Float32(), device);
            CHECK_EQ(all((values >= -1.f) && (values <= 2.f)).item<bool>(), true);
            CHECK_EQ(any((values < 0.f) || (values > 1.f)).item<bool>(), true);
            CHECK_EQ(all(isFinite(values) && !(values == 0.f)).item<bool>(), true);
        }
    }

    TEST_CASE("Predicate element counts spanning several CUDA blocks")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // 1000 elements exceeds the kernels' 256-thread block, exercising a multi-block launch.
        constexpr size_t count = 1000;
        std::vector<float> values(count);
        for (size_t i = 0; i < count; ++i)
        {
            values[i] = static_cast<float>(i);
        }
        Array a(values, Dtype::Float32(), device);

        auto below = (a < 500.f).get<std::vector<bool>>();
        REQUIRE_EQ(below.size(), count);
        CHECK_EQ(std::count(below.begin(), below.end(), true), 500);
        CHECK(below.front());
        CHECK_FALSE(below.back());

        auto band = ((a >= 100.f) && (a < 200.f)).get<std::vector<bool>>();
        CHECK_EQ(std::count(band.begin(), band.end(), true), 100);

        auto finite = isFinite(a).get<std::vector<bool>>();
        CHECK_EQ(std::count(finite.begin(), finite.end(), true), static_cast<std::ptrdiff_t>(count));
    }

    TEST_CASE("all()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Boolean operand")
        {
            Array allTrue(std::vector<bool>{ true, true, true }, Dtype::Bool(), device);
            Array result = all(allTrue);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.item<bool>(), true);

            Array oneFalse(std::vector<bool>{ true, false, true }, Dtype::Bool(), device);
            CHECK_EQ(all(oneFalse).item<bool>(), false);
        }

        SUBCASE("Non-zero is true for any dtype, as in NumPy")
        {
            Array integers(std::vector<int32_t>{ 1, -2, 3 }, Dtype::Int32(), device);
            CHECK_EQ(all(integers).item<bool>(), true);
            CHECK_EQ(all(Array(std::vector<int32_t>{ 1, 0, 3 }, Dtype::Int32(), device)).item<bool>(), false);

            // -0.0 is zero, hence false.
            Array floats(std::vector<float>{ 0.5f, -0.f }, Dtype::Float32(), device);
            CHECK_EQ(all(floats).item<bool>(), false);
        }

        SUBCASE("NaN is true, as in NumPy")
        {
            Array a(std::vector<float>{ std::nanf(""), 1.f }, Dtype::Float32(), device);
            CHECK_EQ(all(a).item<bool>(), true);
        }

        SUBCASE("The whole array is reduced, regardless of rank")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 0 } }, Dtype::Int32(), device);
            Array result = all(a);
            CHECK_EQ(result.shape(), Shape());
            CHECK_EQ(result.item<bool>(), false);
        }

        SUBCASE("0-D operand")
        {
            CHECK_EQ(all(Array(0.f, Dtype::Float32(), device)).item<bool>(), false);
            CHECK_EQ(all(Array(2.f, Dtype::Float32(), device)).item<bool>(), true);
        }

        SUBCASE("An empty array is true, as in NumPy")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_EQ(all(a).item<bool>(), true);
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            all(a);
            CHECK_EQ(a.get<std::vector<bool>>(), std::vector<bool>{ true, false });
        }
    }

    TEST_CASE("any()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Boolean operand")
        {
            Array oneTrue(std::vector<bool>{ false, true, false }, Dtype::Bool(), device);
            Array result = any(oneTrue);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.dtype(), Dtype::Bool());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.item<bool>(), true);

            Array allFalse(std::vector<bool>{ false, false }, Dtype::Bool(), device);
            CHECK_EQ(any(allFalse).item<bool>(), false);
        }

        SUBCASE("Non-zero is true for any dtype, as in NumPy")
        {
            Array integers(std::vector<int32_t>{ 0, 0, -3 }, Dtype::Int32(), device);
            CHECK_EQ(any(integers).item<bool>(), true);
            CHECK_EQ(any(Array(std::vector<int32_t>{ 0, 0 }, Dtype::Int32(), device)).item<bool>(), false);

            // -0.0 is zero, hence false.
            Array floats(std::vector<float>{ 0.f, -0.f }, Dtype::Float32(), device);
            CHECK_EQ(any(floats).item<bool>(), false);
        }

        SUBCASE("NaN is true, as in NumPy")
        {
            Array a(std::vector<float>{ 0.f, std::nanf("") }, Dtype::Float32(), device);
            CHECK_EQ(any(a).item<bool>(), true);
        }

        SUBCASE("The whole array is reduced, regardless of rank")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 0, 0 }, { 0, 4 } }, Dtype::Int32(), device);
            Array result = any(a);
            CHECK_EQ(result.shape(), Shape());
            CHECK_EQ(result.item<bool>(), true);
        }

        SUBCASE("0-D operand")
        {
            CHECK_EQ(any(Array(0.f, Dtype::Float32(), device)).item<bool>(), false);
            CHECK_EQ(any(Array(2.f, Dtype::Float32(), device)).item<bool>(), true);
        }

        SUBCASE("An empty array is false, as in NumPy")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_EQ(any(a).item<bool>(), false);
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            any(a);
            CHECK_EQ(a.get<std::vector<bool>>(), std::vector<bool>{ true, false });
        }
    }

    TEST_CASE("sum()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Float operand keeps its dtype")
        {
            Array a(std::vector<float>{ 1.5f, 2.f, -0.5f }, Dtype::Float32(), device);
            Array result = sum(a);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.item<float>(), 3.f);

            CHECK_EQ(sum(Array(std::vector<double>{ 0.25, 0.75 }, Dtype::Float64(), device)).dtype(), Dtype::Float64());
        }

        SUBCASE("Narrow integers accumulate in int64, as in NumPy")
        {
            // 100 + 100 overflows int8, so the widened accumulator is what keeps the sum exact.
            Array a(std::vector<int8_t>{ 100, 100 }, Dtype::Int8(), device);
            Array result = sum(a);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.item<int64_t>(), 200);
        }

        SUBCASE("Unsigned integers accumulate in uint64, as in NumPy")
        {
            Array a(std::vector<uint8_t>{ 200, 200 }, Dtype::UInt8(), device);
            Array result = sum(a);
            CHECK_EQ(result.dtype(), Dtype::UInt64());
            CHECK_EQ(result.item<uint64_t>(), 400);
        }

        SUBCASE("Booleans accumulate in int64, counting the true elements, as in NumPy")
        {
            Array a(std::vector<bool>{ true, false, true }, Dtype::Bool(), device);
            Array result = sum(a);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.item<int64_t>(), 2);
        }

        SUBCASE("The whole array is reduced, regardless of rank")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int32(), device);
            Array result = sum(a);
            CHECK_EQ(result.shape(), Shape());
            CHECK_EQ(result.item<int64_t>(), 10);
        }

        SUBCASE("An empty array sums to 0, as in NumPy")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_EQ(sum(a).item<float>(), 0.f);
        }

        SUBCASE("0-D operand")
        {
            CHECK_EQ(sum(Array(2.5f, Dtype::Float32(), device)).item<float>(), 2.5f);
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            sum(a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
        }
    }

    TEST_CASE("prod()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Float operand keeps its dtype")
        {
            Array a(std::vector<float>{ 2.f, 2.5f, -2.f }, Dtype::Float32(), device);
            Array result = prod(a);
            CHECK_EQ(result.ndim(), 0);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.item<float>(), -10.f);
        }

        SUBCASE("Narrow integers accumulate in int64, as in NumPy")
        {
            // 20 * 20 overflows int8, so the widened accumulator is what keeps the product exact.
            Array a(std::vector<int8_t>{ 20, 20 }, Dtype::Int8(), device);
            Array result = prod(a);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.item<int64_t>(), 400);
        }

        SUBCASE("Unsigned integers accumulate in uint64, as in NumPy")
        {
            Array a(std::vector<uint8_t>{ 20, 20 }, Dtype::UInt8(), device);
            Array result = prod(a);
            CHECK_EQ(result.dtype(), Dtype::UInt64());
            CHECK_EQ(result.item<uint64_t>(), 400);
        }

        SUBCASE("Booleans accumulate in int64, as in NumPy")
        {
            CHECK_EQ(prod(Array(std::vector<bool>{ true, true }, Dtype::Bool(), device)).item<int64_t>(), 1);
            CHECK_EQ(prod(Array(std::vector<bool>{ true, false }, Dtype::Bool(), device)).item<int64_t>(), 0);
        }

        SUBCASE("Float64 operand keeps its dtype")
        {
            Array a(std::vector<double>{ 0.5, 4.0 }, Dtype::Float64(), device);
            CHECK_EQ(prod(a).dtype(), Dtype::Float64());
            CHECK_EQ(prod(a).item<double>(), 2.0);
        }

        SUBCASE("The whole array is reduced, regardless of rank")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int32(), device);
            CHECK_EQ(prod(a).item<int64_t>(), 24);
        }

        SUBCASE("An empty array has a product of 1, as in NumPy")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_EQ(prod(a).item<float>(), 1.f);
        }

        SUBCASE("0-D operand")
        {
            CHECK_EQ(prod(Array(2.5f, Dtype::Float32(), device)).item<float>(), 2.5f);
        }
    }

    TEST_CASE("amin() and amax()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Operand dtype is preserved")
        {
            Array a(std::vector<float>{ 2.f, -1.5f, 3.f }, Dtype::Float32(), device);
            Array minimum = amin(a);
            CHECK_EQ(minimum.ndim(), 0);
            CHECK_EQ(minimum.dtype(), Dtype::Float32());
            CHECK_EQ(minimum.device(), device);
            CHECK_EQ(minimum.item<float>(), -1.5f);

            Array maximum = amax(a);
            CHECK_EQ(maximum.dtype(), Dtype::Float32());
            CHECK_EQ(maximum.item<float>(), 3.f);
        }

        SUBCASE("Narrow integers keep their dtype, unlike sum()")
        {
            Array a(std::vector<int8_t>{ 100, -5, 7 }, Dtype::Int8(), device);
            CHECK_EQ(amin(a).dtype(), Dtype::Int8());
            CHECK_EQ(amin(a).item<int8_t>(), -5);
            CHECK_EQ(amax(a).item<int8_t>(), 100);
        }

        SUBCASE("Boolean operand")
        {
            Array mixed(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_EQ(amin(mixed).dtype(), Dtype::Bool());
            CHECK_EQ(amin(mixed).item<bool>(), false);
            CHECK_EQ(amax(mixed).item<bool>(), true);

            Array allTrue(std::vector<bool>{ true, true }, Dtype::Bool(), device);
            CHECK_EQ(amin(allTrue).item<bool>(), true);
        }

        SUBCASE("The whole array is reduced, regardless of rank")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 4, 9 }, { -2, 7 } }, Dtype::Int32(), device);
            CHECK_EQ(amin(a).shape(), Shape());
            CHECK_EQ(amin(a).item<int32_t>(), -2);
            CHECK_EQ(amax(a).item<int32_t>(), 9);
        }

        SUBCASE("0-D operand")
        {
            Array a(2.5f, Dtype::Float32(), device);
            CHECK_EQ(amin(a).item<float>(), 2.5f);
            CHECK_EQ(amax(a).item<float>(), 2.5f);
        }

        SUBCASE("Float64 operand keeps its dtype")
        {
            Array a(std::vector<double>{ 2.5, -1.25 }, Dtype::Float64(), device);
            CHECK_EQ(amin(a).dtype(), Dtype::Float64());
            CHECK_EQ(amin(a).item<double>(), -1.25);
            CHECK_EQ(amax(a).item<double>(), 2.5);
        }

        SUBCASE("NaN propagates, as in NumPy")
        {
            // Every comparison against NaN is false, so a plain comparison fold would skip it
            // unless it happened to seed the accumulator. Place it last to catch exactly that.
            Array trailing(std::vector<float>{ 1.f, 2.f, std::nanf("") }, Dtype::Float32(), device);
            CHECK_UNARY(std::isnan(amin(trailing).item<float>()));
            CHECK_UNARY(std::isnan(amax(trailing).item<float>()));

            Array leading(std::vector<float>{ std::nanf(""), 1.f, 2.f }, Dtype::Float32(), device);
            CHECK_UNARY(std::isnan(amin(leading).item<float>()));
            CHECK_UNARY(std::isnan(amax(leading).item<float>()));

            Array doubles(std::vector<double>{ 1.0, std::nan("") }, Dtype::Float64(), device);
            CHECK_UNARY(std::isnan(amin(doubles).item<double>()));
            CHECK_UNARY(std::isnan(amax(doubles).item<double>()));
        }

        SUBCASE("An empty array is rejected, as in NumPy")
        {
            Array a(std::vector<float>{}, Dtype::Float32(), device);
            CHECK_THROWS_AS(amin(a), std::invalid_argument);
            CHECK_THROWS_AS(amax(a), std::invalid_argument);
        }

        SUBCASE("Operand is left unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            amin(a);
            amax(a);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
        }
    }

    TEST_CASE("Reductions over element counts exceeding the CUDA block width")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // The reduction kernel always launches a single block, so 1000 elements against its 256
        // threads makes each thread fold several elements before the block-wide reduction.
        constexpr size_t count = 1000;
        std::vector<int32_t> values(count, 1);
        CHECK_EQ(all(Array(values, Dtype::Int32(), device)).item<bool>(), true);

        // A single false element anywhere flips all() and is the only true one for any().
        for (size_t index : { size_t(0), count / 2, count - 1 })
        {
            std::vector<int32_t> zeroValues(count, 0);
            zeroValues[index] = 1;
            Array a(zeroValues, Dtype::Int32(), device);
            CHECK_EQ(all(a).item<bool>(), false);
            CHECK_EQ(any(a).item<bool>(), true);
        }

        CHECK_EQ(any(Array(std::vector<int32_t>(count, 0), Dtype::Int32(), device)).item<bool>(), false);

        // 0 + 1 + ... + 999, which the widened accumulator holds exactly.
        std::vector<int32_t> range(count);
        for (size_t i = 0; i < count; ++i)
        {
            range[i] = static_cast<int32_t>(i);
        }
        Array a(range, Dtype::Int32(), device);
        CHECK_EQ(sum(a).item<int64_t>(), static_cast<int64_t>(count) * (static_cast<int64_t>(count) - 1) / 2);
        CHECK_EQ(amin(a).item<int32_t>(), 0);
        CHECK_EQ(amax(a).item<int32_t>(), static_cast<int32_t>(count) - 1);

        // An extremum at the very end is the case a partial block-wide fold would miss.
        std::vector<int32_t> oneValues(count, 1);
        oneValues.back() = 42;
        CHECK_EQ(amax(Array(oneValues, Dtype::Int32(), device)).item<int32_t>(), 42);
        CHECK_EQ(prod(Array(oneValues, Dtype::Int32(), device)).item<int64_t>(), 42);

        // A NaN past the kernel's 256-thread block width only propagates if the per-thread fold and
        // the block-wide tree reduction both carry it through, rather than a thread whose share
        // happens to avoid it masking the result.
        std::vector<float> floats(count, 1.f);
        floats[count - 1] = std::nanf("");
        Array withTrailingNaN(floats, Dtype::Float32(), device);
        CHECK_UNARY(std::isnan(amin(withTrailingNaN).item<float>()));
        CHECK_UNARY(std::isnan(amax(withTrailingNaN).item<float>()));
    }

    TEST_CASE("Reductions along axes")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // { { 1, 2, 3 }, { 4, 5, 6 } }
        Array matrix(std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }, Dtype::Int32(), device);

        SUBCASE("A single axis is removed from the shape")
        {
            Array columns = sum(matrix, { 0 });
            CHECK_EQ(columns.shape(), Shape(3));
            CHECK_EQ(columns.dtype(), Dtype::Int64());
            CHECK_EQ(columns.device(), device);
            CHECK_EQ(columns.get<std::vector<int64_t>>(), std::vector<int64_t>{ 5, 7, 9 });

            Array rows = sum(matrix, { 1 });
            CHECK_EQ(rows.shape(), Shape(2));
            CHECK_EQ(rows.get<std::vector<int64_t>>(), std::vector<int64_t>{ 6, 15 });
        }

        SUBCASE("A negative axis counts from the last axis")
        {
            CHECK_EQ(sum(matrix, { -1 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 6, 15 });
            CHECK_EQ(sum(matrix, { -2 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 5, 7, 9 });
        }

        SUBCASE("The axis argument takes a bare integer, a braced list, or a list built at run time")
        {
            const std::vector<int64_t> rowSums{ 6, 15 };
            CHECK_EQ(sum(matrix, 1).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, -1).get<std::vector<int64_t>>(), rowSums);
            const int intAxis = 1;
            CHECK_EQ(sum(matrix, intAxis).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, { intAxis }).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, 1, true).shape(), Shape({ 2, 1 }));

            CHECK_EQ(sum(matrix, { 0, 1 }).shape(), Shape());
            CHECK_EQ(sum(matrix, { 0, 1 }, true).shape(), Shape({ 1, 1 }));
            const std::vector<int64_t> runtimeAxes{ 0, 1 };
            CHECK_EQ(sum(matrix, runtimeAxes).item<int64_t>(), 21);
            const std::optional<std::vector<int64_t>> optionalAxes = std::vector<int64_t>{ 1 };
            CHECK_EQ(sum(matrix, optionalAxes).get<std::vector<int64_t>>(), rowSums);
            const std::optional<std::vector<int64_t>> noAxes;
            CHECK_EQ(sum(matrix, noAxes).shape(), Shape());

            // An unsigned count, as returned by size(), needs no cast, alone or in a list.
            const size_t lastAxis = matrix.ndim() - 1;
            CHECK_EQ(sum(matrix, lastAxis).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, { lastAxis }).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, { lastAxis, 0 }).item<int64_t>(), 21);
            CHECK_EQ(sum(matrix, std::vector<size_t>{ lastAxis }).get<std::vector<int64_t>>(), rowSums);
            CHECK_EQ(sum(matrix, std::vector<int>{ 0, -1 }).item<int64_t>(), 21);
        }

        SUBCASE("Several axes, not necessarily adjacent or trailing")
        {
            // cube[i][j][k] = 100 * i + 10 * j + k, of shape { 2, 3, 4 }.
            std::vector<std::vector<std::vector<int32_t>>> values(
                2, std::vector<std::vector<int32_t>>(3, std::vector<int32_t>(4)));
            for (int32_t i = 0; i < 2; ++i)
            {
                for (int32_t j = 0; j < 3; ++j)
                {
                    for (int32_t k = 0; k < 4; ++k)
                    {
                        values[i][j][k] = 100 * i + 10 * j + k;
                    }
                }
            }
            Array cube(values, Dtype::Int32(), device);

            // Over i and k: 4 * (0 + 100) + 2 * 4 * 10 * j + 2 * (0 + 1 + 2 + 3) = 412 + 80 * j.
            Array outer = sum(cube, { 0, 2 });
            CHECK_EQ(outer.shape(), Shape(3));
            CHECK_EQ(outer.get<std::vector<int64_t>>(), std::vector<int64_t>{ 412, 492, 572 });
            // The order of the listed axes does not matter.
            CHECK_EQ(sum(cube, { 2, 0 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 412, 492, 572 });

            Array leading = amax(cube, { 0, 1 });
            CHECK_EQ(leading.shape(), Shape(4));
            CHECK_EQ(leading.dtype(), Dtype::Int32());
            CHECK_EQ(leading.get<std::vector<int32_t>>(), std::vector<int32_t>{ 120, 121, 122, 123 });

            Array middle = amin(cube, { 1 });
            CHECK_EQ(middle.shape(), Shape({ 2, 4 }));
            CHECK_EQ(middle.get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 0, 1, 2, 3 }, { 100, 101, 102, 103 } });

            CHECK_EQ(sum(cube, { 0, 1, 2 }).shape(), Shape());
            CHECK_EQ(sum(cube, { 0, 1, 2 }).item<int64_t>(), sum(cube).item<int64_t>());
        }

        SUBCASE("keepdims leaves each reduced axis with length 1")
        {
            Array rows = sum(matrix, { 1 }, true);
            CHECK_EQ(rows.shape(), Shape({ 2, 1 }));
            CHECK_EQ(rows.get<std::vector<std::vector<int64_t>>>(), std::vector<std::vector<int64_t>>{ { 6 }, { 15 } });

            CHECK_EQ(sum(matrix, std::nullopt, true).shape(), Shape({ 1, 1 }));
            CHECK_EQ(sum(matrix, std::nullopt, true).get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 21 } });

            // The kept axes broadcast the result back against the operand.
            Array centered = matrix - amin(matrix, { 0 }, true);
            CHECK_EQ(centered.get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 0, 0, 0 }, { 3, 3, 3 } });
        }

        SUBCASE("std::nullopt reduces every axis and an empty list none, as axis=None and axis=() in NumPy")
        {
            CHECK_EQ(sum(matrix, std::nullopt).shape(), Shape());
            CHECK_EQ(sum(matrix, std::nullopt).item<int64_t>(), 21);
            // Empty braces default-construct Axes, so they mean std::nullopt too.
            CHECK_EQ(sum(matrix, {}).item<int64_t>(), 21);

            Array unreduced = sum(matrix, std::vector<int64_t>{});
            CHECK_EQ(unreduced.shape(), matrix.shape());
            // The result dtype still widens.
            CHECK_EQ(unreduced.dtype(), Dtype::Int64());
            CHECK_EQ(unreduced.get<std::vector<std::vector<int64_t>>>(),
                     std::vector<std::vector<int64_t>>{ { 1, 2, 3 }, { 4, 5, 6 } });
            CHECK_EQ(all(matrix, std::vector<int64_t>{}).dtype(), Dtype::Bool());
        }

        SUBCASE("all() and any() per row")
        {
            Array flags(std::vector<std::vector<bool>>{ { true, true }, { true, false }, { false, false } },
                        Dtype::Bool(), device);
            CHECK_EQ(all(flags, { 1 }).get<std::vector<bool>>(), std::vector<bool>{ true, false, false });
            CHECK_EQ(any(flags, { 1 }).get<std::vector<bool>>(), std::vector<bool>{ true, true, false });
            CHECK_EQ(all(flags, { 0 }).get<std::vector<bool>>(), std::vector<bool>{ false, false });
            CHECK_EQ(any(flags, { 0 }, true).shape(), Shape({ 1, 2 }));
        }

        SUBCASE("prod() along an axis")
        {
            CHECK_EQ(prod(matrix, { 1 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 6, 120 });
            CHECK_EQ(prod(matrix, { 0 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 4, 10, 18 });
        }

        SUBCASE("NaN propagates only into the results that read it")
        {
            const float nan = std::nanf("");
            Array a(std::vector<std::vector<float>>{ { 1.f, nan }, { 3.f, 2.f } }, Dtype::Float32(), device);
            std::vector<float> minima = amin(a, { 1 }).get<std::vector<float>>();
            CHECK_UNARY(std::isnan(minima[0]));
            CHECK_EQ(minima[1], 2.f);
            std::vector<float> maxima = amax(a, { 0 }).get<std::vector<float>>();
            CHECK_EQ(maxima[0], 3.f);
            CHECK_UNARY(std::isnan(maxima[1]));
        }

        SUBCASE("A strided view is reduced along its own axes")
        {
            Array transposed = transpose(matrix);
            CHECK_EQ(sum(transposed, { 0 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 6, 15 });
            CHECK_EQ(sum(transposed, { 1 }).get<std::vector<int64_t>>(), std::vector<int64_t>{ 5, 7, 9 });
        }

        SUBCASE("Zero-sized axes, as in NumPy")
        {
            Array noColumns = zeros(Shape({ 2, 0 }), Dtype::Float32(), device);
            // An empty row reduces to the identity.
            CHECK_EQ(sum(noColumns, { 1 }).get<std::vector<float>>(), std::vector<float>{ 0.f, 0.f });
            CHECK_EQ(prod(noColumns, { 1 }).get<std::vector<float>>(), std::vector<float>{ 1.f, 1.f });
            CHECK_EQ(all(noColumns, { 1 }).get<std::vector<bool>>(), std::vector<bool>{ true, true });
            CHECK_EQ(any(noColumns, { 1 }).get<std::vector<bool>>(), std::vector<bool>{ false, false });
            // An empty row has no extremum.
            CHECK_THROWS_AS(amin(noColumns, { 1 }), std::invalid_argument);
            CHECK_THROWS_AS(amax(noColumns, { 1 }), std::invalid_argument);
            // Reducing a non-empty axis leaves no rows to reduce, which needs no identity.
            CHECK_EQ(amin(noColumns, { 0 }).shape(), Shape(0));
            CHECK_EQ(sum(noColumns, { 0 }).shape(), Shape(0));
            // NumPy rejects the extremum of an empty row even when there are no rows.
            CHECK_THROWS_AS(amax(zeros(Shape({ 0, 0 }), Dtype::Float32(), device), 1), std::invalid_argument);
        }

        SUBCASE("A 0-D operand has no axis to reduce")
        {
            Array scalar(2.5f, Dtype::Float32(), device);
            CHECK_EQ(sum(scalar, std::vector<int64_t>{}).item<float>(), 2.5f);
            CHECK_EQ(sum(scalar, std::nullopt, true).shape(), Shape());
            CHECK_THROWS_AS(sum(scalar, { 0 }), std::invalid_argument);
        }

        SUBCASE("Invalid axes are rejected")
        {
            CHECK_THROWS_AS(sum(matrix, { 2 }), std::invalid_argument);
            CHECK_THROWS_AS(sum(matrix, { -3 }), std::invalid_argument);
            CHECK_THROWS_AS(all(matrix, { 0, 0 }), std::invalid_argument);
            // -1 and 1 name the same axis of a 2-D array.
            CHECK_THROWS_AS(amin(matrix, { 1, -1 }), std::invalid_argument);
        }

        SUBCASE("float16 is rejected; cast it to float32 first")
        {
            Array halves(std::vector<float>{ 1.f, 2.f }, Dtype::Float16(), device);
            CHECK_THROWS_AS(all(halves, { 0 }), std::invalid_argument);
            CHECK_THROWS_AS(any(halves), std::invalid_argument);
            CHECK_THROWS_AS(sum(halves, { 0 }), std::invalid_argument);
            CHECK_THROWS_AS(prod(halves), std::invalid_argument);
            CHECK_THROWS_AS(amin(halves, { 0 }), std::invalid_argument);
            CHECK_THROWS_AS(amax(halves), std::invalid_argument);
        }
    }

    TEST_CASE("Reductions along axes over many rows and long rows")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // Row lengths around the CUDA kernel's switch from one thread per row to one block per row,
        // and well past the block width; and a row count past the kernel's grid limit, so that both
        // paths loop over more rows than they launch threads or blocks for.
        for (const auto& [rowCount, rowLength] : std::vector<std::pair<size_t, size_t>>{
                 { 300, 1 }, { 300, 32 }, { 300, 33 }, { 5, 1000 }, { 70000, 2 }, { 70000, 40 } })
        {
            CAPTURE(rowCount);
            CAPTURE(rowLength);
            // values[r][c] = r + c, so each row's sum, minimum, and maximum are known in closed form.
            std::vector<int32_t> flat(rowCount * rowLength);
            for (size_t r = 0; r < rowCount; ++r)
            {
                for (size_t c = 0; c < rowLength; ++c)
                {
                    flat[r * rowLength + c] = static_cast<int32_t>(r + c);
                }
            }
            Array a = Array(flat, Dtype::Int32(), device)
                          .reshape({ static_cast<int64_t>(rowCount), static_cast<int64_t>(rowLength) });

            const std::vector<int64_t> sums = sum(a, { 1 }).get<std::vector<int64_t>>();
            const std::vector<int32_t> minima = amin(a, { 1 }).get<std::vector<int32_t>>();
            const std::vector<int32_t> maxima = amax(a, { 1 }).get<std::vector<int32_t>>();
            const std::vector<bool> anyNonZero = any(a, { 1 }).get<std::vector<bool>>();
            REQUIRE_EQ(sums.size(), rowCount);
            bool allMatch = true;
            for (size_t r = 0; r < rowCount; ++r)
            {
                const auto n = static_cast<int64_t>(rowLength);
                const int64_t expectedSum = static_cast<int64_t>(r) * n + n * (n - 1) / 2;
                allMatch = allMatch && sums[r] == expectedSum && minima[r] == static_cast<int32_t>(r) &&
                           maxima[r] == static_cast<int32_t>(r + rowLength - 1) && anyNonZero[r] == (r + rowLength > 1);
            }
            CHECK_UNARY(allMatch);
        }

        // Reducing the leading axis of a tall matrix, which moves the reduced axis last first.
        constexpr size_t count = 1000;
        std::vector<std::vector<float>> points(count, std::vector<float>{ 1.f, 2.f, 3.f });
        points[count - 1] = { 4.f, -2.f, 0.f };
        Array tall(points, Dtype::Float32(), device);
        CHECK_EQ(sum(tall, { 0 }).get<std::vector<float>>(), std::vector<float>{ 999.f + 4.f, 1998.f - 2.f, 2997.f });
        CHECK_EQ(amax(tall, { 0 }).get<std::vector<float>>(), std::vector<float>{ 4.f, 2.f, 3.f });
        CHECK_EQ(amin(tall, { 0 }).get<std::vector<float>>(), std::vector<float>{ 1.f, -2.f, 0.f });
    }

    TEST_CASE("mean()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Float operand keeps its dtype")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 6.f } }, Dtype::Float32(), device);
            Array whole = mean(a);
            CHECK_EQ(whole.shape(), Shape());
            CHECK_EQ(whole.dtype(), Dtype::Float32());
            CHECK_EQ(whole.device(), device);
            CHECK_EQ(whole.item<float>(), 3.f);

            CHECK_EQ(mean(a, { 0 }).get<std::vector<float>>(), std::vector<float>{ 2.f, 4.f });
            CHECK_EQ(mean(a, { 1 }).get<std::vector<float>>(), std::vector<float>{ 1.5f, 4.5f });
            CHECK_EQ(mean(Array(std::vector<double>{ 0.5, 1.0 }, Dtype::Float64(), device)).dtype(), Dtype::Float64());
        }

        SUBCASE("Integer and boolean operands compute in float64, as in NumPy")
        {
            Array integers(std::vector<int8_t>{ 100, 101 }, Dtype::Int8(), device);
            CHECK_EQ(mean(integers).dtype(), Dtype::Float64());
            CHECK_EQ(mean(integers).item<double>(), 100.5);

            Array flags(std::vector<bool>{ true, false, false, false }, Dtype::Bool(), device);
            CHECK_EQ(mean(flags).item<double>(), 0.25);
        }

        SUBCASE("keepdims centers the operand on its column means")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 10.f }, { 3.f, 20.f } }, Dtype::Float32(), device);
            Array means = mean(a, { 0 }, true);
            CHECK_EQ(means.shape(), Shape({ 1, 2 }));
            CHECK_EQ((a - means).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { -1.f, -5.f }, { 1.f, 5.f } });
        }

        SUBCASE("An empty reduction is NaN, as in NumPy")
        {
            CHECK_UNARY(std::isnan(mean(Array(std::vector<float>{}, Dtype::Float32(), device)).item<float>()));
            Array noColumns = zeros(Shape({ 2, 0 }), Dtype::Float32(), device);
            for (float value : mean(noColumns, { 1 }).get<std::vector<float>>())
            {
                CHECK_UNARY(std::isnan(value));
            }
        }

        SUBCASE("Invalid axes and float16 are rejected")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            CHECK_THROWS_AS(mean(a, { 1 }), std::invalid_argument);
            CHECK_THROWS_AS(mean(a, { 0, 0 }), std::invalid_argument);
            CHECK_THROWS_AS(mean(Array(std::vector<float>{ 1.f }, Dtype::Float16(), device)), std::invalid_argument);
        }
    }

    TEST_CASE("norm()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array vectors(std::vector<std::vector<float>>{ { 3.f, 4.f }, { 6.f, -8.f } }, Dtype::Float32(), device);

        SUBCASE("The length of each vector along the last axis")
        {
            Array lengths = norm(vectors, { -1 });
            CHECK_EQ(lengths.shape(), Shape(2));
            CHECK_EQ(lengths.dtype(), Dtype::Float32());
            CHECK_EQ(lengths.device(), device);
            CHECK_EQ(lengths.get<std::vector<float>>(), std::vector<float>{ 5.f, 10.f });
        }

        SUBCASE("The whole array by default: the Frobenius norm of a matrix")
        {
            Array whole = norm(vectors);
            CHECK_EQ(whole.shape(), Shape());
            CHECK_EQ(whole.item<float>(), doctest::Approx(std::sqrt(125.f)));
        }

        SUBCASE("keepdims normalizes each vector to unit length")
        {
            Array lengths = norm(vectors, { 1 }, true);
            CHECK_EQ(lengths.shape(), Shape({ 2, 1 }));
            CHECK_EQ((vectors / lengths).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 0.6f, 0.8f }, { 0.6f, -0.8f } });
        }

        SUBCASE("Integer operands compute in float64, as in NumPy")
        {
            Array integers(std::vector<int32_t>{ 3, -4 }, Dtype::Int32(), device);
            CHECK_EQ(norm(integers).dtype(), Dtype::Float64());
            CHECK_EQ(norm(integers).item<double>(), 5.0);
            // Squaring in the operand's own dtype would overflow int8.
            CHECK_EQ(norm(Array(std::vector<int8_t>{ 100 }, Dtype::Int8(), device)).item<double>(), 100.0);
        }

        SUBCASE("An empty reduction is 0")
        {
            CHECK_EQ(norm(Array(std::vector<float>{}, Dtype::Float32(), device)).item<float>(), 0.f);
        }

        SUBCASE("Invalid axes and float16 are rejected")
        {
            CHECK_THROWS_AS(norm(vectors, { 2 }), std::invalid_argument);
            CHECK_THROWS_AS(norm(Array(std::vector<float>{ 1.f }, Dtype::Float16(), device)), std::invalid_argument);
        }
    }

    TEST_CASE("Operands on different devices")
    {
        SKIP_IF_CUDA_UNAVAILABLE(Device::Cuda());

        Array cpuArray(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), Device::Cpu());
        Array cudaArray(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), Device::Cuda());
        CHECK_THROWS_AS(add(cpuArray, cudaArray), std::invalid_argument);
        CHECK_THROWS_AS(divide(cudaArray, cpuArray), std::invalid_argument);
    }

    TEST_CASE("empty()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Shape, dtype, and device are as requested")
        {
            // The contents are deliberately unspecified, so only the metadata is asserted.
            Array a = empty(Shape({ 2, 3 }), Dtype::Int32(), device);
            CHECK_EQ(a.shape(), Shape({ 2, 3 }));
            CHECK_EQ(a.ndim(), 2);
            CHECK_EQ(a.size(), 6);
            CHECK_EQ(a.nbytes(), 24);
            CHECK_EQ(a.dtype(), Dtype::Int32());
            CHECK_EQ(a.device(), device);
        }

        SUBCASE("The dtype defaults to float64, as in NumPy")
        {
            CHECK_EQ(empty(Shape(3)).dtype(), Dtype::Float64());
            CHECK_EQ(empty(Shape(3)).device(), Device::Cpu());
        }

        SUBCASE("A 0-D shape holds exactly one element")
        {
            Array a = empty(Shape(), Dtype::Float32(), device);
            CHECK_EQ(a.ndim(), 0);
            CHECK_EQ(a.size(), 1);
        }

        SUBCASE("A zero-sized shape allocates nothing but still has a usable pointer")
        {
            Array a = empty(Shape({ 0, 4 }), Dtype::Float32(), device);
            CHECK_EQ(a.shape(), Shape({ 0, 4 }));
            CHECK_EQ(a.size(), 0);
            CHECK_EQ(a.nbytes(), 0);
            // cuMemAlloc() rejects a zero size; empty() allocates a byte so data() stays valid.
            CHECK_NE(a.data(), nullptr);
        }

        SUBCASE("Each call returns an independent buffer")
        {
            Array a = empty(Shape(4), Dtype::Float32(), device);
            Array b = empty(Shape(4), Dtype::Float32(), device);
            CHECK_NE(a.data(), b.data());
        }

        SUBCASE("The result is writable through set()")
        {
            Array a = empty(Shape(3), Dtype::Float32(), device);
            a.set(std::vector<float>{ 1.f, 2.f, 3.f });
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 3.f });
        }

        SUBCASE("A negative dimension is rejected")
        {
            CHECK_THROWS_AS(empty(Shape({ -1, 2 }), Dtype::Float32(), device), std::invalid_argument);
            CHECK_THROWS_AS(zeros(Shape({ -1, 2 }), Dtype::Float32(), device), std::invalid_argument);
            CHECK_THROWS_AS(ones(Shape({ -1, 2 }), Dtype::Float32(), device), std::invalid_argument);
        }
    }

    TEST_CASE("zeros()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Every element is zero")
        {
            Array a = zeros(Shape({ 2, 3 }), Dtype::Float32(), device);
            CHECK_EQ(a.shape(), Shape({ 2, 3 }));
            CHECK_EQ(a.dtype(), Dtype::Float32());
            CHECK_EQ(a.device(), device);
            CHECK_EQ(a.flatten().get<std::vector<float>>(), std::vector<float>(6, 0.f));
        }

        SUBCASE("The dtype defaults to float64, as in NumPy")
        {
            CHECK_EQ(zeros(Shape(3)).dtype(), Dtype::Float64());
        }

        SUBCASE("Every dtype zeroes correctly")
        {
            CHECK_EQ(zeros(Shape(4), Dtype::Bool(), device).get<std::vector<bool>>(), std::vector<bool>(4, false));
            CHECK_EQ(zeros(Shape(4), Dtype::Int8(), device).get<std::vector<int8_t>>(), std::vector<int8_t>(4, 0));
            CHECK_EQ(zeros(Shape(4), Dtype::Int64(), device).get<std::vector<int64_t>>(), std::vector<int64_t>(4, 0));
            CHECK_EQ(zeros(Shape(4), Dtype::UInt32(), device).get<std::vector<uint32_t>>(), std::vector<uint32_t>(4, 0));
            CHECK_EQ(zeros(Shape(4), Dtype::Float64(), device).get<std::vector<double>>(), std::vector<double>(4, 0.0));
        }

        SUBCASE("A 0-D shape holds a single zero")
        {
            Array a = zeros(Shape(), Dtype::Float32(), device);
            CHECK_EQ(a.ndim(), 0);
            CHECK_EQ(a.item<float>(), 0.f);
        }

        SUBCASE("A zero-sized shape is empty but well formed")
        {
            Array a = zeros(Shape({ 0, 4 }), Dtype::Float32(), device);
            CHECK_EQ(a.shape(), Shape({ 0, 4 }));
            CHECK_EQ(a.size(), 0);
        }

        SUBCASE("Element counts spanning several CUDA blocks")
        {
            constexpr size_t count = 1000;
            Array a = zeros(Shape(static_cast<int64_t>(count)), Dtype::Int32(), device);
            CHECK_EQ(a.get<std::vector<int32_t>>(), std::vector<int32_t>(count, 0));
        }
    }

    TEST_CASE("ones()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Every element is one")
        {
            Array a = ones(Shape({ 2, 3 }), Dtype::Float32(), device);
            CHECK_EQ(a.shape(), Shape({ 2, 3 }));
            CHECK_EQ(a.dtype(), Dtype::Float32());
            CHECK_EQ(a.device(), device);
            CHECK_EQ(a.flatten().get<std::vector<float>>(), std::vector<float>(6, 1.f));
        }

        SUBCASE("The dtype defaults to float64, as in NumPy")
        {
            CHECK_EQ(ones(Shape(3)).dtype(), Dtype::Float64());
        }

        SUBCASE("Every dtype yields its own representation of one")
        {
            // A memset cannot produce these: float 1.0f is not a repeated byte pattern.
            CHECK_EQ(ones(Shape(4), Dtype::Bool(), device).get<std::vector<bool>>(), std::vector<bool>(4, true));
            CHECK_EQ(ones(Shape(4), Dtype::Int8(), device).get<std::vector<int8_t>>(), std::vector<int8_t>(4, 1));
            CHECK_EQ(ones(Shape(4), Dtype::Int64(), device).get<std::vector<int64_t>>(), std::vector<int64_t>(4, 1));
            CHECK_EQ(ones(Shape(4), Dtype::UInt32(), device).get<std::vector<uint32_t>>(), std::vector<uint32_t>(4, 1));
            CHECK_EQ(ones(Shape(4), Dtype::Float64(), device).get<std::vector<double>>(), std::vector<double>(4, 1.0));
        }

        SUBCASE("A 0-D shape holds a single one")
        {
            Array a = ones(Shape(), Dtype::Float32(), device);
            CHECK_EQ(a.ndim(), 0);
            CHECK_EQ(a.item<float>(), 1.f);
        }

        SUBCASE("A zero-sized shape is empty but well formed")
        {
            Array a = ones(Shape({ 0, 4 }), Dtype::Float32(), device);
            CHECK_EQ(a.shape(), Shape({ 0, 4 }));
            CHECK_EQ(a.size(), 0);
        }

        SUBCASE("Element counts spanning several CUDA blocks")
        {
            constexpr size_t count = 1000;
            Array a = ones(Shape(static_cast<int64_t>(count)), Dtype::Int32(), device);
            CHECK_EQ(a.get<std::vector<int32_t>>(), std::vector<int32_t>(count, 1));
        }

        SUBCASE("Results are independent of each other")
        {
            Array a = ones(Shape(3), Dtype::Float32(), device);
            Array b = ones(Shape(3), Dtype::Float32(), device);
            a.set(0.f);
            CHECK_EQ(b.get<std::vector<float>>(), std::vector<float>{ 1.f, 1.f, 1.f });
        }
    }

    TEST_CASE("transpose()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("2-D reverses the axes")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            Array result = transpose(a);
            CHECK_EQ(result.shape(), Shape({ 3, 2 }));
            CHECK_EQ(result.strides(), std::vector<int64_t>{ 1, 3 });
            CHECK_EQ(result.buffer().get(), a.buffer().get());
            CHECK_FALSE(result.isContiguous());
            CHECK_EQ(result.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 1.f, 4.f }, { 2.f, 5.f }, { 3.f, 6.f } });
        }

        SUBCASE("3-D with an explicit permutation")
        {
            // Shape (2, 3, 4) holding 0..23 in row-major order.
            std::vector<float> values(24);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<float>(i);
            }
            Array a = Array(values, Dtype::Float32(), device).reshape(Shape({ 2, 3, 4 }));

            // (2, 3, 4) -> (4, 2, 3): destination[i][j][k] == source[j][k][i].
            Array result = transpose(a, { 2, 0, 1 });
            CHECK_EQ(result.shape(), Shape({ 4, 2, 3 }));

            std::vector<float> expected(24);
            for (size_t i = 0; i < 4; ++i)
            {
                for (size_t j = 0; j < 2; ++j)
                {
                    for (size_t k = 0; k < 3; ++k)
                    {
                        expected[(i * 2 + j) * 3 + k] = static_cast<float>((j * 3 + k) * 4 + i);
                    }
                }
            }
            CHECK_EQ(result.flatten().get<std::vector<float>>(), expected);
        }

        SUBCASE("Omitting the axes reverses them, matching the explicit permutation")
        {
            std::vector<float> values(24);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<float>(i);
            }
            Array a = Array(values, Dtype::Float32(), device).reshape(Shape({ 2, 3, 4 }));

            Array implicitAxes = transpose(a);
            Array explicitAxes = transpose(a, std::vector<int64_t>{ 2, 1, 0 });
            CHECK_EQ(implicitAxes.shape(), Shape({ 4, 3, 2 }));
            CHECK_EQ(implicitAxes.shape(), explicitAxes.shape());
            CHECK_EQ(implicitAxes.flatten().get<std::vector<float>>(), explicitAxes.flatten().get<std::vector<float>>());

            // destination[i][j][k] == source[k][j][i], element-wise rather than by shape alone.
            std::vector<float> expected(24);
            for (size_t i = 0; i < 4; ++i)
            {
                for (size_t j = 0; j < 3; ++j)
                {
                    for (size_t k = 0; k < 2; ++k)
                    {
                        expected[(i * 3 + j) * 2 + k] = static_cast<float>((k * 3 + j) * 4 + i);
                    }
                }
            }
            CHECK_EQ(implicitAxes.flatten().get<std::vector<float>>(), expected);
        }

        SUBCASE("The axes argument takes a braced list, a vector, or a bare integer for a 1-D operand")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }, Dtype::Int32(), device);
            const std::vector<std::vector<int32_t>> transposed{ { 1, 4 }, { 2, 5 }, { 3, 6 } };
            CHECK_EQ(transpose(a, { 1, 0 }).get<std::vector<std::vector<int32_t>>>(), transposed);
            const std::vector<int64_t> runtimeAxes{ 1, 0 };
            CHECK_EQ(transpose(a, runtimeAxes).get<std::vector<std::vector<int32_t>>>(), transposed);
            const size_t lastAxis = a.ndim() - 1;
            CHECK_EQ(transpose(a, { lastAxis, 0 }).get<std::vector<std::vector<int32_t>>>(), transposed);
            CHECK_EQ(transpose(a, { 0, 1 }).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } });
            CHECK_EQ(transpose(a, {}).shape(), Shape({ 3, 2 }));

            Array vector(std::vector<int32_t>{ 1, 2, 3 }, Dtype::Int32(), device);
            CHECK_EQ(transpose(vector, 0).get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 2, 3 });
            CHECK_EQ(transpose(vector, -1).shape(), Shape(3));
        }

        SUBCASE("Negative axes count from the last dimension")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }, Dtype::Int32(), device);
            CHECK_EQ(transpose(a, { -1, -2 }).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 1, 4 }, { 2, 5 }, { 3, 6 } });
        }

        SUBCASE("Transposing twice restores the original")
        {
            Array a =
                Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f }, Dtype::Float32(), device).reshape(Shape({ 2, 3 }));
            CHECK_EQ(transpose(transpose(a)).flatten().get<std::vector<float>>(),
                     std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f });
        }

        SUBCASE("0-D and 1-D operands are unchanged")
        {
            Array scalar(42.f, Dtype::Float32(), device);
            Array transposedScalar = transpose(scalar);
            CHECK_EQ(transposedScalar.ndim(), 0);
            CHECK_EQ(transposedScalar.item<float>(), 42.f);

            Array vector(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array transposedVector = transpose(vector);
            CHECK_EQ(transposedVector.shape(), Shape(3));
            CHECK_EQ(transposedVector.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 3.f });
        }

        SUBCASE("dtype and device are preserved")
        {
            Array a(std::vector<std::vector<int64_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int64(), device);
            Array result = transpose(a);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.device(), device);
        }

        SUBCASE("The result is a mutable view of the operand")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            Array result = transpose(a);
            result.set(0.f);
            CHECK_EQ(a.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 0.f, 0.f }, { 0.f, 0.f } });
        }

        SUBCASE("Gathers from a sliced operand, honoring its buffer offset")
        {
            Array a = Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f, 7.f, 8.f }, Dtype::Float32(), device)
                          .reshape(Shape({ 2, 2, 2 }));
            // The second (2, 2) slice: {{5, 6}, {7, 8}}.
            Array slice = a.at(1);
            CHECK_EQ(transpose(slice).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 5.f, 7.f }, { 6.f, 8.f } });
        }

        SUBCASE("Strided views feed arithmetic, reductions, and gathers")
        {
            Array a(std::vector<std::vector<int32_t>>{ { 1, 2, 3 }, { 4, 5, 6 } }, Dtype::Int32(), device);
            Array view = transpose(a);

            CHECK_EQ(add(view, int32_t{ 10 }).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 11, 14 }, { 12, 15 }, { 13, 16 } });
            CHECK_EQ(negative(view).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { -1, -4 }, { -2, -5 }, { -3, -6 } });
            CHECK_EQ(sum(view).item<int64_t>(), 21);
            CHECK_EQ(take(view, { 1 }, 0).get<std::vector<std::vector<int32_t>>>(),
                     std::vector<std::vector<int32_t>>{ { 2, 5 } });
        }

        SUBCASE("An axis of size zero is preserved")
        {
            Array a = Array(std::vector<float>{}, Dtype::Float32(), device).reshape(Shape({ 0, 3 }));
            Array result = transpose(a);
            CHECK_EQ(result.shape(), Shape({ 3, 0 }));
            CHECK_EQ(result.size(), 0);
        }

        SUBCASE("Invalid permutations throw")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            CHECK_THROWS_AS(transpose(a, { 0 }), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, 0), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, { 0, 1, 2 }), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, { 0, 2 }), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, { 0, -3 }), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, { 1, 1 }), std::invalid_argument);
            CHECK_THROWS_AS(transpose(a, std::vector<int64_t>{ -1, 1 }), std::invalid_argument);
        }

        SUBCASE("Element counts spanning several CUDA blocks")
        {
            constexpr size_t rows = 37;
            constexpr size_t columns = 29; // 1073 elements: several 256-thread blocks, with a partial one.
            std::vector<int32_t> values(rows * columns);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<int32_t>(i);
            }
            Array a = Array(values, Dtype::Int32(), device)
                          .reshape(Shape({ static_cast<int64_t>(rows), static_cast<int64_t>(columns) }));
            Array result = transpose(a);
            CHECK_EQ(result.shape(), Shape({ static_cast<int64_t>(columns), static_cast<int64_t>(rows) }));

            std::vector<int32_t> expected(rows * columns);
            for (size_t column = 0; column < columns; ++column)
            {
                for (size_t row = 0; row < rows; ++row)
                {
                    expected[column * rows + row] = static_cast<int32_t>(row * columns + column);
                }
            }
            CHECK_EQ(result.flatten().get<std::vector<int32_t>>(), expected);
        }
    }

    TEST_CASE("take()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Along axis 0")
        {
            Array a(
                std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f }, { 5.f, 6.f } }, Dtype::Float32(), device);
            Array result = take(a, { 2, 0 }, 0);
            CHECK_EQ(result.shape(), Shape({ 2, 2 }));
            CHECK_EQ(result.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 5.f, 6.f }, { 1.f, 2.f } });
        }

        SUBCASE("Along the last axis")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            CHECK_EQ(take(a, { 2, 1 }, 1).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 3.f, 2.f }, { 6.f, 5.f } });
        }

        SUBCASE("Along a middle axis")
        {
            // Shape (2, 3, 2) holding 0..11 in row-major order.
            std::vector<float> values(12);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<float>(i);
            }
            Array a = Array(values, Dtype::Float32(), device).reshape(Shape({ 2, 3, 2 }));
            Array result = take(a, { 2, 0 }, 1);
            CHECK_EQ(result.shape(), Shape({ 2, 2, 2 }));
            // Rows 2 and 0 of each (3, 2) block: {4, 5, 0, 1} then {10, 11, 6, 7}.
            CHECK_EQ(result.flatten().get<std::vector<float>>(),
                     std::vector<float>{ 4.f, 5.f, 0.f, 1.f, 10.f, 11.f, 6.f, 7.f });
        }

        SUBCASE("Negative axis counts from the last dimension")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            CHECK_EQ(take(a, { 0, 2 }, -1).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 1.f, 3.f }, { 4.f, 6.f } });
        }

        SUBCASE("Negative indices count from the end of the axis")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f, 4.f }, Dtype::Float32(), device);
            CHECK_EQ(take(a, { -1, -4 }, 0).get<std::vector<float>>(), std::vector<float>{ 4.f, 1.f });
        }

        SUBCASE("Omitting the axis operates on the flattened array")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } }, Dtype::Float32(), device);
            Array result = take(a, { 5, 0, -2 });
            CHECK_EQ(result.shape(), Shape(3));
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 6.f, 1.f, 5.f });

            // A 0-D operand flattens to a single element, as in NumPy.
            Array scalar(7.f, Dtype::Float32(), device);
            CHECK_EQ(take(scalar, { 0, 0 }).get<std::vector<float>>(), std::vector<float>{ 7.f, 7.f });
        }

        SUBCASE("Repeated indices duplicate elements")
        {
            Array a(std::vector<float>{ 1.f, 2.f }, Dtype::Float32(), device);
            CHECK_EQ(take(a, { 1, 1, 0, 1 }, 0).get<std::vector<float>>(), std::vector<float>{ 2.f, 2.f, 1.f, 2.f });
        }

        SUBCASE("Empty indices produce a zero-sized axis")
        {
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            Array result = take(a, {}, 0);
            CHECK_EQ(result.shape(), Shape({ 0, 2 }));
            CHECK_EQ(result.size(), 0);
        }

        SUBCASE("dtype and device are preserved")
        {
            Array a(std::vector<std::vector<int64_t>>{ { 1, 2 }, { 3, 4 } }, Dtype::Int64(), device);
            Array result = take(a, { 1, 0 }, 0);
            CHECK_EQ(result.dtype(), Dtype::Int64());
            CHECK_EQ(result.device(), device);
        }

        SUBCASE("The result is an independent copy and the operand is unchanged")
        {
            Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            Array result = take(a, { 0, 1, 2 }, 0);
            result.set(0.f);
            CHECK_EQ(a.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 3.f });
        }

        SUBCASE("Gathers from a sliced operand, honoring its buffer offset")
        {
            Array a =
                Array(std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f }, Dtype::Float32(), device).reshape(Shape({ 3, 2 }));
            Array slice = a.at(2); // {5, 6}
            CHECK_EQ(take(slice, { 1, 0 }, 0).get<std::vector<float>>(), std::vector<float>{ 6.f, 5.f });
        }

        SUBCASE("An out-of-range axis throws invalid_argument, an out-of-range index out_of_range")
        {
            // NumPy draws the same distinction: an AxisError is a ValueError, while an
            // out-of-range index is an IndexError.
            Array a(std::vector<std::vector<float>>{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            CHECK_THROWS_AS(take(a, { 0 }, 2), std::invalid_argument);
            CHECK_THROWS_AS(take(a, { 0 }, -3), std::invalid_argument);
            CHECK_THROWS_AS(take(a, { 2 }, 0), std::out_of_range);
            CHECK_THROWS_AS(take(a, { -3 }, 0), std::out_of_range);

            // An axis of size zero has no index in range at all.
            Array empty = Array(std::vector<float>{}, Dtype::Float32(), device).reshape(Shape({ 0, 2 }));
            CHECK_THROWS_AS(take(empty, { 0 }, 0), std::out_of_range);
        }

        SUBCASE("A 0-D operand behaves as 1-D of size one, as in NumPy")
        {
            Array scalar(7.f, Dtype::Float32(), device);

            // np.take(np.array(7.0), [0], axis=0) is array([7.0]) rather than an error.
            CHECK_EQ(take(scalar, { 0 }, 0).get<std::vector<float>>(), std::vector<float>{ 7.f });
            CHECK_EQ(take(scalar, { 0, 0 }, -1).get<std::vector<float>>(), std::vector<float>{ 7.f, 7.f });

            // Only an axis beyond that single dimension is out of range.
            CHECK_THROWS_AS(take(scalar, { 0 }, 1), std::invalid_argument);
            CHECK_THROWS_AS(take(scalar, { 0 }, -2), std::invalid_argument);
            CHECK_THROWS_AS(take(scalar, { 1 }, 0), std::out_of_range);
        }

        SUBCASE("Quaternion component reordering")
        {
            // (N, 4) quaternions laid out as w, x, y, z.
            Array wxyz(std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f, 4.f }, { 5.f, 6.f, 7.f, 8.f } },
                       Dtype::Float32(), device);

            Array xyzw = take(wxyz, { 1, 2, 3, 0 }, 1);
            CHECK_EQ(xyzw.shape(), Shape({ 2, 4 }));
            CHECK_EQ(xyzw.get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 2.f, 3.f, 4.f, 1.f }, { 6.f, 7.f, 8.f, 5.f } });

            // Round trip back to w, x, y, z.
            CHECK_EQ(take(xyzw, { 3, 0, 1, 2 }, 1).get<std::vector<std::vector<float>>>(),
                     std::vector<std::vector<float>>{ { 1.f, 2.f, 3.f, 4.f }, { 5.f, 6.f, 7.f, 8.f } });
        }

        SUBCASE("Index lists on both sides of the CUDA inline-argument threshold")
        {
            // takeFunction() passes short index lists as a by-value kernel argument and falls back to a
            // device scratch buffer past kMaxInlineIndices (64), so both paths need exercising.
            constexpr int64_t axisSize = 70;
            std::vector<float> values(axisSize);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<float>(i);
            }
            Array a(values, Dtype::Float32(), device);

            // Reversed indices, so a path that silently ignored them would not match.
            for (size_t indexCount : { size_t{ 63 }, size_t{ 64 }, size_t{ 65 }, size_t{ 70 } })
            {
                std::vector<int64_t> indices(indexCount);
                std::vector<float> expected(indexCount);
                for (size_t i = 0; i < indexCount; ++i)
                {
                    indices[i] = static_cast<int64_t>(indexCount - 1 - i);
                    expected[i] = static_cast<float>(indexCount - 1 - i);
                }
                CAPTURE(indexCount);
                CHECK_EQ(take(a, indices, 0).get<std::vector<float>>(), expected);
            }
        }

        SUBCASE("A middle axis spanning several CUDA blocks")
        {
            // The last-axis case below leaves `inner` at 1, which hides the kernel's
            // `linear % inner` / `remaining / indexCount` split. Shape (7, 5, 31) gathers 3 of the
            // 5 middle rows with inner = 31, for 651 destination elements across several blocks.
            constexpr size_t outer = 7;
            constexpr size_t axisSize = 5;
            constexpr size_t inner = 31;
            std::vector<int32_t> values(outer * axisSize * inner);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<int32_t>(i);
            }
            Array a = Array(values, Dtype::Int32(), device)
                          .reshape(Shape({ static_cast<int64_t>(outer), static_cast<int64_t>(axisSize),
                                           static_cast<int64_t>(inner) }));

            const std::vector<int64_t> order{ 4, 0, 2 };
            Array result = take(a, order, 1);
            CHECK_EQ(result.shape(), Shape({ static_cast<int64_t>(outer), static_cast<int64_t>(order.size()),
                                             static_cast<int64_t>(inner) }));

            std::vector<int32_t> expected(outer * order.size() * inner);
            for (size_t outerIndex = 0; outerIndex < outer; ++outerIndex)
            {
                for (size_t position = 0; position < order.size(); ++position)
                {
                    for (size_t innerIndex = 0; innerIndex < inner; ++innerIndex)
                    {
                        expected[(outerIndex * order.size() + position) * inner + innerIndex] = static_cast<int32_t>(
                            (outerIndex * axisSize + static_cast<size_t>(order[position])) * inner + innerIndex);
                    }
                }
            }
            CHECK_EQ(result.flatten().get<std::vector<int32_t>>(), expected);
        }

        SUBCASE("Element counts spanning several CUDA blocks")
        {
            constexpr size_t rows = 401; // 1604 elements: several 256-thread blocks, with a partial one.
            std::vector<float> values(rows * 4);
            for (size_t i = 0; i < values.size(); ++i)
            {
                values[i] = static_cast<float>(i);
            }
            const Shape quaternions({ static_cast<int64_t>(rows), int64_t{ 4 } });
            Array wxyz = Array(values, Dtype::Float32(), device).reshape(quaternions);
            Array xyzw = take(wxyz, { 1, 2, 3, 0 }, 1);
            CHECK_EQ(xyzw.shape(), quaternions);

            std::vector<float> expected(rows * 4);
            constexpr size_t order[4] = { 1, 2, 3, 0 };
            for (size_t row = 0; row < rows; ++row)
            {
                for (size_t component = 0; component < 4; ++component)
                {
                    expected[row * 4 + component] = static_cast<float>(row * 4 + order[component]);
                }
            }
            CHECK_EQ(xyzw.flatten().get<std::vector<float>>(), expected);
        }
    }

    TEST_CASE("CUDA indexed copy reuses mappings for fresh data and preserves unselected entries")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const details::CudaIndexedCopy copy({ 2, 0, 2 }, { 1, 3, 0 }, { 0.5f, -2.f, 1.f }, 3, 5, device);
        Array target(std::vector<float>(5, -99.f), Dtype::Float32(), device);
        const Array first(std::vector<float>{ 2.f, 4.f, 6.f }, Dtype::Float32(), device);
        copy.copy(first, target);
        CHECK_EQ(target.get<std::vector<float>>(), std::vector<float>{ 6.f, 3.f, -99.f, -4.f, -99.f });

        const Array second(std::vector<float>{ 1.f, 9.f, 8.f }, Dtype::Float32(), device);
        copy.copy(second, target);
        CHECK_EQ(target.get<std::vector<float>>(), std::vector<float>{ 8.f, 4.f, -99.f, -2.f, -99.f });

        CHECK_THROWS_WITH_AS(copy.copy(first.toDevice(Device::Cpu()), target),
                             "CUDA indexed copy source must be on the planned CUDA device", std::invalid_argument);
        Array sourceSizedTarget = first.copy();
        CHECK_THROWS_WITH_AS(copy.copy(first, sourceSizedTarget),
                             "CUDA indexed copy destination must have the planned element count", std::invalid_argument);
        const details::CudaIndexedCopy overlapping({ 0 }, { 1 }, { 1.f }, 3, 3, device);
        Array same = first.copy();
        CHECK_THROWS_WITH_AS(
            overlapping.copy(same, same), "CUDA indexed copy operands must not share storage", std::invalid_argument);
        Array readOnlyTarget = target.asReadOnly();
        CHECK_THROWS_WITH_AS(
            copy.copy(first, readOnlyTarget), "CUDA indexed copy destination must be writeable", std::invalid_argument);
        // The kernel reads float32 elements at consecutive addresses, so another type or a strided view is refused.
        const Array doubles(std::vector<double>{ 2., 4., 6. }, Dtype::Float64(), device);
        CHECK_THROWS_WITH_AS(
            copy.copy(doubles, target), "CUDA indexed copy source must be compact float32", std::invalid_argument);
        const Array matrix(
            std::vector<std::vector<float>>{ { 2.f, 0.f }, { 4.f, 0.f }, { 6.f, 0.f } }, Dtype::Float32(), device);
        const Array column = matrix.at({ slice(), 0 });
        REQUIRE_FALSE(column.isContiguous());
        CHECK_THROWS_WITH_AS(
            copy.copy(column, target), "CUDA indexed copy source must be compact float32", std::invalid_argument);
        // The destination is held to the same layout.
        Array hostTarget = target.toDevice(Device::Cpu());
        CHECK_THROWS_WITH_AS(copy.copy(first, hostTarget),
                             "CUDA indexed copy destination must be on the planned CUDA device", std::invalid_argument);
        Array doubleTarget(std::vector<double>(5, 0.), Dtype::Float64(), device);
        CHECK_THROWS_WITH_AS(copy.copy(first, doubleTarget), "CUDA indexed copy destination must be compact float32",
                             std::invalid_argument);
        Array wideTarget(std::vector<std::vector<float>>(5, { 0.f, 0.f }), Dtype::Float32(), device);
        Array stridedTarget = wideTarget.at({ slice(), 0 });
        CHECK_THROWS_WITH_AS(copy.copy(first, stridedTarget), "CUDA indexed copy destination must be compact float32",
                             std::invalid_argument);
        // Two borrowed arrays over one buffer have no storage in common, only bytes.
        Array buffer(std::vector<float>(5, 0.f), Dtype::Float32(), device);
        int64_t extent = 3;
        DLTensor window{};
        window.data = buffer.data();
        window.device = DLDevice{ kDLCUDA, 0 };
        window.ndim = 1;
        window.dtype = DLDataType{ kDLFloat, 32, 1 };
        window.shape = &extent;
        const Array head = fromDLPackBorrowed(window);
        window.data = static_cast<float*>(buffer.data()) + 2;
        Array tail = fromDLPackBorrowed(window);
        CHECK_THROWS_WITH_AS(
            overlapping.copy(head, tail), "CUDA indexed copy operands must not share storage", std::invalid_argument);
    }

    TEST_CASE("CUDA indexed copy follows the lane count, not the operand sizes")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // Two lanes over larger operands: every other element of the destination keeps its value.
        const details::CudaIndexedCopy partial({ 4, 1 }, { 0, 5 }, { 1.f, 3.f }, 6, 7, device);
        const Array source(std::vector<float>{ 10.f, 11.f, 12.f, 13.f, 14.f, 15.f }, Dtype::Float32(), device);
        Array target(std::vector<float>(7, -99.f), Dtype::Float32(), device);
        const std::vector<float> expected{ 14.f, -99.f, -99.f, -99.f, -99.f, 33.f, -99.f };
        partial.copy(source, target);
        CHECK_EQ(target.get<std::vector<float>>(), expected);

        // A plan without lanes copies nothing.
        const details::CudaIndexedCopy none({}, {}, {}, 6, 7, device);
        none.copy(source, target);
        CHECK_EQ(target.get<std::vector<float>>(), expected);

        // Two empty arrays have no storage to share, so the same holds between them, also when
        // they are borrowed tensors without a data pointer.
        const details::CudaIndexedCopy empty({}, {}, {}, 0, 0, device);
        const Array emptySource(std::vector<float>{}, Dtype::Float32(), device);
        Array emptyTarget(std::vector<float>{}, Dtype::Float32(), device);
        CHECK_NOTHROW(empty.copy(emptySource, emptyTarget));
        int64_t noElements = 0;
        DLTensor borrowed{};
        borrowed.device = { kDLCUDA, 0 };
        borrowed.ndim = 1;
        borrowed.dtype = { kDLFloat, 32, 1 };
        borrowed.shape = &noElements;
        const Array borrowedSource = fromDLPackBorrowed(borrowed);
        Array borrowedTarget = fromDLPackBorrowed(borrowed);
        CHECK_NOTHROW(empty.copy(borrowedSource, borrowedTarget));
    }

    TEST_CASE("CUDA indexed copy rejects invalid mappings before using the device")
    {
        const Device device = Device::Cuda();
        using Copy = details::CudaIndexedCopy;
        CHECK_THROWS_AS(Copy({ 0 }, {}, { 1.f }, 3, 3, device), std::invalid_argument);
        CHECK_THROWS_AS(Copy({ 0 }, { 0 }, {}, 3, 3, device), std::invalid_argument);
        CHECK_THROWS_AS(Copy({ -1 }, { 0 }, { 1.f }, 3, 3, device), std::out_of_range);
        CHECK_THROWS_AS(Copy({ 3 }, { 0 }, { 1.f }, 3, 3, device), std::out_of_range);
        CHECK_THROWS_AS(Copy({ 0 }, { 3 }, { 1.f }, 3, 3, device), std::out_of_range);
        CHECK_THROWS_AS(Copy({ 0, 1 }, { 1, 1 }, { 1.f, 1.f }, 3, 3, device), std::invalid_argument);
        CHECK_THROWS_WITH_AS(
            Copy({}, {}, {}, 0, 0, Device::Cpu()), "CUDA indexed copy requires a CUDA device", std::invalid_argument);
    }


    TEST_CASE("CUDA indexed copy spans blocks and preserves gaps in the destination")
    {
        const Device device = Device::Cuda();
        SKIP_IF_CUDA_UNAVAILABLE(device);

        constexpr size_t lanes = 1025;
        std::vector<int64_t> sourceIndices(lanes);
        std::vector<int64_t> destinationIndices(lanes);
        std::vector<float> values(lanes);
        std::vector<float> expected(lanes * 2, -99.0f);
        for (size_t i = 0; i < lanes; ++i)
        {
            values[i] = static_cast<float>(i);
            sourceIndices[i] = static_cast<int64_t>(i);
            destinationIndices[i] = static_cast<int64_t>(2 * (lanes - i - 1));
            expected[static_cast<size_t>(destinationIndices[i])] = 2.0f * values[i];
        }
        const details::CudaIndexedCopy copy(
            sourceIndices, destinationIndices, std::vector<float>(lanes, 2.0f), lanes, expected.size(), device);
        const Array source(values, Dtype::Float32(), device);
        Array target(std::vector<float>(expected.size(), -99.0f), Dtype::Float32(), device);
        copy.copy(source, target);
        CHECK_EQ(target.get<std::vector<float>>(), expected);
    }

    TEST_CASE("concatenate()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        using Matrix = std::vector<std::vector<float>>;
        Array a(Matrix{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
        Array b(Matrix{ { 5.f, 6.f } }, Dtype::Float32(), device);

        SUBCASE("Along axis 0 by default")
        {
            Array result = concatenate({ a, b });
            CHECK_EQ(result.shape(), Shape({ 3, 2 }));
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<Matrix>(), Matrix{ { 1.f, 2.f }, { 3.f, 4.f }, { 5.f, 6.f } });
        }

        SUBCASE("Along the last axis, given as a negative axis")
        {
            Array c(Matrix{ { 7.f }, { 8.f } }, Dtype::Float32(), device);
            Array result = concatenate({ a, c, a }, -1);
            CHECK_EQ(result.shape(), Shape({ 2, 5 }));
            CHECK_EQ(result.get<Matrix>(), Matrix{ { 1.f, 2.f, 7.f, 1.f, 2.f }, { 3.f, 4.f, 8.f, 3.f, 4.f } });
        }

        SUBCASE("Along a middle axis")
        {
            Array x = Array(std::vector<int32_t>{ 0, 1, 2, 3 }, Dtype::Int32(), device).reshape(Shape({ 2, 1, 2 }));
            Array y =
                Array(std::vector<int32_t>{ 4, 5, 6, 7, 8, 9, 10, 11 }, Dtype::Int32(), device).reshape(Shape({ 2, 2, 2 }));
            Array result = concatenate({ x, y }, 1);
            CHECK_EQ(result.shape(), Shape({ 2, 3, 2 }));
            CHECK_EQ(result.flatten().get<std::vector<int32_t>>(),
                     std::vector<int32_t>{ 0, 1, 4, 5, 6, 7, 2, 3, 8, 9, 10, 11 });
        }

        SUBCASE("Without an axis, the flattened operands are joined")
        {
            Array result = concatenate({ a, b }, std::nullopt);
            CHECK_EQ(result.shape(), Shape(6));
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 3.f, 4.f, 5.f, 6.f });

            // 0-D operands are accepted here, as in NumPy.
            Array scalar(9.f, Dtype::Float32(), device);
            CHECK_EQ(concatenate({ scalar, scalar }, std::nullopt).get<std::vector<float>>(),
                     std::vector<float>{ 9.f, 9.f });
        }

        SUBCASE("Strided operands")
        {
            Array result = concatenate({ transpose(a), a.at({ slice(), slice(1, 2) }) }, 1);
            CHECK_EQ(result.get<Matrix>(), Matrix{ { 1.f, 3.f, 2.f }, { 2.f, 4.f, 4.f } });
        }

        SUBCASE("Dtypes promote as in NumPy")
        {
            Array ints(std::vector<int32_t>{ 1, 2 }, Dtype::Int32(), device);
            Array doubles(std::vector<double>{ 0.5 }, Dtype::Float64(), device);
            Array flags(std::vector<bool>{ true }, Dtype::Bool(), device);
            Array result = concatenate({ flags, ints, doubles });
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<double>>(), std::vector<double>{ 1.0, 1.0, 2.0, 0.5 });

            Array halves(std::vector<float>{ 1.5f }, Dtype::Float16(), device);
            Array mixed = concatenate({ halves, halves });
            CHECK_EQ(mixed.dtype(), Dtype::Float16());
            CHECK_EQ(mixed.get<std::vector<float>>(), std::vector<float>{ 1.5f, 1.5f });

            Array bytes(std::vector<int8_t>{ -3 }, Dtype::Int8(), device);
            Array widened = concatenate({ halves, bytes });
            CHECK_EQ(widened.dtype(), Dtype::Float16());
            CHECK_EQ(widened.get<std::vector<float>>(), std::vector<float>{ 1.5f, -3.f });
            Array singles(std::vector<float>{ 2.5f }, Dtype::Float32(), device);
            CHECK_EQ(concatenate({ halves, singles }).get<std::vector<float>>(), std::vector<float>{ 1.5f, 2.5f });
        }

        SUBCASE("Dtype promotion does not depend on operand order")
        {
            // Pairwise, int16 and uint16 give int32, which with float32 gives float64; NumPy gives float32.
            Array shorts(std::vector<int16_t>{ -1 }, Dtype::Int16(), device);
            Array unsignedShorts(std::vector<uint16_t>{ 2 }, Dtype::UInt16(), device);
            Array singles(std::vector<float>{ 0.5f }, Dtype::Float32(), device);
            CHECK_EQ(concatenate({ shorts, unsignedShorts, singles }).dtype(), Dtype::Float32());
            CHECK_EQ(concatenate({ singles, shorts, unsignedShorts }).dtype(), Dtype::Float32());
            CHECK_EQ(stack({ shorts, unsignedShorts, singles }).dtype(), Dtype::Float32());

            // Likewise uint8 and int8 with float16 give float16.
            Array unsignedBytes(std::vector<uint8_t>{ 1 }, Dtype::UInt8(), device);
            Array bytes(std::vector<int8_t>{ -1 }, Dtype::Int8(), device);
            Array halves(std::vector<float>{ 0.5f }, Dtype::Float16(), device);
            CHECK_EQ(concatenate({ unsignedBytes, bytes, halves }).dtype(), Dtype::Float16());

            // A wide integer still widens the floating-point result: uint64 with float16 gives float64.
            Array longs(std::vector<uint64_t>{ 1 }, Dtype::UInt64(), device);
            CHECK_EQ(concatenate({ bytes, longs, halves }).dtype(), Dtype::Float64());

            // Without a floating-point operand, the integers promote among themselves.
            CHECK_EQ(concatenate({ shorts, unsignedShorts, bytes }).dtype(), Dtype::Int32());
        }

        SUBCASE("Zero-length operands")
        {
            Array none = zeros({ 0, 2 }, Dtype::Float32(), device);
            Array result = concatenate({ none, a, none });
            CHECK_EQ(result.get<Matrix>(), Matrix{ { 1.f, 2.f }, { 3.f, 4.f } });
            CHECK_EQ(concatenate({ none, none }).shape(), Shape({ 0, 2 }));
        }

        SUBCASE("The result is an independent copy")
        {
            Array result = concatenate({ a });
            result.set(0.f);
            CHECK_EQ(a.get<Matrix>(), Matrix{ { 1.f, 2.f }, { 3.f, 4.f } });
        }

        SUBCASE("Invalid operands")
        {
            CHECK_THROWS_AS(concatenate({}), std::invalid_argument);
            CHECK_THROWS_AS(concatenate({ Array(1.f, Dtype::Float32(), device) }), std::invalid_argument);
            CHECK_THROWS_AS(concatenate({ a, a.flatten() }), std::invalid_argument);
            CHECK_THROWS_AS(concatenate({ a, b }, 1), std::invalid_argument);
            CHECK_THROWS_AS(concatenate({ a, b }, 2), std::invalid_argument);
            CHECK_THROWS_AS(concatenate({ a, b }, -3), std::invalid_argument);
            if (device.isCuda())
            {
                CHECK_THROWS_AS(concatenate({ a, a.toDevice(Device::Cpu()) }), std::invalid_argument);
            }
        }
    }

    TEST_CASE("stack()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        using Matrix = std::vector<std::vector<float>>;
        Array a(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
        Array b(std::vector<float>{ 4.f, 5.f, 6.f }, Dtype::Float32(), device);

        SUBCASE("Along a new first axis by default")
        {
            Array result = stack({ a, b });
            CHECK_EQ(result.shape(), Shape({ 2, 3 }));
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.get<Matrix>(), Matrix{ { 1.f, 2.f, 3.f }, { 4.f, 5.f, 6.f } });
        }

        SUBCASE("Along a new last axis")
        {
            Matrix expected{ { 1.f, 4.f }, { 2.f, 5.f }, { 3.f, 6.f } };
            CHECK_EQ(stack({ a, b }, 1).get<Matrix>(), expected);
            CHECK_EQ(stack({ a, b }, -1).get<Matrix>(), expected);
        }

        SUBCASE("Along a new middle axis")
        {
            Array x = Array(std::vector<int32_t>{ 0, 1, 2, 3 }, Dtype::Int32(), device).reshape(Shape({ 2, 2 }));
            Array y = Array(std::vector<int32_t>{ 4, 5, 6, 7 }, Dtype::Int32(), device).reshape(Shape({ 2, 2 }));
            Array result = stack({ x, y, x }, 1);
            CHECK_EQ(result.shape(), Shape({ 2, 3, 2 }));
            CHECK_EQ(result.flatten().get<std::vector<int32_t>>(),
                     std::vector<int32_t>{ 0, 1, 4, 5, 0, 1, 2, 3, 6, 7, 2, 3 });
        }

        SUBCASE("0-D operands stack into a 1-D array")
        {
            Array result = stack({ Array(1.f, Dtype::Float32(), device), Array(2.f, Dtype::Float32(), device) });
            CHECK_EQ(result.shape(), Shape(2));
            CHECK_EQ(result.get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f });
        }

        SUBCASE("Strided operands and dtype promotion")
        {
            Array columns(Matrix{ { 1.f, 2.f }, { 3.f, 4.f } }, Dtype::Float32(), device);
            Array ints(std::vector<int64_t>{ 7, 8 }, Dtype::Int64(), device);
            Array result = stack({ columns.at({ slice(), 1 }), ints });
            CHECK_EQ(result.dtype(), Dtype::Float64());
            CHECK_EQ(result.get<std::vector<std::vector<double>>>(),
                     std::vector<std::vector<double>>{ { 2.0, 4.0 }, { 7.0, 8.0 } });
        }

        SUBCASE("Zero-size operands")
        {
            Array none = zeros({ 0 }, Dtype::Float32(), device);
            CHECK_EQ(stack({ none, none, none }, 1).shape(), Shape({ 0, 3 }));
        }

        SUBCASE("Invalid operands")
        {
            CHECK_THROWS_AS(stack({}), std::invalid_argument);
            CHECK_THROWS_AS(stack({ a, b.at({ slice(0, 2) }) }), std::invalid_argument);
            CHECK_THROWS_AS(stack({ a, b }, 2), std::invalid_argument);
            CHECK_THROWS_AS(stack({ a, b }, -3), std::invalid_argument);
            if (device.isCuda())
            {
                CHECK_THROWS_AS(stack({ a, b.toDevice(Device::Cpu()) }), std::invalid_argument);
            }
        }
    }

    TEST_CASE("split()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        using Matrix = std::vector<std::vector<int32_t>>;
        Array a(std::vector<int32_t>{ 0, 1, 2, 3, 4, 5 }, Dtype::Int32(), device);

        SUBCASE("Into equal sections")
        {
            std::vector<Array> parts = split(a, 3);
            REQUIRE_EQ(parts.size(), 3);
            CHECK_EQ(parts[0].get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, 1 });
            CHECK_EQ(parts[1].get<std::vector<int32_t>>(), std::vector<int32_t>{ 2, 3 });
            CHECK_EQ(parts[2].get<std::vector<int32_t>>(), std::vector<int32_t>{ 4, 5 });
            CHECK_EQ(parts[2].dtype(), Dtype::Int32());
            CHECK_EQ(parts[2].device(), device);
            CHECK_EQ(split(a, 1).size(), 1);
        }

        SUBCASE("At positions")
        {
            std::vector<Array> parts = split(a, std::vector<int64_t>{ 1, 4 });
            REQUIRE_EQ(parts.size(), 3);
            CHECK_EQ(parts[0].get<std::vector<int32_t>>(), std::vector<int32_t>{ 0 });
            CHECK_EQ(parts[1].get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 2, 3 });
            CHECK_EQ(parts[2].get<std::vector<int32_t>>(), std::vector<int32_t>{ 4, 5 });
            CHECK_EQ(split(a, std::vector<int64_t>{}).size(), 1);
        }

        SUBCASE("A one-entry braced list is a position, not a section count")
        {
            std::vector<Array> parts = split(a, { 2 });
            REQUIRE_EQ(parts.size(), 2);
            CHECK_EQ(parts[0].get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, 1 });
            CHECK_EQ(parts[1].get<std::vector<int32_t>>(), std::vector<int32_t>{ 2, 3, 4, 5 });
        }

        SUBCASE("Positions follow Python slice rules")
        {
            std::vector<Array> parts = split(a, { -2, 10, 3 });
            REQUIRE_EQ(parts.size(), 4);
            CHECK_EQ(parts[0].get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, 1, 2, 3 });
            CHECK_EQ(parts[1].get<std::vector<int32_t>>(), std::vector<int32_t>{ 4, 5 });
            CHECK_EQ(parts[2].size(), 0); // [10:3] is empty.
            CHECK_EQ(parts[3].get<std::vector<int32_t>>(), std::vector<int32_t>{ 3, 4, 5 });
        }

        SUBCASE("Along the last axis of a 2-D array")
        {
            Array m(Matrix{ { 0, 1, 2, 3 }, { 4, 5, 6, 7 } }, Dtype::Int32(), device);
            std::vector<Array> parts = split(m, 2, -1);
            REQUIRE_EQ(parts.size(), 2);
            CHECK_EQ(parts[0].shape(), Shape({ 2, 2 }));
            CHECK_EQ(parts[0].get<Matrix>(), Matrix{ { 0, 1 }, { 4, 5 } });
            CHECK_EQ(parts[1].get<Matrix>(), Matrix{ { 2, 3 }, { 6, 7 } });

            // Joining the parts back along the same axis restores the operand.
            CHECK_EQ(concatenate(parts, -1).get<Matrix>(), m.get<Matrix>());
        }

        SUBCASE("At positions along the last axis of a 2-D array")
        {
            Array m(Matrix{ { 0, 1, 2, 3 }, { 4, 5, 6, 7 } }, Dtype::Int32(), device);
            std::vector<Array> parts = split(m, { 1, 3 }, -1);
            REQUIRE_EQ(parts.size(), 3);
            CHECK_EQ(parts[0].get<Matrix>(), Matrix{ { 0 }, { 4 } });
            CHECK_EQ(parts[1].get<Matrix>(), Matrix{ { 1, 2 }, { 5, 6 } });
            CHECK_EQ(parts[2].get<Matrix>(), Matrix{ { 3 }, { 7 } });
        }

        SUBCASE("Parts are views of the operand")
        {
            std::vector<Array> parts = split(a, 2);
            parts[1].set(int32_t{ -1 });
            CHECK_EQ(a.get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, 1, 2, -1, -1, -1 });

            std::vector<Array> readOnlyParts = split(a.asReadOnly(), 2);
            CHECK_FALSE(readOnlyParts[0].isWriteable());
        }

        SUBCASE("Invalid arguments")
        {
            CHECK_THROWS_AS(split(a, 4), std::invalid_argument);
            CHECK_THROWS_AS(split(a, 0), std::invalid_argument);
            CHECK_THROWS_AS(split(a, -2), std::invalid_argument);
            CHECK_THROWS_AS(split(a, 2, 1), std::invalid_argument);
            CHECK_THROWS_AS(split(a, { 1 }, -2), std::invalid_argument);
            CHECK_THROWS_AS(split(Array(1, Dtype::Int32(), device), 1), std::invalid_argument);
        }
    }
}
