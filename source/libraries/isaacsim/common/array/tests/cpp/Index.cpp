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
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <stdlib.h> // setenv() and unsetenv() are POSIX, and _putenv_s() is Windows; neither is in <cstdlib>.
#include <string>
#include <type_traits>
#include <vector>

using namespace isaacsim::common::array;

// Assigning to a temporary, such as `array.at(0) = other`, would rebind the temporary and write nothing,
// so it must not compile. Assigning to a named array still works.
static_assert(!std::is_assignable_v<Array, const Array&>);
static_assert(!std::is_assignable_v<Array, Array>);
static_assert(std::is_copy_assignable_v<Array>);
static_assert(std::is_move_assignable_v<Array>);

// A nested braced list such as `{{1, 2}}` would mean two positions rather than one list, and a single
// bool would mean a position rather than NumPy's new axis, so neither converts to an Index.
template <typename Type, typename = void>
struct AcceptsNestedList : std::false_type
{
};
template <typename Type>
struct AcceptsNestedList<Type, std::void_t<decltype(Type{ { int64_t{ 1 }, int64_t{ 2 } } })>> : std::true_type
{
};
static_assert(!AcceptsNestedList<Index>::value);
static_assert(!std::is_convertible_v<bool, Index>);
static_assert(std::is_convertible_v<size_t, Index>);

#define SKIP_IF_CUDA_UNAVAILABLE(device)                                                                               \
    do                                                                                                                 \
    {                                                                                                                  \
        if ((device) == Device::Cuda() && !(device).isAvailable())                                                     \
        {                                                                                                              \
            MESSAGE("Skipping: no CUDA device available (" << (device).toString() << ")");                             \
            return;                                                                                                    \
        }                                                                                                              \
    } while (false)

namespace
{

// A float32 array holding 0, 1, 2, ... in row-major order.
Array arange(const std::vector<int64_t>& dimensions, const Device& device)
{
    const Shape shape(dimensions);
    std::vector<float> values(shape.size());
    std::iota(values.begin(), values.end(), 0.f);
    return Array(values, Dtype::Float32(), device).reshape(shape);
}

// Enables or disables the CUDA kernels' memory pools through their environment variable.
void setPoolsEnabled(bool enabled)
{
    constexpr const char* name = "ISAACSIM_COMMON_ARRAY_CUDA_MEMORY_POOL";
#if defined(_WIN32)
    _putenv_s(name, enabled ? "" : "0");
#else
    if (enabled)
    {
        unsetenv(name);
    }
    else
    {
        setenv(name, "0", 1);
    }
#endif
}

std::vector<float> valuesOf(const Array& array)
{
    return array.flatten().get<std::vector<float>>();
}

struct ReadCase
{
    std::string expression;
    Index index;
    Shape shape;
    std::vector<float> values;
};

struct WriteCase
{
    std::string statement;
    Index index;
    Array value;
    std::vector<float> values;
};

// Row-major values of an array with `shape` whose element at each multi-index is `valueAt(index)`.
std::vector<float> generateValues(const std::vector<int64_t>& shape,
                                  const std::function<float(const std::vector<int64_t>&)>& valueAt)
{
    const size_t total = Shape(shape).size();
    std::vector<int64_t> index(shape.size(), 0);
    std::vector<float> values;
    values.reserve(total);
    for (size_t linear = 0; linear < total; ++linear)
    {
        values.push_back(valueAt(index));
        for (size_t axis = shape.size(); axis-- > 0;)
        {
            if (++index[axis] < shape[axis])
            {
                break;
            }
            index[axis] = 0;
        }
    }
    return values;
}

// Value of `a[i, j, k, l]` for `a = np.arange(120).reshape(2, 3, 4, 5)`.
float aValue(int64_t i, int64_t j, int64_t k, int64_t l)
{
    return static_cast<float>(((i * 3 + j) * 4 + k) * 5 + l);
}

// Each expression is the NumPy statement that produced the expected shape, with NumPy 2.5.3, on
// `a = np.arange(120, dtype=np.float32).reshape(2, 3, 4, 5)`. The expected values map each output
// position `o` to the `a` element it selects.
std::vector<ReadCase> makeReadCases(const Device& device)
{
    using Position = std::vector<int64_t>;
    const std::vector<int64_t> twoZeroTwo{ 2, 0, 2 };
    return {
        { "a[1]",
          { 1 },
          Shape(Position{ 3, 4, 5 }),
          generateValues({ 3, 4, 5 }, [](const Position& o) { return aValue(1, o[0], o[1], o[2]); }) },
        { "a[-1]",
          { -1 },
          Shape(Position{ 3, 4, 5 }),
          generateValues({ 3, 4, 5 }, [](const Position& o) { return aValue(1, o[0], o[1], o[2]); }) },
        { "a[:, 1:3]",
          { slice(), slice(1, 3) },
          Shape(Position{ 2, 2, 4, 5 }),
          generateValues({ 2, 2, 4, 5 }, [](const Position& o) { return aValue(o[0], o[1] + 1, o[2], o[3]); }) },
        { "a[..., ::2]",
          { Ellipsis{}, slice(std::nullopt, std::nullopt, 2) },
          Shape(Position{ 2, 3, 4, 3 }),
          generateValues({ 2, 3, 4, 3 }, [](const Position& o) { return aValue(o[0], o[1], o[2], 2 * o[3]); }) },
        { "a[0, ..., -1]",
          { 0, Ellipsis{}, -1 },
          Shape(Position{ 3, 4 }),
          generateValues({ 3, 4 }, [](const Position& o) { return aValue(0, o[0], o[1], 4); }) },
        { "a[:, -100:2, 1:100:3]",
          { slice(), slice(-100, 2), slice(1, 100, 3) },
          Shape(Position{ 2, 2, 1, 5 }),
          generateValues({ 2, 2, 1, 5 }, [](const Position& o) { return aValue(o[0], o[1], 1 + 3 * o[2], o[3]); }) },
        { "a[:, 3:1]", { slice(), slice(3, 1) }, Shape(Position{ 2, 0, 4, 5 }), std::vector<float>{} },
        { "a[1, 2, 3, 4]", { 1, 2, 3, 4 }, Shape(Position{}), std::vector<float>{ 119.f } },
        { "a[:, [2, 0, 2]]",
          { slice(), twoZeroTwo },
          Shape(Position{ 2, 3, 4, 5 }),
          generateValues({ 2, 3, 4, 5 }, [&](const Position& o) { return aValue(o[0], twoZeroTwo[o[1]], o[2], o[3]); }) },
        { "a[:, [-1], 1:3]",
          { slice(), Position{ -1 }, slice(1, 3) },
          Shape(Position{ 2, 1, 2, 5 }),
          generateValues({ 2, 1, 2, 5 }, [](const Position& o) { return aValue(o[0], 2, o[2] + 1, o[3]); }) },
        { "a[..., [4, 0]]",
          { Ellipsis{}, Position{ 4, 0 } },
          Shape(Position{ 2, 3, 4, 2 }),
          generateValues({ 2, 3, 4, 2 }, [](const Position& o) { return aValue(o[0], o[1], o[2], o[3] == 0 ? 4 : 0); }) },
        { "a[:, [0, 1], 0]",
          { slice(), Position{ 0, 1 }, 0 },
          Shape(Position{ 2, 2, 5 }),
          generateValues({ 2, 2, 5 }, [](const Position& o) { return aValue(o[0], o[1], 0, o[2]); }) },
        // An integer and the list are separated by a slice, so the list's axis moves to the front.
        { "a[0, :, [1, 2]]",
          { 0, slice(), Position{ 1, 2 } },
          Shape(Position{ 2, 3, 5 }),
          generateValues({ 2, 3, 5 }, [](const Position& o) { return aValue(0, o[1], o[0] + 1, o[2]); }) },
        { "a[:, [0, 1], :, 0]",
          { slice(), Position{ 0, 1 }, slice(), 0 },
          Shape(Position{ 2, 2, 4 }),
          generateValues({ 2, 2, 4 }, [](const Position& o) { return aValue(o[1], o[0], o[2], 0); }) },
        { "a[:, :, 0, ..., [1, 2]]",
          { slice(), slice(), 0, Ellipsis{}, Position{ 1, 2 } },
          Shape(Position{ 2, 2, 3 }),
          generateValues({ 2, 2, 3 }, [](const Position& o) { return aValue(o[1], o[2], 0, o[0] + 1); }) },
        { "a[:, np.array([True, False, True])]",
          { slice(), Array(std::vector<bool>{ true, false, true }, Dtype::Bool(), device) },
          Shape(Position{ 2, 2, 4, 5 }),
          generateValues({ 2, 2, 4, 5 }, [](const Position& o) { return aValue(o[0], 2 * o[1], o[2], o[3]); }) },
        { "a[np.array([1, 0], dtype=np.int32)]",
          { Array(std::vector<int32_t>{ 1, 0 }, Dtype::Int32(), device) },
          Shape(Position{ 2, 3, 4, 5 }),
          generateValues({ 2, 3, 4, 5 }, [](const Position& o) { return aValue(1 - o[0], o[1], o[2], o[3]); }) },
        // A 0-D integer index array is an integer item, next to the list, so the list's axis stays in place.
        { "a[np.array(1), [0, 2]]",
          { Array(int64_t{ 1 }, Dtype::Int64(), device), Position{ 0, 2 } },
          Shape(Position{ 2, 4, 5 }),
          generateValues({ 2, 4, 5 }, [](const Position& o) { return aValue(1, 2 * o[0], o[1], o[2]); }) },
        { "a[:, []]", { slice(), Position{} }, Shape(Position{ 2, 0, 4, 5 }), std::vector<float>{} },
    };
}

// Values of `b = np.arange(24).reshape(2, 3, 4)` after `assign` writes into them through `b(i, j, k)`.
std::vector<float> bAfter(const std::function<void(const std::function<float&(int64_t, int64_t, int64_t)>&)>& assign)
{
    std::vector<float> values(24);
    std::iota(values.begin(), values.end(), 0.f);
    assign([&values](int64_t i, int64_t j, int64_t k) -> float& { return values[(i * 3 + j) * 4 + k]; });
    return values;
}

using BElement = std::function<float&(int64_t, int64_t, int64_t)>;

// Each statement is the NumPy assignment that produced the expected values, with NumPy 2.5.3, on
// `b = np.arange(24, dtype=np.float32).reshape(2, 3, 4)`. The loops replay that assignment.
std::vector<WriteCase> makeWriteCases(const Device& device)
{
    return {
        { "b[:, 1] = 7",
          { slice(), 1 },
          Array(7.f),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (int64_t k = 0; k < 4; ++k)
                      {
                          b(i, 1, k) = 7.f;
                      }
                  }
              }) },
        { "b[..., 1:3] = [[-1, -2]]",
          { Ellipsis{}, slice(1, 3) },
          Array(std::vector<std::vector<float>>{ { -1.f, -2.f } }),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (int64_t j = 0; j < 3; ++j)
                      {
                          b(i, j, 1) = -1.f;
                          b(i, j, 2) = -2.f;
                      }
                  }
              }) },
        { "b[:, [2, 0]] = 9",
          { slice(), std::vector<int64_t>{ 2, 0 } },
          Array(9.f),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (const int64_t j : { 2, 0 })
                      {
                          for (int64_t k = 0; k < 4; ++k)
                          {
                              b(i, j, k) = 9.f;
                          }
                      }
                  }
              }) },
        { "b[:, [2, 0], 1] = [[0, 1], [2, 3]]",
          { slice(), std::vector<int64_t>{ 2, 0 }, 1 },
          Array(std::vector<std::vector<float>>{ { 0.f, 1.f }, { 2.f, 3.f } }),
          bAfter(
              [](const BElement& b)
              {
                  const int64_t rows[] = { 2, 0 };
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (int64_t p = 0; p < 2; ++p)
                      {
                          b(i, rows[p], 1) = static_cast<float>(2 * i + p);
                      }
                  }
              }) },
        // The integer and the list are separated by a slice, so the value's first axis is the list's.
        { "b[0, :, [3, 1]] = [[10, 11, 12], [13, 14, 15]]",
          { 0, slice(), std::vector<int64_t>{ 3, 1 } },
          Array(std::vector<std::vector<float>>{ { 10.f, 11.f, 12.f }, { 13.f, 14.f, 15.f } }),
          bAfter(
              [](const BElement& b)
              {
                  const int64_t columns[] = { 3, 1 };
                  for (int64_t p = 0; p < 2; ++p)
                  {
                      for (int64_t j = 0; j < 3; ++j)
                      {
                          b(0, j, columns[p]) = static_cast<float>(10 + 3 * p + j);
                      }
                  }
              }) },
        { "b[:, np.array([True, False, True]), 0] = -5",
          { slice(), Array(std::vector<bool>{ true, false, true }, Dtype::Bool(), device), 0 },
          Array(-5.f),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (const int64_t j : { 0, 2 })
                      {
                          b(i, j, 0) = -5.f;
                      }
                  }
              }) },
        { "b[[1], :, ::2] = 100",
          { std::vector<int64_t>{ 1 }, slice(), slice(std::nullopt, std::nullopt, 2) },
          Array(100.f),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t j = 0; j < 3; ++j)
                  {
                      for (int64_t k = 0; k < 4; k += 2)
                      {
                          b(1, j, k) = 100.f;
                      }
                  }
              }) },
        { "b[-1, ..., [0]] = [5, 6, 7]",
          { -1, Ellipsis{}, std::vector<int64_t>{ 0 } },
          Array(std::vector<float>{ 5.f, 6.f, 7.f }),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t j = 0; j < 3; ++j)
                  {
                      b(1, j, 0) = static_cast<float>(5 + j);
                  }
              }) },
        { "b[:, [-1]] = np.array([1, 2], dtype=np.int32)[:, None, None]",
          { slice(), std::vector<int64_t>{ -1 } },
          Array(std::vector<int32_t>{ 1, 2 }).reshape(Shape(std::vector<int64_t>{ 2, 1, 1 })),
          bAfter(
              [](const BElement& b)
              {
                  for (int64_t i = 0; i < 2; ++i)
                  {
                      for (int64_t k = 0; k < 4; ++k)
                      {
                          b(i, 2, k) = static_cast<float>(1 + i);
                      }
                  }
              }) },
        { "b[:, []] = 1", { slice(), std::vector<int64_t>{} }, Array(1.f), bAfter([](const BElement&) {}) },
    };
}

} // namespace

TEST_SUITE("Index")
{

    TEST_CASE("at() matches NumPy")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const Array a = arange({ 2, 3, 4, 5 }, device);
        for (const ReadCase& readCase : makeReadCases(device))
        {
            CAPTURE(readCase.expression);
            const Array result = a.at(readCase.index);
            CHECK_EQ(result.shape(), readCase.shape);
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.dtype(), Dtype::Float32());
            CHECK_EQ(valuesOf(result), readCase.values);
        }
    }

    TEST_CASE("set() with an index matches NumPy")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        for (const WriteCase& writeCase : makeWriteCases(device))
        {
            CAPTURE(writeCase.statement);
            Array b = arange({ 2, 3, 4 }, device);
            b.set(writeCase.index, writeCase.value);
            CHECK_EQ(b.shape(), Shape(std::vector<int64_t>{ 2, 3, 4 }));
            CHECK_EQ(valuesOf(b), writeCase.values);
        }
    }

    TEST_CASE("at() views and copies")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a = arange({ 2, 3 }, device);

        SUBCASE("Integers and slices return a writeable view of the same buffer")
        {
            Array view = a.at({ slice(), slice(1, std::nullopt) });
            CHECK_EQ(view.buffer().get(), a.buffer().get());
            CHECK_UNARY(view.isWriteable());
            view.set(-1.f);
            CHECK_EQ(valuesOf(a), std::vector<float>{ 0.f, -1.f, -1.f, 3.f, -1.f, -1.f });
        }

        SUBCASE("An empty index returns a view of the whole array")
        {
            Array view = a.at({});
            CHECK_EQ(view.shape(), a.shape());
            CHECK_EQ(view.buffer().get(), a.buffer().get());
        }

        SUBCASE("A 0-D array accepts an empty index and an ellipsis")
        {
            const Array scalar(5.f, Dtype::Float32(), device);
            CHECK_EQ(scalar.at({}).item<float>(), 5.f);
            CHECK_EQ(scalar.at({ Ellipsis{} }).item<float>(), 5.f);
        }

        SUBCASE("An advanced item returns an independent, writeable copy")
        {
            Array copy = a.at({ slice(), std::vector<int64_t>{ 0 } });
            CHECK_NE(copy.buffer().get(), a.buffer().get());
            CHECK_UNARY(copy.isWriteable());
            copy.set(-1.f);
            CHECK_EQ(valuesOf(a), std::vector<float>{ 0.f, 1.f, 2.f, 3.f, 4.f, 5.f });
        }

        SUBCASE("A view of a read-only array is read-only")
        {
            const Array row(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device);
            const Array replicated = row.broadcastTo(Shape(std::vector<int64_t>{ 2, 3 }));
            CHECK_FALSE(replicated.at({ 0 }).isWriteable());
        }
    }

    TEST_CASE("An index is a single item, a braced list, or a vector of items")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const Array a = arange({ 2, 3 }, device);

        SUBCASE("A single position of any integer type selects along axis 0")
        {
            const int position = 1;
            const size_t unsignedPosition = 1;
            const uint8_t smallPosition = 1;
            for (const Array& row : { a.at(1), a.at(position), a.at(unsignedPosition), a.at(smallPosition),
                                      a.at(int64_t{ -1 }), a.at({ 1 }) })
            {
                CHECK_EQ(row.shape(), Shape(3));
                CHECK_EQ(valuesOf(row), std::vector<float>{ 3.f, 4.f, 5.f });
            }
        }

        SUBCASE("An empty braced list selects the whole array, not position 0")
        {
            CHECK_EQ(a.at({}).shape(), Shape(std::vector<int64_t>{ 2, 3 }));
            CHECK_EQ(valuesOf(a.at({})), valuesOf(a));
        }

        SUBCASE("A single slice, ellipsis, list, or index array applies to axis 0")
        {
            CHECK_EQ(valuesOf(a.at(slice(1, std::nullopt))), std::vector<float>{ 3.f, 4.f, 5.f });
            CHECK_EQ(a.at(Ellipsis{}).shape(), Shape(std::vector<int64_t>{ 2, 3 }));
            CHECK_EQ(valuesOf(a.at(std::vector<int64_t>{ 1, 0 })), std::vector<float>{ 3.f, 4.f, 5.f, 0.f, 1.f, 2.f });
            CHECK_EQ(valuesOf(a.at(Array(std::vector<bool>{ false, true }, Dtype::Bool(), device))),
                     std::vector<float>{ 3.f, 4.f, 5.f });
        }

        SUBCASE("Unsigned and 8-bit index arrays select like int64 ones")
        {
            CHECK_EQ(valuesOf(a.at(Array(std::vector<uint8_t>{ 1, 0 }, Dtype::UInt8(), device))),
                     std::vector<float>{ 3.f, 4.f, 5.f, 0.f, 1.f, 2.f });
            CHECK_EQ(valuesOf(a.at(Array(std::vector<uint64_t>{ 1 }, Dtype::UInt64(), device))),
                     std::vector<float>{ 3.f, 4.f, 5.f });
            CHECK_EQ(valuesOf(a.at({ Array(uint64_t{ 1 }, Dtype::UInt64(), device), 2 })), std::vector<float>{ 5.f });
        }

        SUBCASE("An ellipsis that covers no axes still moves the advanced axis to the front")
        {
            // NumPy 2.5.3: a[0, ..., [1], :] on a (2, 3, 4) arange has shape (1, 4) and values 4..7.
            const Array cube = arange({ 2, 3, 4 }, device);
            const Array result = cube.at({ 0, Ellipsis{}, std::vector<int64_t>{ 1 }, slice() });
            CHECK_EQ(result.shape(), Shape(std::vector<int64_t>{ 1, 4 }));
            CHECK_EQ(valuesOf(result), std::vector<float>{ 4.f, 5.f, 6.f, 7.f });
        }

        SUBCASE("An index array may be on another device")
        {
            const Device other = device == Device::Cpu() ? Device::Cuda() : Device::Cpu();
            if (other.isAvailable())
            {
                const Array mask(std::vector<bool>{ false, true }, Dtype::Bool(), other);
                const Array positions(std::vector<int64_t>{ 1, 0 }, Dtype::Int64(), other);
                CHECK_EQ(valuesOf(a.at(mask)), std::vector<float>{ 3.f, 4.f, 5.f });
                CHECK_EQ(valuesOf(a.at({ slice(), positions })), std::vector<float>{ 1.f, 0.f, 4.f, 3.f });
                Array b = arange({ 2, 3 }, device);
                b.set(mask, 9.f);
                CHECK_EQ(valuesOf(b), std::vector<float>{ 0.f, 1.f, 2.f, 9.f, 9.f, 9.f });
            }
        }

        SUBCASE("A braced list holding one list is that list, not two positions")
        {
            CHECK_EQ(a.at({ std::vector<int64_t>{ 1, 0 } }).shape(), Shape(std::vector<int64_t>{ 2, 3 }));
            CHECK_EQ(a.at({ 1, 0 }).item<float>(), 3.f);
        }

        SUBCASE("A vector of items built at run time")
        {
            std::vector<IndexItem> items;
            items.emplace_back(slice());
            items.emplace_back(int64_t{ 2 });
            CHECK_EQ(valuesOf(a.at(items)), std::vector<float>{ 2.f, 5.f });
            CHECK_EQ(Index(items).items().size(), 2);
        }

        SUBCASE("set() takes the same index forms")
        {
            Array b = arange({ 2, 3 }, device);
            b.set(size_t{ 1 }, 7.f);
            b.set({ 0, slice(1, std::nullopt) }, 9.f);
            CHECK_EQ(valuesOf(b), std::vector<float>{ 0.f, 9.f, 9.f, 7.f, 7.f, 7.f });
        }
    }

    TEST_CASE("set() with an index writes through views and converts values")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Writes into a transposed view reach the source")
        {
            Array a = arange({ 2, 3 }, device);
            Array transposed = transpose(a); // (3, 2), non-contiguous
            transposed.set({ std::vector<int64_t>{ 2, 0 }, 1 }, Array(std::vector<float>{ 10.f, 20.f }));
            CHECK_EQ(valuesOf(a), std::vector<float>{ 0.f, 1.f, 2.f, 20.f, 4.f, 10.f });
        }

        SUBCASE("Writes into a strided slice view reach the source")
        {
            Array a = arange({ 2, 4 }, device);
            Array view = a.at({ slice(), slice(std::nullopt, std::nullopt, 2) }); // (2, 2)
            view.set({ slice(), std::vector<int64_t>{ 1 } }, -1.f);
            CHECK_EQ(valuesOf(a), std::vector<float>{ 0.f, 1.f, -1.f, 3.f, 4.f, 5.f, -1.f, 7.f });
        }

        SUBCASE("A scalar or nested vector value is accepted")
        {
            Array a = arange({ 2, 3 }, device);
            a.set({ 1, std::vector<int64_t>{ 0, 2 } }, std::vector<double>{ 7.0, 8.0 });
            a.set({ 0, slice(0, 2) }, 9);
            CHECK_EQ(valuesOf(a), std::vector<float>{ 9.f, 9.f, 2.f, 7.f, 4.f, 8.f });
        }

        SUBCASE("A value on another device is transferred")
        {
            Array a = arange({ 3 }, device);
            const Array value(std::vector<float>{ 5.f, 6.f }, Dtype::Float32(), Device::Cpu());
            a.set({ std::vector<int64_t>{ 2, 0 } }, value);
            CHECK_EQ(valuesOf(a), std::vector<float>{ 6.f, 1.f, 5.f });
        }

        SUBCASE("A value that overlaps the destination is read before it is overwritten")
        {
            // NumPy: b[:, [1, 0]] = b[:, 0:2]
            Array b = arange({ 2, 3 }, device);
            b.set({ slice(), std::vector<int64_t>{ 1, 0 } }, b.at({ slice(), slice(0, 2) }));
            CHECK_EQ(valuesOf(b), std::vector<float>{ 1.f, 0.f, 2.f, 4.f, 3.f, 5.f });
        }

        SUBCASE("A repeated position receives one of its values")
        {
            Array a = arange({ 3 }, device);
            a.set({ std::vector<int64_t>{ 1, 1 } }, Array(std::vector<float>{ 7.f, 8.f }));
            const float written = valuesOf(a)[1];
            CHECK_UNARY(written == 7.f || written == 8.f);
        }

        SUBCASE("Many writes to one position land a whole value")
        {
            // Spread across many CUDA warps. Each candidate repeats one byte value in all four bytes,
            // and different candidates repeat different bytes, so a byte-wise copy that interleaves two
            // candidates leaves a value whose bytes differ.
            Array a = zeros(Shape({ 2 }), Dtype::Int32(), device);
            const std::vector<int64_t> positions(4096, 1);
            std::vector<int32_t> candidates(4096);
            for (size_t candidate = 0; candidate < candidates.size(); ++candidate)
            {
                const uint32_t byte = static_cast<uint32_t>(candidate % 255) + 1;
                candidates[candidate] = static_cast<int32_t>(byte * 0x01010101u);
            }
            a.set({ positions }, Array(candidates, Dtype::Int32(), device));
            const auto written = static_cast<uint32_t>(a.at(1).item<int32_t>());
            CHECK_NE(written, 0u);
            CHECK_EQ(written, (written & 0xFFu) * 0x01010101u);
        }

        SUBCASE("Writes on both sides of the by-value layout limit scatter every element")
        {
            // A 3-D layout passes up to 79 positions by value; 80 goes through a device buffer.
            for (const int64_t positionCount : { 79, 80 })
            {
                CAPTURE(positionCount);
                Array a = arange({ 1, positionCount, 2 }, device);
                std::vector<int64_t> positions(static_cast<size_t>(positionCount));
                std::iota(positions.rbegin(), positions.rend(), int64_t{ 0 });
                a.set({ slice(), positions }, a.copy());
                const std::vector<float> expected =
                    generateValues({ 1, positionCount, 2 }, [positionCount](const std::vector<int64_t>& o)
                                   { return static_cast<float>((positionCount - 1 - o[1]) * 2 + o[2]); });
                CHECK_EQ(valuesOf(a), expected);
            }
        }

        SUBCASE("Elements of every size scatter")
        {
            for (const Dtype dtype : { Dtype::Bool(), Dtype::Int8(), Dtype::Int16(), Dtype::Float64() })
            {
                CAPTURE(dtype.toString());
                Array a = zeros(Shape({ 2, 3 }), dtype, device);
                a.set({ slice(), std::vector<int64_t>{ 2, 0 } }, 1);
                CHECK_EQ(a.toDtype(Dtype::Float32()).flatten().get<std::vector<float>>(),
                         std::vector<float>{ 1.f, 0.f, 1.f, 1.f, 0.f, 1.f });
            }
        }

        SUBCASE("A larger array scatters every element")
        {
            // Reverses a middle axis of 100 positions.
            Array a = arange({ 3, 100, 2 }, device);
            std::vector<int64_t> positions(100);
            std::iota(positions.rbegin(), positions.rend(), int64_t{ 0 }); // 99, 98, ..., 0
            a.set({ slice(), positions }, a.at({ slice(), slice() }).copy());
            std::vector<float> expected;
            for (int64_t outer = 0; outer < 3; ++outer)
            {
                for (int64_t middle = 0; middle < 100; ++middle)
                {
                    for (int64_t inner = 0; inner < 2; ++inner)
                    {
                        expected.push_back(static_cast<float>(outer * 200 + (99 - middle) * 2 + inner));
                    }
                }
            }
            CHECK_EQ(valuesOf(a), expected);
        }
    }

    TEST_CASE("Layouts too long to pass by value also copy without a memory pool")
    {
        // A second device, when present, gets a memory pool of its own.
        auto device = GENERATE(Device::Cuda(0), Device::Cuda(1));
        if (!device.isAvailable())
        {
            MESSAGE("Skipping: " << device.toString() << " is not available");
            return;
        }

        // Devices without memory pools upload long layouts with blocking allocations; this switch
        // selects that path on any device.
        for (const bool poolsEnabled : { true, false })
        {
            CAPTURE(poolsEnabled);
            setPoolsEnabled(poolsEnabled);

            // Scatter: a 3-D layout with 80 positions.
            Array a = arange({ 1, 80, 2 }, device);
            std::vector<int64_t> positions(80);
            std::iota(positions.rbegin(), positions.rend(), int64_t{ 0 });
            a.set({ slice(), positions }, a.copy());
            CHECK_EQ(valuesOf(a.at({ 0, 0 })), std::vector<float>{ 158.f, 159.f });

            // Gather: 80 indices.
            const Array gathered = take(arange({ 80 }, device), positions, 0);
            CHECK_EQ(valuesOf(gathered).front(), 79.f);

            // Strided copy: 30 axes.
            std::vector<int64_t> dimensions(30, 1);
            dimensions.front() = 2;
            dimensions.back() = 3;
            const Array compacted = transpose(arange(dimensions, device)).contiguous();
            CHECK_EQ(valuesOf(compacted), std::vector<float>{ 0.f, 3.f, 1.f, 4.f, 2.f, 5.f });
        }
        setPoolsEnabled(true);
    }

    TEST_CASE("Invalid indices are rejected")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array a = arange({ 2, 3 }, device);

        SUBCASE("Too many items")
        {
            CHECK_THROWS_AS(a.at(Index{ 0, 0, 0 }), std::out_of_range);
            CHECK_THROWS_AS(a.set({ 0, 0, 0 }, 1.f), std::out_of_range);
            const Array scalar(1.f, Dtype::Float32(), device);
            CHECK_THROWS_AS(scalar.at({ 0 }), std::out_of_range);
        }

        SUBCASE("Position out of range")
        {
            CHECK_THROWS_AS(a.at({ 2 }), std::out_of_range);
            CHECK_THROWS_AS(a.at({ -3 }), std::out_of_range);
            CHECK_THROWS_AS(a.at(Index{ slice(), std::vector<int64_t>{ 0, 3 } }), std::out_of_range);
            CHECK_THROWS_AS(a.at({ Array(std::vector<int64_t>{ -4 }, Dtype::Int64(), device) }), std::out_of_range);
            CHECK_THROWS_AS(a.set({ slice(), std::vector<int64_t>{ 5 } }, 1.f), std::out_of_range);
        }

        SUBCASE("Unsigned positions above the int64_t range")
        {
            const uint64_t tooLarge = static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) + 1;
            CHECK_THROWS_AS(a.at(tooLarge), std::out_of_range);
            CHECK_THROWS_AS(a.at(std::numeric_limits<size_t>::max()), std::out_of_range);
            CHECK_THROWS_AS(a.at({ Array(tooLarge, Dtype::UInt64(), device) }), std::out_of_range);
            CHECK_THROWS_AS(
                a.at(Array(std::vector<uint64_t>{ 0, tooLarge }, Dtype::UInt64(), device)), std::out_of_range);
        }

        SUBCASE("Boolean index of the wrong length")
        {
            const Array mask(std::vector<bool>{ true, false }, Dtype::Bool(), device);
            CHECK_THROWS_AS(a.at(Index{ slice(), mask }), std::out_of_range);
        }

        SUBCASE("More than one ellipsis or advanced item")
        {
            CHECK_THROWS_AS(a.at(Index{ Ellipsis{}, Ellipsis{} }), std::invalid_argument);
            CHECK_THROWS_AS(a.at(Index{ std::vector<int64_t>{ 0 }, std::vector<int64_t>{ 0 } }), std::invalid_argument);
        }

        SUBCASE("Slice step that is not positive")
        {
            CHECK_THROWS_AS(a.at({ slice(std::nullopt, std::nullopt, 0) }), std::invalid_argument);
            CHECK_THROWS_AS(a.at({ slice(std::nullopt, std::nullopt, -1) }), std::invalid_argument);
        }

        SUBCASE("Index array with an unsupported dtype or rank")
        {
            CHECK_THROWS_AS(a.at({ Array(std::vector<float>{ 0.f }, Dtype::Float32(), device) }), std::invalid_argument);
            CHECK_THROWS_AS(a.at({ Array(std::vector<std::vector<int64_t>>{ { 0 } }, Dtype::Int64(), device) }),
                            std::invalid_argument);
            CHECK_THROWS_AS(a.at({ Array(true, Dtype::Bool(), device) }), std::invalid_argument);
        }

        SUBCASE("Value that cannot be broadcast to the selection")
        {
            const Array value(std::vector<float>{ 1.f, 2.f, 3.f, 4.f });
            CHECK_THROWS_AS(a.set({ 0 }, value), std::invalid_argument);
            CHECK_THROWS_AS(a.set({ slice(), std::vector<int64_t>{ 0, 1 } }, value), std::invalid_argument);
        }

        SUBCASE("Read-only destination")
        {
            Array replicated = Array(std::vector<float>{ 1.f, 2.f, 3.f }, Dtype::Float32(), device)
                                   .broadcastTo(Shape(std::vector<int64_t>{ 2, 3 }));
            CHECK_THROWS_AS(replicated.set({ 0 }, 1.f), std::runtime_error);
            CHECK_THROWS_AS(replicated.set({ slice(), std::vector<int64_t>{ 0 } }, 1.f), std::runtime_error);
        }
    }

    TEST_CASE("Offsets and strides that overflow are rejected")
    {
        // An empty array reaches no element, so its strides are not bounded by its buffer. Selecting
        // from it still scales those strides, so the index has to reject the overflow itself.
        auto data = std::shared_ptr<std::byte[]>(new std::byte[4 * sizeof(float)]());
        const int64_t hugeStride = static_cast<int64_t>(std::numeric_limits<size_t>::max() / sizeof(float));
        Array empty = Array::fromBuffer(data, 4 * sizeof(float), Shape({ 5, 0 }), Dtype::Float32(), Device::Cpu(), 0,
                                        std::vector<int64_t>{ hugeStride, 1 });
        REQUIRE_EQ(empty.size(), 0);

        SUBCASE("A slice start whose byte offset overflows size_t")
        {
            CHECK_THROWS_AS(empty.at(slice(2, std::nullopt)), std::overflow_error);
            CHECK_THROWS_AS(empty.set(slice(2, std::nullopt), 1.f), std::overflow_error);
            CHECK_NOTHROW(empty.at(slice(0, std::nullopt)));
        }

        SUBCASE("A slice step whose stride overflows int64_t")
        {
            // Step 3 keeps positions 0 and 3, so the slice has a stride, and 3 * hugeStride overflows.
            CHECK_THROWS_AS(empty.at(slice(std::nullopt, std::nullopt, 3)), std::overflow_error);
        }
    }
}
