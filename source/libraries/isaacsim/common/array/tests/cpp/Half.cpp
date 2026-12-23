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
#include <isaacsim/common/array/Half.hpp>
#include <isaacsim/common/array/Shape.hpp>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

using namespace isaacsim::common::array;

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

// The binary16 pattern of an array's elements, in order.
std::vector<uint16_t> patterns(const Array& array)
{
    const Array host = array.toDevice(Device::Cpu()).contiguous();
    std::vector<uint16_t> result(host.size());
    std::memcpy(result.data(), host.data(), result.size() * sizeof(uint16_t));
    return result;
}

Array halfArray(const std::vector<uint16_t>& bits, const Device& device)
{
    Array array(std::vector<uint16_t>(bits.size()), Dtype::UInt16(), Device::Cpu());
    std::memcpy(array.data(), bits.data(), bits.size() * sizeof(uint16_t));
    DLTensor tensor = toDLPackBorrowed(array);
    tensor.dtype = { kDLFloat, 16, 1 };
    return fromDLPackBorrowed(tensor).copy().toDevice(device);
}

} // namespace

// Rounding long double through double would round twice, so it is not a source type.
static_assert(!std::is_constructible_v<Half, long double>);
static_assert(std::is_constructible_v<Half, double> && std::is_constructible_v<Half, int64_t>);

TEST_SUITE("Half")
{
    TEST_CASE("Half conversions round to nearest even and keep special values")
    {
        CHECK_EQ(Half(1.0f).bits, 0x3c00);
        CHECK_EQ(Half(-2.0f).bits, 0xc000);
        CHECK_EQ(Half(0.5).bits, 0x3800);
        // A double just above a tie rounds up; rounding through single precision first would land on the tie.
        CHECK_EQ(Half(1.0 + std::ldexp(1.0, -11) + std::ldexp(1.0, -40)).bits, 0x3c01);
        CHECK_EQ(Half(1.0 + std::ldexp(1.0, -11)).bits, 0x3c00);
        CHECK_EQ(Half(-65519.99).bits, 0xfbff);
        CHECK_EQ(Half(65520.0).bits, 0x7c00);
        CHECK_EQ(Half(1e300).bits, 0x7c00);
        CHECK_EQ(Half(-1e-300).bits, 0x8000);
        CHECK_EQ(Half(0.0f).bits, 0x0000);
        CHECK_EQ(Half(-0.0f).bits, 0x8000);
        CHECK_EQ(Half(65504.0f).bits, 0x7bff);
        // Halfway between 1 and the next half rounds to even (1); just above it rounds up.
        CHECK_EQ(Half(1.0f + std::ldexp(1.0f, -11)).bits, 0x3c00);
        CHECK_EQ(Half(1.0f + std::ldexp(1.0f, -11) + std::ldexp(1.0f, -20)).bits, 0x3c01);
        CHECK_EQ(Half(1.0f + 3 * std::ldexp(1.0f, -11)).bits, 0x3c02);
        // Rounding carries into the exponent, and past the largest finite value into infinity.
        CHECK_EQ(Half(65520.0f).bits, 0x7c00);
        CHECK_EQ(Half(1e10f).bits, 0x7c00);
        CHECK_EQ(Half(-std::numeric_limits<float>::infinity()).bits, 0xfc00);
        CHECK_EQ(Half(std::numeric_limits<float>::quiet_NaN()).bits & 0x7c00, 0x7c00);
        CHECK_NE(Half(std::numeric_limits<float>::quiet_NaN()).bits & 0x03ff, 0);
        // Subnormals, including rounding to the smallest one and underflow to zero.
        CHECK_EQ(Half(std::ldexp(1.0f, -24)).bits, 0x0001);
        CHECK_EQ(Half(std::ldexp(1.0f, -25)).bits, 0x0000);
        CHECK_EQ(Half(std::ldexp(1.5f, -25)).bits, 0x0001);
        CHECK_EQ(Half(std::ldexp(1.0f, -14)).bits, 0x0400);
        CHECK_EQ(Half(std::ldexp(1023.0f, -24)).bits, 0x03ff);

        for (const uint16_t pattern : { 0x0001, 0x03ff, 0x0400, 0x3555, 0x3c00, 0x7bff, 0x8001, 0xfbff, 0x7c00, 0xfc00 })
        {
            CAPTURE(pattern);
            CHECK_EQ(Half(static_cast<float>(Half::fromBits(pattern))).bits, pattern);
        }
        CHECK(std::isnan(static_cast<float>(Half::fromBits(0x7e00))));
        CHECK_EQ(static_cast<float>(Half::fromBits(0x0001)), std::ldexp(1.0f, -24));
        CHECK_EQ(static_cast<int>(Half(-3.0f)), -3);
        CHECK(static_cast<bool>(Half(0.5f)));
        CHECK_FALSE(static_cast<bool>(Half(0.0f)));
    }

    TEST_CASE("float16 arrays store, copy and cast on every device")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const Array values(std::vector<float>{ 0.5f, -2.0f, 1.0f, 65504.0f }, Dtype::Float16(), device);
        CHECK_EQ(values.dtype(), Dtype::Float16());
        CHECK_EQ(values.nbytes(), 8);
        CHECK_EQ(patterns(values), std::vector<uint16_t>{ 0x3800, 0xc000, 0x3c00, 0x7bff });
        CHECK_EQ(values.get<std::vector<float>>(), std::vector<float>{ 0.5f, -2.0f, 1.0f, 65504.0f });

        // Casts to half round once, to nearest even; casts from half are exact for floats and truncate toward zero for
        // in-range integers.
        CHECK_EQ(values.toDtype(Dtype::Float32()).get<std::vector<float>>(),
                 std::vector<float>{ 0.5f, -2.0f, 1.0f, 65504.0f });
        CHECK_EQ(values.toDtype(Dtype::Int32()).get<std::vector<int32_t>>(), std::vector<int32_t>{ 0, -2, 1, 65504 });
        const Array fractions(std::vector<float>{ 1.5f, -1.5f }, Dtype::Float16(), device);
        CHECK_EQ(fractions.toDtype(Dtype::Int32()).get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, -1 });
        CHECK_EQ(values.toDtype(Dtype::Bool()).get<std::vector<int32_t>>(), std::vector<int32_t>{ 1, 1, 1, 1 });
        const Array integers(std::vector<int64_t>{ 3, -7, 70000 }, Dtype::Int64(), device);
        CHECK_EQ(patterns(integers.toDtype(Dtype::Float16())), std::vector<uint16_t>{ 0x4200, 0xc700, 0x7c00 });
        const Array doubles(
            std::vector<double>{ 0.1, 1.0 + std::ldexp(1.0, -11) + std::ldexp(1.0, -40) }, Dtype::Float64(), device);
        CHECK_EQ(patterns(doubles.toDtype(Dtype::Float16())), std::vector<uint16_t>{ 0x2e66, 0x3c01 });

        // Views, copies and device transfers keep the exact patterns, including NaN payloads and subnormals.
        const Array special = halfArray({ 0x7e01, 0x0001, 0x8000, 0xfc00 }, device);
        CHECK_EQ(patterns(special), std::vector<uint16_t>{ 0x7e01, 0x0001, 0x8000, 0xfc00 });
        CHECK_EQ(patterns(special.copy()), std::vector<uint16_t>{ 0x7e01, 0x0001, 0x8000, 0xfc00 });
        CHECK_EQ(patterns(transpose(special.reshape(Shape({ 2, 2 }))).contiguous()),
                 std::vector<uint16_t>{ 0x7e01, 0x8000, 0x0001, 0xfc00 });
        CHECK_EQ(patterns(special.toDevice(Device::Cpu()).toDevice(device)),
                 std::vector<uint16_t>{ 0x7e01, 0x0001, 0x8000, 0xfc00 });
        CHECK_EQ(patterns(special.toDtype(Dtype::Float32()).toDtype(Dtype::Float16())).back(), 0xfc00);

        // DLPack exchanges half as kDLFloat with 16 bits.
        const DLTensor tensor = toDLPackBorrowed(values);
        CHECK_EQ(tensor.dtype.code, static_cast<uint8_t>(kDLFloat));
        CHECK_EQ(tensor.dtype.bits, 16);
        CHECK_EQ(fromDLPackBorrowed(tensor).dtype(), Dtype::Float16());
    }

    TEST_CASE("float16 arithmetic is rejected unless an operand promotes it")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        const Array half(std::vector<float>{ 1.0f, 2.0f }, Dtype::Float16(), device);
        const Array narrow(std::vector<int8_t>{ 1, 1 }, Dtype::Int8(), device);
        CHECK_THROWS_AS(add(half, half), std::invalid_argument);
        CHECK_THROWS_AS(add(half, narrow), std::invalid_argument);
        CHECK_THROWS_AS(negative(half), std::invalid_argument);
        CHECK_THROWS_AS(sqrt(half), std::invalid_argument);
        CHECK_THROWS_AS(sum(half), std::invalid_argument);
        CHECK_THROWS_AS(any(half), std::invalid_argument);
        CHECK_THROWS_WITH_AS(add(half, half),
                             "add(): float16 arrays support storage and casts only; cast to float32 first",
                             std::invalid_argument);

        // A wider operand computes in its own dtype, converting the half operand first.
        const Array single(std::vector<float>{ 0.5f, 0.5f }, Dtype::Float32(), device);
        const Array sumResult = add(half, single);
        CHECK_EQ(sumResult.dtype(), Dtype::Float32());
        CHECK_EQ(sumResult.get<std::vector<float>>(), std::vector<float>{ 1.5f, 2.5f });
        // An 8-bit integer promotes to float16 itself, so true division stays in float16.
        CHECK_THROWS_AS(divide(half, narrow), std::invalid_argument);
        CHECK_EQ(multiply(half, Array(std::vector<int16_t>{ 3, 3 }, Dtype::Int16(), device)).get<std::vector<float>>(),
                 std::vector<float>{ 3.0f, 6.0f });
    }
}
