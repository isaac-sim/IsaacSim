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
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/math/Rotation.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

using isaacsim::common::array::Array;
using isaacsim::common::array::Device;
using isaacsim::common::array::Dtype;
using isaacsim::common::array::Shape;
namespace math = isaacsim::common::math;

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

//! Half the angle of a quarter turn, which is what a quaternion's components carry.
const double g_kQuarterTurnAngle = std::atan(1.0);

//! A quarter turn about Z, ordered `xyzw`.
const std::vector<double> g_kQuarterTurnAboutZ{ 0.0, 0.0, std::sin(g_kQuarterTurnAngle), std::cos(g_kQuarterTurnAngle) };
//! A quarter turn about Y, ordered `xyzw`.
const std::vector<double> g_kQuarterTurnAboutY{ 0.0, std::sin(g_kQuarterTurnAngle), 0.0, std::cos(g_kQuarterTurnAngle) };
//! The identity rotation, ordered `xyzw`.
const std::vector<double> g_kIdentityRotation{ 0.0, 0.0, 0.0, 1.0 };

//! Checks every element of a result against expected values.
void checkClose(const Array& result, const std::vector<double>& expected, double tolerance = 1.0e-12)
{
    // Flattened first: get<std::vector<double>>() takes a 1-D array, and batched results are 2-D.
    const std::vector<double> values = result.toDevice(Device::Cpu()).flatten().get<std::vector<double>>();
    REQUIRE_EQ(values.size(), expected.size());
    for (size_t index = 0; index < expected.size(); ++index)
    {
        CHECK(std::abs(values[index] - expected[index]) <= tolerance);
    }
}

} // namespace

TEST_SUITE("Rotation")
{

    TEST_CASE("normalizeQuaternion()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Scales to unit length and keeps the operand's device")
        {
            Array q(std::vector<double>{ 0.0, 0.0, 0.0, 2.0 }, Dtype::Float64(), device);
            Array result = math::normalizeQuaternion(q);
            CHECK_EQ(result.device(), device);
            CHECK_EQ(result.dtype(), Dtype::Float64());
            checkClose(result, g_kIdentityRotation);
        }

        SUBCASE("A zero quaternion normalizes to the identity, not to NaNs")
        {
            Array q(std::vector<double>{ 0.0, 0.0, 0.0, 0.0 }, Dtype::Float64(), device);
            checkClose(math::normalizeQuaternion(q), g_kIdentityRotation);
        }

        SUBCASE("Batches keep their leading axis")
        {
            Array q(std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 2.0 }, { 0.0, 0.0, 0.0, -3.0 } },
                    Dtype::Float64(), device);
            Array result = math::normalizeQuaternion(q);
            CHECK_EQ(result.shape(), Shape({ 2, 4 }));
            checkClose(result, { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0 });
        }
    }

    TEST_CASE("multiplyQuaternions()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Composition does not commute")
        {
            Array z(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array y(g_kQuarterTurnAboutY, Dtype::Float64(), device);
            const std::vector<double> forward =
                math::multiplyQuaternions(z, y).toDevice(Device::Cpu()).flatten().get<std::vector<double>>();
            const std::vector<double> reverse =
                math::multiplyQuaternions(y, z).toDevice(Device::Cpu()).flatten().get<std::vector<double>>();
            CHECK_NE(forward, reverse);
        }

        SUBCASE("The right operand applies first")
        {
            // Rotating +X by (Z after Y) must match rotating it by Y and then by Z.
            Array z(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array y(g_kQuarterTurnAboutY, Dtype::Float64(), device);
            Array probe(std::vector<double>{ 1.0, 0.0, 0.0 }, Dtype::Float64(), device);
            Array composed = math::rotateByQuaternion(math::multiplyQuaternions(z, y), probe);
            Array stepwise = math::rotateByQuaternion(z, math::rotateByQuaternion(y, probe));
            checkClose(composed, stepwise.toDevice(Device::Cpu()).flatten().get<std::vector<double>>(), 1.0e-12);
        }

        SUBCASE("The identity leaves a rotation unchanged")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array identity(g_kIdentityRotation, Dtype::Float64(), device);
            checkClose(math::multiplyQuaternions(q, identity), g_kQuarterTurnAboutZ);
        }
    }

    TEST_CASE("rotateByQuaternion() and rotateByQuaternionInverse()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("A quarter turn about Z takes +X onto +Y")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array v(std::vector<double>{ 1.0, 0.0, 0.0 }, Dtype::Float64(), device);
            checkClose(math::rotateByQuaternion(q, v), { 0.0, 1.0, 0.0 });
        }

        SUBCASE("The inverse undoes the rotation")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array v(std::vector<double>{ 0.3, -0.7, 1.1 }, Dtype::Float64(), device);
            checkClose(math::rotateByQuaternionInverse(q, math::rotateByQuaternion(q, v)), { 0.3, -0.7, 1.1 });
        }

        SUBCASE("An unnormalized quaternion rotates as its unit form does")
        {
            Array unit(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            std::vector<double> scaled = g_kQuarterTurnAboutZ;
            for (double& component : scaled)
            {
                component *= 5.0;
            }
            Array v(std::vector<double>{ 1.0, 2.0, 3.0 }, Dtype::Float64(), device);
            checkClose(math::rotateByQuaternion(Array(scaled, Dtype::Float64(), device), v),
                       math::rotateByQuaternion(unit, v).toDevice(Device::Cpu()).flatten().get<std::vector<double>>());
        }

        SUBCASE("One quaternion broadcasts across a batch of vectors")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array v(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 }, { 0.0, 1.0, 0.0 } }, Dtype::Float64(), device);
            Array result = math::rotateByQuaternion(q, v);
            CHECK_EQ(result.shape(), Shape({ 2, 3 }));
            checkClose(result, { 0.0, 1.0, 0.0, -1.0, 0.0, 0.0 });
        }

        SUBCASE("One vector broadcasts across a batch of quaternions")
        {
            Array q(std::vector<std::vector<double>>{ g_kQuarterTurnAboutZ, g_kIdentityRotation }, Dtype::Float64(),
                    device);
            Array v(std::vector<double>{ 1.0, 0.0, 0.0 }, Dtype::Float64(), device);
            Array result = math::rotateByQuaternion(q, v);
            CHECK_EQ(result.shape(), Shape({ 2, 3 }));
            checkClose(result, { 0.0, 1.0, 0.0, 1.0, 0.0, 0.0 });
            checkClose(math::rotateByQuaternionInverse(q, v), { 0.0, -1.0, 0.0, 1.0, 0.0, 0.0 });
        }
    }

    TEST_CASE("One quaternion broadcasts through the binary quaternion operations")
    {
        // Exercises both broadcast directions of multiplyQuaternions() and dotQuaternions(): the
        // batch operand alone would leave the single-operand index path untested.
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        Array single(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
        Array batch(
            std::vector<std::vector<double>>{ g_kQuarterTurnAboutZ, g_kIdentityRotation }, Dtype::Float64(), device);
        // A quarter turn about Z composed with itself is a half turn about Z; composed with the
        // identity it is unchanged, in either order.
        const std::vector<double> expected{
            0.0, 0.0, 1.0, 0.0, 0.0, 0.0, std::sin(g_kQuarterTurnAngle), std::cos(g_kQuarterTurnAngle)
        };

        SUBCASE("multiplyQuaternions() broadcasts either operand")
        {
            Array left = math::multiplyQuaternions(single, batch);
            CHECK_EQ(left.shape(), Shape({ 2, 4 }));
            checkClose(left, expected);
            checkClose(math::multiplyQuaternions(batch, single), expected);
        }

        SUBCASE("dotQuaternions() broadcasts either operand")
        {
            Array left = math::dotQuaternions(single, batch);
            CHECK_EQ(left.shape(), Shape({ 2 }));
            checkClose(left, { 1.0, std::cos(g_kQuarterTurnAngle) });
            checkClose(math::dotQuaternions(batch, single), { 1.0, std::cos(g_kQuarterTurnAngle) });
        }
    }

    TEST_CASE("dotQuaternions()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("A quaternion against itself is its squared norm")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            CHECK(std::abs(math::dotQuaternions(q, q).toDevice(Device::Cpu()).item<double>() - 1.0) <= 1.0e-12);
        }

        SUBCASE("A quaternion against its negation is negative")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            Array negated = isaacsim::common::array::negative(q);
            CHECK(math::dotQuaternions(q, negated).toDevice(Device::Cpu()).item<double>() < 0.0);
        }
    }

    TEST_CASE("native rotation operations read broadcast views with their logical strides")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);
        const double half = std::sqrt(0.5);
        // A quarter turn about z in each component order; composing two gives a half turn about z.
        const struct
        {
            std::string format;
            std::vector<double> quarterTurn;
            std::vector<double> halfTurn;
        } cases[] = { { "xyzw", { 0, 0, half, half }, { 0, 0, 1, 0 } }, { "wxyz", { half, 0, 0, half }, { 0, 0, 0, 1 } } };
        for (const auto& [format, quarterTurn, halfTurn] : cases)
        {
            CAPTURE(format);
            const Array source(quarterTurn, Dtype::Float64(), device);
            const Array broadcast = source.broadcastTo({ 3, 4 });
            REQUIRE_FALSE(broadcast.isContiguous());
            const Array result = math::normalizeQuaternion(broadcast, format);
            CHECK_EQ(result.shape(), Shape({ 3, 4 }));
            CHECK_EQ(result.device(), device);
            std::vector<double> quarterTurns;
            std::vector<double> halfTurns;
            for (int row = 0; row < 3; ++row)
            {
                quarterTurns.insert(quarterTurns.end(), quarterTurn.begin(), quarterTurn.end());
                halfTurns.insert(halfTurns.end(), halfTurn.begin(), halfTurn.end());
            }
            checkClose(result, quarterTurns);
            checkClose(math::multiplyQuaternions(broadcast, source, format), halfTurns);
            const Array x(std::vector<double>{ 1, 0, 0 }, Dtype::Float64(), device);
            checkClose(math::rotateByQuaternion(broadcast, x, format), { 0, 1, 0, 0, 1, 0, 0, 1, 0 });
        }
    }

    TEST_CASE("native rotation operations read strided views with their logical strides")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);
        // Columns of a (4, 2) array, transposed into two quaternion rows that are not adjacent in memory.
        // Distinct components make any misread or permuted element visible.
        const Array columns(
            std::vector<std::vector<double>>{ { 1, 5 }, { 2, 6 }, { 3, 7 }, { 4, 8 } }, Dtype::Float64(), device);
        const Array strided = isaacsim::common::array::transpose(columns);
        REQUIRE_FALSE(strided.isContiguous());
        const Array result = math::normalizeQuaternion(strided);
        CHECK_EQ(result.shape(), Shape({ 2, 4 }));
        CHECK_EQ(result.device(), device);
        const double first = std::sqrt(30.0);
        const double second = std::sqrt(174.0);
        checkClose(
            result, { 1 / first, 2 / first, 3 / first, 4 / first, 5 / second, 6 / second, 7 / second, 8 / second });
        checkClose(math::dotQuaternions(strided, strided), { 30, 174 });
        // Pair the strided rows with a contiguous operand so each row meets its own counterpart.
        const Array contiguous(
            std::vector<std::vector<double>>{ { 1, 0, 0, 0 }, { 0, 0, 0, 1 } }, Dtype::Float64(), device);
        checkClose(math::dotQuaternions(strided, contiguous), { 1, 8 });
        checkClose(math::dotQuaternions(contiguous, strided), { 1, 8 });
        // Rotation reads every component in place, so compare it with a contiguous host copy in both orders.
        const Array copy = strided.toDevice(Device::Cpu()).contiguous();
        const Array x(std::vector<double>{ 1, 0, 0 }, Dtype::Float64(), device);
        const Array hostX(std::vector<double>{ 1, 0, 0 }, Dtype::Float64(), Device::Cpu());
        for (const std::string format : { "xyzw", "wxyz" })
        {
            CAPTURE(format);
            checkClose(math::rotateByQuaternion(strided, x, format),
                       math::rotateByQuaternion(copy, hostX, format).flatten().get<std::vector<double>>());
        }
    }

    TEST_CASE("dotQuaternions preserves batch shape, broadcasting and empty batches")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);
        const Array identity(g_kIdentityRotation, Dtype::Float64(), device);
        const Array batch(
            std::vector<std::vector<double>>{ g_kIdentityRotation, { 0, 0, 0, -2 } }, Dtype::Float64(), device);
        const Array result = math::dotQuaternions(batch, identity);
        CHECK_EQ(result.device(), device);
        CHECK_EQ(result.dtype(), Dtype::Float64());
        CHECK_EQ(result.shape(), Shape({ 2 }));
        checkClose(result, { 1, -2 });
        checkClose(math::dotQuaternions(batch, batch), { 1, 4 });
        const Array empty = isaacsim::common::array::take(batch, std::vector<int64_t>{}, 0);
        const Array emptyResult = math::dotQuaternions(empty, identity);
        CHECK_EQ(emptyResult.shape(), Shape({ 0 }));
        CHECK_EQ(emptyResult.device(), device);
        CHECK_EQ(emptyResult.dtype(), Dtype::Float64());
    }

    TEST_CASE("averageQuaternions()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Averaging one rotation returns it")
        {
            Array q(std::vector<std::vector<double>>{ g_kQuarterTurnAboutZ }, Dtype::Float64(), device);
            checkClose(math::averageQuaternions(q), g_kQuarterTurnAboutZ);
        }

        SUBCASE("Signs are aligned, so a quaternion and its negation do not cancel")
        {
            std::vector<double> negated = g_kQuarterTurnAboutZ;
            for (double& component : negated)
            {
                component = -component;
            }
            Array window(std::vector<std::vector<double>>{ g_kQuarterTurnAboutZ, negated }, Dtype::Float64(), device);
            // Without alignment this sums to zero and normalizes to the identity.
            checkClose(math::averageQuaternions(window), g_kQuarterTurnAboutZ);
        }

        SUBCASE("The mean of a window lies between its ends")
        {
            Array window(std::vector<std::vector<double>>{ g_kIdentityRotation, g_kQuarterTurnAboutZ },
                         Dtype::Float64(), device);
            Array mean = math::averageQuaternions(window);
            const double toIdentity = math::dotQuaternions(mean, Array(g_kIdentityRotation, Dtype::Float64(), device))
                                          .toDevice(Device::Cpu())
                                          .item<double>();
            const double toQuarter = math::dotQuaternions(mean, Array(g_kQuarterTurnAboutZ, Dtype::Float64(), device))
                                         .toDevice(Device::Cpu())
                                         .item<double>();
            CHECK(std::abs(toIdentity - toQuarter) <= 1.0e-12);
        }
    }

    TEST_CASE("conjugateQuaternion() and inverseQuaternion()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("The conjugate negates the vector part and keeps the scalar")
        {
            Array q(std::vector<double>{ 0.1, 0.2, 0.3, 0.4 }, Dtype::Float64(), device);
            checkClose(math::conjugateQuaternion(q), { -0.1, -0.2, -0.3, 0.4 });
        }

        SUBCASE("For a unit quaternion the inverse is the conjugate")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), device);
            checkClose(math::inverseQuaternion(q),
                       math::conjugateQuaternion(q).toDevice(Device::Cpu()).flatten().get<std::vector<double>>());
        }

        SUBCASE("An unnormalized quaternion still inverts to something that undoes it")
        {
            Array q(std::vector<double>{ 0.0, 0.0, 2.0, 2.0 }, Dtype::Float64(), device);
            checkClose(math::multiplyQuaternions(q, math::inverseQuaternion(q)), g_kIdentityRotation, 1.0e-12);
        }

        SUBCASE("A zero quaternion inverts to the identity rather than dividing by zero")
        {
            Array q(std::vector<double>{ 0.0, 0.0, 0.0, 0.0 }, Dtype::Float64(), device);
            checkClose(math::inverseQuaternion(q), g_kIdentityRotation);
        }
    }

    TEST_CASE("Empty batches")
    {
        // Runs on CUDA too: an empty batch is the one input where the device path would read off
        // the end of the operand rather than simply computing the wrong answer. averageQuaternions'
        // kernel reads row 0 unconditionally, so the host guard is what keeps it from launching at
        // all, and the per-row kernels rely on their own count == 0 early return to avoid a
        // zero-block launch.
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("An empty batch averages to the identity rather than reading off the end")
        {
            Array none = isaacsim::common::array::take(
                Array(std::vector<std::vector<double>>{ g_kIdentityRotation }, Dtype::Float64(), device),
                std::vector<int64_t>{}, 0);
            REQUIRE_EQ(none.shape(), Shape({ 0, 4 }));
            checkClose(math::averageQuaternions(none), g_kIdentityRotation);
            checkClose(math::averageQuaternions(none, "wxyz"), { 1.0, 0.0, 0.0, 0.0 });
        }

        SUBCASE("The element-wise operations return a well-formed empty result")
        {
            Array none = isaacsim::common::array::take(
                Array(std::vector<std::vector<double>>{ g_kIdentityRotation }, Dtype::Float64(), device),
                std::vector<int64_t>{}, 0);
            CHECK_EQ(math::normalizeQuaternion(none).shape(), Shape({ 0, 4 }));
            CHECK_EQ(math::conjugateQuaternion(none).shape(), Shape({ 0, 4 }));
            CHECK_EQ(math::inverseQuaternion(none).shape(), Shape({ 0, 4 }));
            CHECK_EQ(math::multiplyQuaternions(none, none).shape(), Shape({ 0, 4 }));
            CHECK_EQ(math::dotQuaternions(none, none).shape(), Shape({ 0 }));
        }
    }

    TEST_CASE("averageQuaternions() weighs rotations, not magnitudes")
    {
        // Runs on CUDA too: these are the only cases that reach the average kernel's per-row
        // normalization and its zero-reference branch. Every row the large-batch parity case builds
        // is already unit length and non-zero, so neither branch is covered there.
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("Scaling an element does not pull the mean toward it")
        {
            std::vector<double> scaled = g_kQuarterTurnAboutZ;
            for (double& component : scaled)
            {
                component *= 5.0;
            }
            Array unitPair(std::vector<std::vector<double>>{ g_kIdentityRotation, g_kQuarterTurnAboutZ },
                           Dtype::Float64(), device);
            Array scaledPair(std::vector<std::vector<double>>{ g_kIdentityRotation, scaled }, Dtype::Float64(), device);
            checkClose(math::averageQuaternions(scaledPair),
                       math::averageQuaternions(unitPair).flatten().get<std::vector<double>>(), 1.0e-12);
        }

        SUBCASE("A zero first element does not disable the sign alignment")
        {
            std::vector<double> negated = g_kQuarterTurnAboutZ;
            for (double& component : negated)
            {
                component = -component;
            }
            Array window(std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 0.0 }, g_kQuarterTurnAboutZ, negated },
                         Dtype::Float64(), device);
            // The zero element normalizes to the identity; the other two must not cancel each other.
            Array mean = math::averageQuaternions(window);
            CHECK(std::abs(
                      math::dotQuaternions(mean, Array(g_kQuarterTurnAboutZ, Dtype::Float64(), device)).item<double>()) >
                  0.5);
        }
    }

    TEST_CASE("Shape validation")
    {
        SUBCASE("A trailing axis that is not four is rejected")
        {
            Array wrong(std::vector<double>{ 1.0, 2.0, 3.0 }, Dtype::Float64(), Device::Cpu());
            CHECK_THROWS_AS(math::normalizeQuaternion(wrong), std::invalid_argument);
        }

        SUBCASE("Operands on different devices are rejected")
        {
            if (Device::Cuda().isAvailable())
            {
                Array host(g_kIdentityRotation, Dtype::Float64(), Device::Cpu());
                Array deviceSide(g_kIdentityRotation, Dtype::Float64(), Device::Cuda());
                CHECK_THROWS_AS(math::multiplyQuaternions(host, deviceSide), std::invalid_argument);
            }
        }

        SUBCASE("Batches that neither match nor broadcast are rejected")
        {
            Array three(std::vector<std::vector<double>>{ g_kIdentityRotation, g_kIdentityRotation, g_kIdentityRotation },
                        Dtype::Float64(), Device::Cpu());
            Array two(std::vector<std::vector<double>>{ g_kIdentityRotation, g_kIdentityRotation }, Dtype::Float64(),
                      Device::Cpu());
            CHECK_THROWS_AS(math::multiplyQuaternions(three, two), std::invalid_argument);
        }
    }

    TEST_CASE("rotationFormat")
    {
        // Same rotation as g_kQuarterTurnAboutZ, reordered scalar-first.
        const std::vector<double> quarterTurnAboutZWxyz{ std::cos(g_kQuarterTurnAngle), 0.0, 0.0,
                                                         std::sin(g_kQuarterTurnAngle) };

        SUBCASE("wxyz round-trips through the quaternion-valued functions")
        {
            Array q(quarterTurnAboutZWxyz, Dtype::Float64(), Device::Cpu());
            checkClose(math::normalizeQuaternion(q, "wxyz"), quarterTurnAboutZWxyz);
            checkClose(math::conjugateQuaternion(q, "wxyz"),
                       { std::cos(g_kQuarterTurnAngle), 0.0, 0.0, -std::sin(g_kQuarterTurnAngle) });
            // Composing two quarter turns about Z gives a half turn about Z: wxyz {0, 0, 0, 1}.
            checkClose(math::multiplyQuaternions(q, q, "wxyz"), { 0.0, 0.0, 0.0, 1.0 });
        }

        SUBCASE("rotateByQuaternion() accepts a wxyz quaternion")
        {
            Array q(quarterTurnAboutZWxyz, Dtype::Float64(), Device::Cpu());
            Array v(std::vector<double>{ 1.0, 0.0, 0.0 }, Dtype::Float64(), Device::Cpu());
            checkClose(math::rotateByQuaternion(q, v, "wxyz"), { 0.0, 1.0, 0.0 });
        }

        SUBCASE("dotQuaternions() does not depend on which supported format both operands share")
        {
            Array xyzw(g_kQuarterTurnAboutZ, Dtype::Float64(), Device::Cpu());
            Array wxyz(quarterTurnAboutZWxyz, Dtype::Float64(), Device::Cpu());
            CHECK(std::abs(math::dotQuaternions(xyzw, xyzw).item<double>() -
                           math::dotQuaternions(wxyz, wxyz, "wxyz").item<double>()) <= 1.0e-12);
        }

        SUBCASE("An unsupported format is rejected")
        {
            Array q(g_kQuarterTurnAboutZ, Dtype::Float64(), Device::Cpu());
            CHECK_THROWS_AS(math::normalizeQuaternion(q, "zyxw"), std::invalid_argument);
        }
    }

    TEST_CASE("rotationFormat on Device::Cuda()")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // Same rotation as g_kQuarterTurnAboutZ, reordered scalar-first.
        const std::vector<double> quarterTurnAboutZWxyz{ std::cos(g_kQuarterTurnAngle), 0.0, 0.0,
                                                         std::sin(g_kQuarterTurnAngle) };

        SUBCASE("wxyz reorders through array::take() on the operand's own device")
        {
            Array q(quarterTurnAboutZWxyz, Dtype::Float64(), device);
            checkClose(math::normalizeQuaternion(q, "wxyz"), quarterTurnAboutZWxyz);
            checkClose(math::conjugateQuaternion(q, "wxyz"),
                       { std::cos(g_kQuarterTurnAngle), 0.0, 0.0, -std::sin(g_kQuarterTurnAngle) });
            // Composing two quarter turns about Z gives a half turn about Z: wxyz {0, 0, 0, 1}.
            checkClose(math::multiplyQuaternions(q, q, "wxyz"), { 0.0, 0.0, 0.0, 1.0 });
        }

        SUBCASE("rotateByQuaternion() accepts a wxyz quaternion on the operand's own device")
        {
            Array q(quarterTurnAboutZWxyz, Dtype::Float64(), device);
            Array v(std::vector<double>{ 1.0, 0.0, 0.0 }, Dtype::Float64(), device);
            checkClose(math::rotateByQuaternion(q, v, "wxyz"), { 0.0, 1.0, 0.0 });
        }

        SUBCASE("averageQuaternions() reorders a wxyz batch on the operand's own device")
        {
            std::vector<double> negatedWxyz = quarterTurnAboutZWxyz;
            for (double& component : negatedWxyz)
            {
                component = -component;
            }
            // Without sign alignment this sums to zero and normalizes to the identity.
            Array window(
                std::vector<std::vector<double>>{ quarterTurnAboutZWxyz, negatedWxyz }, Dtype::Float64(), device);
            checkClose(math::averageQuaternions(window, "wxyz"), quarterTurnAboutZWxyz);
        }
    }

    TEST_CASE("Operands the CUDA path has to convert before launching")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        SUBCASE("A non-contiguous view is made contiguous rather than read with the wrong stride")
        {
            // transpose() returns a strided view without copying, so transposing a (4, N) array
            // yields a genuinely non-contiguous (N, 4) quaternion batch -- the one input the
            // contiguous() call in the CUDA prepare step is there for.
            Array columns(
                std::vector<std::vector<double>>{
                    { 0.0, 0.0, 0.0, 1.0 }, { 0.0, 0.0, 0.0, 0.0 }, { 1.0, 0.0, 0.0, 0.0 }, { 0.0, 1.0, 1.0, 0.0 } },
                Dtype::Float64(), device);
            Array strided = isaacsim::common::array::transpose(columns);
            REQUIRE_EQ(strided.shape(), Shape({ 4, 4 }));
            REQUIRE_FALSE(strided.isContiguous());
            checkClose(
                math::normalizeQuaternion(strided),
                math::normalizeQuaternion(strided.toDevice(Device::Cpu()).contiguous()).flatten().get<std::vector<double>>());
            checkClose(math::multiplyQuaternions(strided, strided),
                       math::multiplyQuaternions(
                           strided.toDevice(Device::Cpu()).contiguous(), strided.toDevice(Device::Cpu()).contiguous())
                           .flatten()
                           .get<std::vector<double>>());
        }

        SUBCASE("A float32 batch is cast to float64 on the operand's own device")
        {
            // Every other case here is already float64, so the toDtype() in the CUDA prepare step
            // is otherwise a no-op and never exercised on device.
            const std::vector<std::vector<float>> rows{ { 0.0f, 0.0f, 3.0f, 4.0f }, { 0.0f, 0.0f, 0.0f, 2.0f } };
            Array single(rows, Dtype::Float32(), device);
            Array host(rows, Dtype::Float32(), Device::Cpu());
            checkClose(math::normalizeQuaternion(single),
                       math::normalizeQuaternion(host).flatten().get<std::vector<double>>(), 1.0e-7);
            checkClose(math::multiplyQuaternions(single, single),
                       math::multiplyQuaternions(host, host).flatten().get<std::vector<double>>(), 1.0e-7);
            checkClose(math::averageQuaternions(single),
                       math::averageQuaternions(host).flatten().get<std::vector<double>>(), 1.0e-7);
        }
    }

    TEST_CASE("Large batches")
    {
        auto device = GENERATE(Device::Cpu(), Device::Cuda());
        SKIP_IF_CUDA_UNAVAILABLE(device);

        // Large enough to span multiple CUDA thread blocks (256 threads/block) for the per-row
        // kernels, and multiple grid-stride iterations of averageQuaternions' single-block
        // reduction. Angle varies per row so no two rows collapse to the same value, which would
        // hide an indexing bug (e.g. every thread reading row 0).
        constexpr size_t batchSize = 777;
        std::vector<std::vector<double>> rotations;
        std::vector<std::vector<double>> vectors;
        rotations.reserve(batchSize);
        vectors.reserve(batchSize);
        for (size_t i = 0; i < batchSize; ++i)
        {
            const double angle = static_cast<double>(i) * 0.01;
            rotations.push_back({ 0.0, 0.0, std::sin(angle), std::cos(angle) });
            vectors.push_back({ 1.0, 0.0, 0.0 });
        }
        Array q(rotations, Dtype::Float64(), device);
        Array qCpu(rotations, Dtype::Float64(), Device::Cpu());
        Array v(vectors, Dtype::Float64(), device);
        Array vCpu(vectors, Dtype::Float64(), Device::Cpu());

        SUBCASE("normalizeQuaternion() matches the host for every row")
        {
            checkClose(
                math::normalizeQuaternion(q), math::normalizeQuaternion(qCpu).flatten().get<std::vector<double>>());
        }

        SUBCASE("multiplyQuaternions() matches the host for every row")
        {
            checkClose(math::multiplyQuaternions(q, q),
                       math::multiplyQuaternions(qCpu, qCpu).flatten().get<std::vector<double>>());
        }

        SUBCASE("rotateByQuaternion() matches the host for every row")
        {
            checkClose(math::rotateByQuaternion(q, v),
                       math::rotateByQuaternion(qCpu, vCpu).flatten().get<std::vector<double>>());
        }

        SUBCASE("rotateByQuaternionInverse() matches the host for every row")
        {
            // Separate from rotateByQuaternion(): the kernel's inverse branch negates the vector
            // part after normalizing, and a single-row case cannot catch that ordering drifting.
            checkClose(math::rotateByQuaternionInverse(q, v),
                       math::rotateByQuaternionInverse(qCpu, vCpu).flatten().get<std::vector<double>>());
        }

        SUBCASE("dotQuaternions() matches the host for every row")
        {
            checkClose(math::dotQuaternions(q, q), math::dotQuaternions(qCpu, qCpu).flatten().get<std::vector<double>>());
        }

        SUBCASE("averageQuaternions() matches the host, exercising the grid-stride reduction")
        {
            checkClose(math::averageQuaternions(q), math::averageQuaternions(qCpu).flatten().get<std::vector<double>>());
        }
    }
}
