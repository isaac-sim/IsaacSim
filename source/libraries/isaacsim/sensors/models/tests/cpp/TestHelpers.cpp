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

/**
 * @file
 * @brief Tests the helpers that the measurement models share: seeds, noise, body states, specific force and joint
 * states.
 */

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/sensors/models/Noise.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>
#include <isaacsim/sensors/models/joint_state/JointStateSample.hpp>

#include <cmath>
#include <limits>
#include <optional>
#include <vector>

using isaacsim::common::array::Array;
using isaacsim::common::array::transpose;

using namespace isaacsim::sensors::models;

TEST_CASE("sensorSeed mixes the path into the seed")
{
    CHECK(sensorSeed(1, "/World/A") == sensorSeed(1, "/World/A"));
    CHECK(sensorSeed(1, "/World/A") != sensorSeed(1, "/World/B"));
    CHECK(sensorSeed(1, "/World/A") != sensorSeed(2, "/World/A"));
    // FNV-1a of the empty path is the offset basis xor the seed.
    CHECK(sensorSeed(0, "") == 14695981039346656037ull);
}

TEST_CASE("GaussianNoise repeats for a seed, scales with the standard deviation and continues when copied")
{
    GaussianNoise first(7);
    GaussianNoise second(7);
    CHECK(first.next(1.0) == second.next(1.0));
    CHECK(first.next(0.0) == 0.0);

    GaussianNoise unit(3);
    GaussianNoise scaled(3);
    CHECK(scaled.next(4.0) == doctest::Approx(4.0 * unit.next(1.0)));

    GaussianNoise original(9);
    original.next(1.0);
    GaussianNoise copy = original;
    CHECK(copy.next(1.0) == original.next(1.0));
}

TEST_CASE("isValidStddev accepts zero and positive finite values only")
{
    CHECK(isValidStddev(0.0));
    CHECK(isValidStddev(0.5));
    CHECK_FALSE(isValidStddev(-0.1));
    CHECK_FALSE(isValidStddev(std::numeric_limits<double>::infinity()));
    CHECK_FALSE(isValidStddev(std::nan("")));
}

TEST_CASE("isUsable rejects a non-finite component and a zero orientation")
{
    RigidBodyState state;
    CHECK(isUsable(state));
    state.linearVelocity = vec3(0.0, std::nan(""), 0.0);
    CHECK_FALSE(isUsable(state));
    state = RigidBodyState{};
    state.angularVelocity = vec3(0.0, 0.0, std::numeric_limits<double>::infinity());
    CHECK_FALSE(isUsable(state));
    state = RigidBodyState{};
    state.linearAcceleration = vec3(std::nan(""), 0.0, 0.0);
    CHECK_FALSE(isUsable(state));
    state = RigidBodyState{};
    state.orientation = quat(0.0, 0.0, 0.0, 0.0);
    CHECK_FALSE(isUsable(state));
}

TEST_CASE("allFinite checks every element of float64 CPU data, of a strided view and of other element types")
{
    CHECK(allFinite(Array(std::vector<double>{ 0.0, -1.0, 2.0 })));
    CHECK_FALSE(allFinite(Array(std::vector<double>{ 0.0, std::numeric_limits<double>::quiet_NaN(), 2.0 })));
    CHECK_FALSE(allFinite(Array(std::vector<double>{ std::numeric_limits<double>::infinity() })));
    CHECK(allFinite(Array(std::vector<double>{})));

    // A column of [[1, nan], [2, 3]] is a strided view that leaves the NaN out: it is finite.
    const Array matrix = Array(std::vector<double>{ 1.0, std::nan(""), 2.0, 3.0 }).reshape({ 2, 2 });
    const Array column = transpose(matrix).at(0);
    REQUIRE_FALSE(column.isContiguous());
    CHECK(column.get<std::vector<double>>() == std::vector<double>{ 1.0, 2.0 });
    CHECK(allFinite(column));
    CHECK_FALSE(allFinite(transpose(matrix).at(1)));

    CHECK(allFinite(Array(std::vector<float>{ 1.0f, 2.0f })));
    CHECK_FALSE(allFinite(Array(std::vector<float>{ 1.0f, std::numeric_limits<float>::infinity() })));
}

TEST_CASE("specificForce is the acceleration less gravity")
{
    const auto force = specificForce(vec3(0.0, 0.5, -2.0), vec3(0.0, 0.0, -9.81)).flatten().get<std::vector<double>>();
    CHECK(force[0] == doctest::Approx(0.0));
    CHECK(force[1] == doctest::Approx(0.5));
    CHECK(force[2] == doctest::Approx(-2.0 + 9.81));
    // Free fall reports gravity as the acceleration, which reads zero.
    CHECK(specificForce(vec3(0.0, 0.0, -9.81), vec3(0.0, 0.0, -9.81)).flatten().get<std::vector<double>>() ==
          std::vector<double>{ 0.0, 0.0, 0.0 });
}

TEST_SUITE("joint state")
{

    TEST_CASE("JointStateSample::isUsable accepts a joint state with one finite value of each kind for every DOF")
    {
        const JointStateSample state{ Array(std::vector<double>{ 0.0, 1.0, -2.0 }),
                                      Array(std::vector<double>{ 0.5, 0.0, 0.0 }),
                                      Array(std::vector<double>{ 10.0, 0.0, -3.0 }) };
        CHECK(state.isUsable(3));
    }

    TEST_CASE("JointStateSample::isUsable rejects a joint state with the wrong number of values")
    {
        const Array three(std::vector<double>{ 0.0, 1.0, 2.0 });
        CHECK_FALSE(JointStateSample{ three, three, three }.isUsable(2));
        CHECK_FALSE(JointStateSample{ three, three, Array(std::vector<double>{ 0.0, 1.0 }) }.isUsable(3));
        CHECK_FALSE(JointStateSample{ Array(std::vector<double>{}), three, three }.isUsable(3));
    }

    TEST_CASE("JointStateSample::isUsable rejects a non-finite value in any member")
    {
        const Array fine(std::vector<double>{ 0.0, 1.0, 2.0 });
        const Array nan(std::vector<double>{ 0.0, std::numeric_limits<double>::quiet_NaN(), 2.0 });
        const Array infinite(std::vector<double>{ std::numeric_limits<double>::infinity(), 1.0, 2.0 });
        CHECK_FALSE(JointStateSample{ nan, fine, fine }.isUsable(3));
        CHECK_FALSE(JointStateSample{ fine, infinite, fine }.isUsable(3));
        CHECK_FALSE(JointStateSample{ fine, fine, nan }.isUsable(3));
    }

    TEST_CASE("JointStateSample::isUsable also checks a member that is not float64 data on the CPU")
    {
        // float32 data is copied to the host before it is checked.
        const Array fine(std::vector<float>{ 0.0f, 1.0f, 2.0f });
        const Array nan(std::vector<float>{ 0.0f, std::numeric_limits<float>::quiet_NaN(), 2.0f });
        CHECK(JointStateSample{ fine, fine, fine }.isUsable(3));
        CHECK_FALSE(JointStateSample{ fine, nan, fine }.isUsable(3));
    }

    TEST_CASE("JointStateSample::isUsable checks the positions and the velocities of a sample without efforts")
    {
        // An engine that does not serve projected joint forces gives a sample with no efforts.
        const Array fine(std::vector<double>{ 0.0, 1.0, 2.0 });
        const Array nan(std::vector<double>{ 0.0, std::numeric_limits<double>::quiet_NaN(), 2.0 });
        CHECK(JointStateSample{ fine, fine, std::nullopt }.isUsable(3));
        CHECK_FALSE(JointStateSample{ fine, fine, std::nullopt }.isUsable(2));
        CHECK_FALSE(JointStateSample{ nan, fine, std::nullopt }.isUsable(3));
        CHECK_FALSE(JointStateSample{ fine, nan, std::nullopt }.isUsable(3));
    }

} // TEST_SUITE
