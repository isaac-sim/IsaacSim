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
 * @brief Tests the IMU models: the ideal IMU, the noisy IMU and the IMU filter.
 */

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/imu/ImuFilter.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

using isaacsim::common::array::Array;

using namespace isaacsim::sensors::models;

namespace
{

constexpr double g_kGravity = 9.81;
constexpr double g_kSqrtHalf = 0.70710678118654752440;

/** The elements of @p values. */
std::vector<double> v(const Array& values)
{
    return values.flatten().get<std::vector<double>>();
}

/** A body at rest with the identity orientation. */
RigidBodyState restingBody()
{
    return RigidBodyState{};
}

/** Checks that @p actual holds @p expected, element by element, to a tolerance. */
void checkNear(const Array& actual, const std::vector<double>& expected)
{
    const std::vector<double> values = v(actual);
    REQUIRE(values.size() == expected.size());
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        CHECK(values[i] == doctest::Approx(expected[i]).epsilon(1e-12).scale(1.0));
    }
}

/** Mean and standard deviation of @p values. */
std::pair<double, double> meanAndStddev(const std::vector<double>& values)
{
    double mean = 0.0;
    for (const double value : values)
    {
        mean += value;
    }
    mean /= static_cast<double>(values.size());
    double variance = 0.0;
    for (const double value : values)
    {
        variance += (value - mean) * (value - mean);
    }
    return { mean, std::sqrt(variance / static_cast<double>(values.size())) };
}

/** The samples of a noisy IMU on a body at rest, stepped @p count times. */
std::vector<ImuSample> restingSamples(const ImuNoise& noise, int count)
{
    NoisyImuModel model(vec3(0.0, 0.0, -g_kGravity), noise);
    std::vector<ImuSample> samples;
    for (int i = 0; i < count; ++i)
    {
        samples.push_back(model.measure(restingBody()));
    }
    return samples;
}

} // namespace

TEST_SUITE("ideal IMU")
{

    TEST_CASE("an IMU at rest reads +g upward and no rotation")
    {
        const ImuModel model(vec3(0.0, 0.0, -g_kGravity));
        const ImuSample sample = model.measure(restingBody());
        checkNear(sample.specificForce, { 0.0, 0.0, g_kGravity });
        checkNear(sample.coordinateAcceleration, { 0.0, 0.0, 0.0 });
        checkNear(sample.angularVelocity, { 0.0, 0.0, 0.0 });
        checkNear(sample.orientation, { 0.0, 0.0, 0.0, 1.0 });
    }

    TEST_CASE("a rotated body reports every output in its own frame, from an unnormalized quaternion")
    {
        const ImuModel model(vec3(0.0, 0.0, -g_kGravity));
        RigidBodyState state;
        // +90 degrees about z, body to world, scaled: the body x axis is the world y axis.
        state.orientation = quat(0.0, 0.0, 2.0, 2.0);
        state.linearAcceleration = vec3(1.0, 2.0, 3.0);
        state.angularVelocity = vec3(0.1, 0.2, 0.3);
        const ImuSample sample = model.measure(state);
        checkNear(sample.coordinateAcceleration, { 2.0, -1.0, 3.0 });
        checkNear(sample.specificForce, { 2.0, -1.0, 3.0 + g_kGravity });
        checkNear(sample.angularVelocity, { 0.2, -0.1, 0.3 });
        checkNear(sample.orientation, { 0.0, 0.0, g_kSqrtHalf, g_kSqrtHalf });
    }

    TEST_CASE("a zero quaternion is read as the identity")
    {
        const ImuModel model(vec3(0.0, 0.0, -g_kGravity));
        RigidBodyState state;
        state.orientation = quat(0.0, 0.0, 0.0, 0.0);
        state.linearAcceleration = vec3(1.0, 2.0, 3.0);
        const ImuSample sample = model.measure(state);
        checkNear(sample.orientation, { 0.0, 0.0, 0.0, 1.0 });
        checkNear(sample.coordinateAcceleration, { 1.0, 2.0, 3.0 });
    }

    TEST_CASE("the IMU model is stateless: a sample follows from one state")
    {
        const ImuModel model(vec3(0.0, 0.0, -g_kGravity));
        RigidBodyState state = restingBody();
        const ImuSample once = model.measure(state);
        CHECK(v(once.specificForce)[2] == doctest::Approx(g_kGravity));
        state.linearAcceleration = vec3(1.0, 2.0, 3.0);
        const ImuSample moved = model.measure(state);
        CHECK(v(moved.specificForce) == std::vector<double>{ 1.0, 2.0, 3.0 + g_kGravity });
        // The earlier state leaves no trace.
        CHECK(v(model.measure(restingBody()).specificForce) == v(once.specificForce));
    }

} // TEST_SUITE

TEST_SUITE("noisy IMU")
{

    TEST_CASE("a noisy IMU with zero standard deviations is the ideal IMU")
    {
        const ImuModel ideal(vec3(0.0, 0.0, -g_kGravity));
        NoisyImuModel noisy(vec3(0.0, 0.0, -g_kGravity), ImuNoise{});
        RigidBodyState state = restingBody();
        for (int i = 0; i < 4; ++i)
        {
            state.linearAcceleration = vec3(0.1 * i, 0.0, -0.2 * i);
            state.angularVelocity = vec3(0.0, 0.3 * i, 0.0);
            const ImuSample a = ideal.measure(state);
            const ImuSample b = noisy.measure(state);
            CHECK(v(a.specificForce) == v(b.specificForce));
            CHECK(v(a.coordinateAcceleration) == v(b.coordinateAcceleration));
            CHECK(v(a.angularVelocity) == v(b.angularVelocity));
            CHECK(v(a.orientation) == v(b.orientation));
        }
    }

    TEST_CASE("a noisy IMU adds zero-mean Gaussian noise with the requested standard deviation")
    {
        ImuNoise noise;
        noise.linearAccelerationStddev = 0.2;
        noise.angularVelocityStddev = 0.05;
        noise.seed = 7;
        const std::vector<ImuSample> samples = restingSamples(noise, 20000);
        REQUIRE(samples.size() == 20000);

        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            std::vector<double> acceleration;
            std::vector<double> rate;
            for (const ImuSample& sample : samples)
            {
                acceleration.push_back(v(sample.specificForce)[axis]);
                rate.push_back(v(sample.angularVelocity)[axis]);
            }
            const auto [accelerationMean, accelerationStddev] = meanAndStddev(acceleration);
            const auto [rateMean, rateStddev] = meanAndStddev(rate);
            // The ideal reading at rest is +g on z and zero elsewhere.
            CHECK(accelerationMean == doctest::Approx(axis == 2 ? g_kGravity : 0.0).epsilon(0.01).scale(1.0));
            CHECK(accelerationStddev == doctest::Approx(0.2).epsilon(0.03));
            CHECK(rateMean == doctest::Approx(0.0).epsilon(0.01).scale(1.0));
            CHECK(rateStddev == doctest::Approx(0.05).epsilon(0.03));
        }
    }

    TEST_CASE("one noise draw per axis serves both linear outputs")
    {
        ImuNoise noise;
        noise.linearAccelerationStddev = 0.3;
        noise.seed = 11;
        NoisyImuModel model(vec3(0.0, 0.0, -g_kGravity), noise);
        RigidBodyState state = restingBody();
        state.linearAcceleration = vec3(1.0, 2.0, 3.0);
        const ImuSample sample = model.measure(state);
        // SpecificForce is CoordinateAcceleration less gravity, with or without noise.
        const std::vector<double> force = v(sample.specificForce);
        const std::vector<double> acceleration = v(sample.coordinateAcceleration);
        CHECK(force[0] == doctest::Approx(acceleration[0]));
        CHECK(force[1] == doctest::Approx(acceleration[1]));
        CHECK(force[2] == doctest::Approx(acceleration[2] + g_kGravity));
        CHECK(acceleration != std::vector<double>{ 1.0, 2.0, 3.0 });
    }

    TEST_CASE("noise leaves the orientation alone and is repeatable from its seed")
    {
        ImuNoise noise;
        noise.linearAccelerationStddev = 0.1;
        noise.angularVelocityStddev = 0.1;
        noise.seed = 42;
        const std::vector<ImuSample> first = restingSamples(noise, 5);
        const std::vector<ImuSample> again = restingSamples(noise, 5);
        noise.seed = 43;
        const std::vector<ImuSample> other = restingSamples(noise, 5);

        REQUIRE(first.size() == 5);
        for (std::size_t i = 0; i < first.size(); ++i)
        {
            CHECK(v(first[i].orientation) == std::vector<double>{ 0, 0, 0, 1 });
            CHECK(v(first[i].specificForce) == v(again[i].specificForce));
            CHECK(v(first[i].angularVelocity) == v(again[i].angularVelocity));
        }
        CHECK(v(first[0].specificForce) != v(other[0].specificForce));
    }

    TEST_CASE("noise scatters the readings around the ideal value without moving it")
    {
        // The mean over many samples of a constant push is still the push.
        ImuNoise noise;
        noise.linearAccelerationStddev = 0.5;
        noise.seed = 1;
        NoisyImuModel model(vec3(0.0, 0.0, -g_kGravity), noise);
        RigidBodyState state = restingBody();
        state.linearAcceleration = vec3(0.0, 0.0, 2.0); // a = 2 m/s^2 upward
        std::vector<double> z;
        for (int i = 0; i < 5000; ++i)
        {
            z.push_back(v(model.measure(state).specificForce)[2]);
        }
        const auto [mean, stddev] = meanAndStddev(z);
        CHECK(mean == doctest::Approx(2.0 + g_kGravity).epsilon(0.01));
        CHECK(stddev == doctest::Approx(0.5).epsilon(0.05));
    }

    TEST_CASE("a noisy IMU refuses a negative or non-finite standard deviation, naming it")
    {
        const Array gravity = vec3(0.0, 0.0, -g_kGravity);
        ImuNoise noise;
        noise.linearAccelerationStddev = -0.1;
        CHECK_THROWS_WITH_AS(NoisyImuModel(gravity, noise), doctest::Contains("-0.1"), std::invalid_argument);
        noise.linearAccelerationStddev = 0.0;
        noise.angularVelocityStddev = std::nan("");
        CHECK_THROWS_WITH_AS(NoisyImuModel(gravity, noise), doctest::Contains("nan"), std::invalid_argument);
        noise.angularVelocityStddev = std::numeric_limits<double>::infinity();
        CHECK_THROWS_AS(NoisyImuModel(gravity, noise), std::invalid_argument);
    }

} // TEST_SUITE

TEST_SUITE("IMU filter")
{

    TEST_CASE("an IMU filter averages the latest samples over its widths")
    {
        ImuFilter filter(ImuFilterWidths{ 3, 1, 2 });
        const std::array<double, 4> expected{ 3.0, 4.5, 6.0, 9.0 };
        for (std::size_t i = 0; i < expected.size(); ++i)
        {
            ImuSample sample;
            sample.specificForce = vec3(3.0 * static_cast<double>(i + 1), 0.0, 0.0);
            sample.coordinateAcceleration = sample.specificForce;
            sample.angularVelocity = vec3(0.0, static_cast<double>(i), 0.0);
            const ImuSample filtered = filter.apply(sample);
            // Width 3 averages what it has until it holds three samples, then the latest three.
            CHECK(v(filtered.specificForce)[0] == doctest::Approx(expected[i]));
            CHECK(v(filtered.coordinateAcceleration)[0] == doctest::Approx(expected[i]));
            // Width 1 passes the sample through.
            CHECK(v(filtered.angularVelocity)[1] == doctest::Approx(static_cast<double>(i)));
        }
    }

    TEST_CASE("an IMU filter forgets its history on reset")
    {
        ImuFilter filter(ImuFilterWidths{ 4, 4, 4 });
        ImuSample sample;
        sample.specificForce = vec3(8.0, 0.0, 0.0);
        (void)filter.apply(sample);
        filter.reset();
        sample.specificForce = vec3(2.0, 0.0, 0.0);
        CHECK(v(filter.apply(sample).specificForce)[0] == doctest::Approx(2.0));
    }

    TEST_CASE("an IMU filter averages an orientation in the hemisphere of the newest sample")
    {
        ImuFilter filter(ImuFilterWidths{ 1, 1, 2 });
        ImuSample first;
        first.orientation = quat(0.0, 0.0, 0.0, 1.0);
        (void)filter.apply(first);
        // -q is the same rotation as q: the two must not cancel.
        ImuSample second;
        second.orientation = quat(0.0, 0.0, 0.0, -1.0);
        const ImuSample filtered = filter.apply(second);
        CHECK(v(filtered.orientation) == std::vector<double>{ 0.0, 0.0, 0.0, -1.0 });

        // Two rotations about x average to the rotation between them, as a unit quaternion.
        ImuFilter between(ImuFilterWidths{ 1, 1, 2 });
        ImuSample a;
        a.orientation = quat(0.0, 0.0, 0.0, 1.0);
        ImuSample b;
        b.orientation = quat(g_kSqrtHalf, 0.0, 0.0, g_kSqrtHalf);
        (void)between.apply(a);
        const std::vector<double> mean = v(between.apply(b).orientation);
        double norm = 0.0;
        for (const double value : mean)
        {
            norm += value * value;
        }
        CHECK(norm == doctest::Approx(1.0));
        // In (x, y, z, w) order: between the identity and the quarter turn about x, so less x than the quarter turn
        // has.
        CHECK(mean[0] > 0.0);
        CHECK(mean[0] < g_kSqrtHalf);
        CHECK(mean[3] > g_kSqrtHalf);
    }

    TEST_CASE("an IMU filter refuses a width below one, naming the widths")
    {
        CHECK_THROWS_WITH_AS(
            ImuFilter(ImuFilterWidths{ 0, 1, 1 }), doctest::Contains("(0, 1, 1)"), std::invalid_argument);
        CHECK_THROWS_AS(ImuFilter(ImuFilterWidths{ 1, -2, 1 }), std::invalid_argument);
        CHECK_THROWS_AS(ImuFilter(ImuFilterWidths{ 1, 1, 0 }), std::invalid_argument);
    }

} // TEST_SUITE
