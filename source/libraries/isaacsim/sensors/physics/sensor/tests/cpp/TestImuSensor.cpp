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
 * @brief Tests how the IMU sensor reads its rigid body through a mock simulation data context.
 */

#include "isaacsim/sensors/models/RigidBodyState.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/integration/testing/MockSimulationData.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>

#include <chrono>
#include <cstddef>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

using namespace isaacsim::sensors::physics::sensor;
using namespace isaacsim::sensors::interfaces;
using namespace isaacsim::sensors::models;
using isaacsim::common::interfaces::StatusCode;
using isaacsim::common::interfaces::StatusError;
using isaacsim::sensors::integration::testing::MockSimulationData;

using isaacsim::common::interfaces::Duration;
namespace
{

const char* const g_kSchema = "IsaacImuSensorAPI";

std::shared_ptr<MockSimulationData> makeWorld()
{
    auto context = std::make_shared<MockSimulationData>();
    context->addBody("/World/A/Imu", RigidBodyState{ quat(0.0, 0.0, 0.0, 1.0), vec3(0.0, 0.0, -1.0),
                                                     vec3(0.0, 0.0, 0.5), vec3(0.0, 0.0, -9.5) });
    context->addBody("/World/B/Imu", RigidBodyState{ quat(0.0, 0.0, 1.0, 0.0), vec3(2.0, 0.0, 0.0),
                                                     vec3(0.0, 0.25, 0.0), vec3(1.0, 0.0, 0.0) });
    return context;
}

/** Creates an IMU sensor, with no gravity, on the IMU prim at @p path. */
std::unique_ptr<Sensor> makeSensor(const std::shared_ptr<MockSimulationData>& context, const std::string& path)
{
    static const Imu s_kModel(vec3(0.0, 0.0, 0.0), g_kSchema);
    return s_kModel.create(context, SensorSpec{ "/Render/Product", { path } });
}

std::vector<double> tensorOf(const Sample& sample, const std::string& name)
{
    for (const SampleTensor& tensor : sample.tensors)
    {
        if (tensor.name == name)
        {
            return tensor.values.get<std::vector<double>>();
        }
    }
    FAIL("the sample has no tensor named " << name);
    return {};
}

std::vector<double> specificForceOf(Sensor& sensor)
{
    const std::optional<Sample> sample = sensor.compute(Duration::zero());
    REQUIRE(sample.has_value());
    return tensorOf(*sample, g_kImuSpecificForceName);
}

} // namespace

TEST_CASE("an IMU reads its body's state through the supplied context")
{
    auto context = makeWorld();
    const auto sensor = makeSensor(context, "/World/B/Imu");
    for (const auto& read : context->reads())
    {
        CHECK(read.attribute != "physics-entity-types");
    }

    // With no gravity the sample is the ideal model's measurement of the state the engine reports, unchanged.
    const std::optional<Sample> sample = sensor->compute(Duration::zero());
    REQUIRE(sample.has_value());
    const ImuSample expected = ImuModel(vec3(0.0, 0.0, 0.0)).measure(context->state("/World/B/Imu"));
    CHECK(tensorOf(*sample, g_kImuSpecificForceName) == expected.specificForce.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuAngularVelocityName) == expected.angularVelocity.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuOrientationName) == expected.orientation.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuCoordinateAccelerationName) ==
          expected.coordinateAcceleration.flatten().get<std::vector<double>>());
}

TEST_CASE("an IMU is refused when the engine reports no accelerations")
{
    auto context = makeWorld();
    CHECK_NOTHROW(makeSensor(context, "/World/A/Imu"));

    // Newton without the MuJoCo-Warp solver reports none.
    context->reportAccelerations = false;
    try
    {
        makeSensor(context, "/World/A/Imu");
        FAIL("an engine without accelerations was accepted");
    }
    catch (const std::runtime_error& error)
    {
        CHECK(std::string(error.what()).find("does not report rigid-body accelerations") != std::string::npos);
        CHECK(std::string(error.what()).find("MuJoCo-Warp") != std::string::npos);
    }
}

TEST_CASE("a path that does not name a body's child is refused")
{
    auto context = makeWorld();
    for (const char* path : { "/Imu", "World/Cube/Imu", "", "/World/Cube/" })
    {
        CAPTURE(path);
        try
        {
            makeSensor(context, path);
            FAIL("the path was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
        }
    }
}

TEST_CASE("an IMU is refused when the local matrix the stage stores offsets, rotates or mirrors it")
{
    struct Case
    {
        const char* name;
        std::optional<std::vector<double>> matrix; // omni:xform, row-major: the scaled axes, then the translation
        bool accepted;
    };
    const Case cases[] = {
        { "absent", std::nullopt, true },
        { "identity", std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, true },
        { "scaled", std::vector<double>{ 2, 0, 0, 0, 0, 3, 0, 0, 0, 0, 0.5, 0, 0, 0, 0, 1 }, true },
        // The off-diagonal components are compared with the length of their axis: 1e-4 on an axis of length 1000 is
        // a rotation of 1e-7 rad, and 5e-7 on an axis of length 1e-3 is one of 5e-4 rad.
        { "scaled up, rotated within the tolerance",
          std::vector<double>{ 1000, 1e-4, 0, 0, -1e-4, 1000, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, true },
        { "scaled down, rotated beyond the tolerance",
          std::vector<double>{ 1e-3, 5e-7, 0, 0, -5e-7, 1e-3, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, false },
        { "translated", std::vector<double>{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0.1, 0, 1 }, false },
        // 30 degrees about z: the axes keep positive diagonal components, so only the off-diagonal ones show it.
        { "rotated", std::vector<double>{ 0.866, 0.5, 0, 0, -0.5, 0.866, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, false },
        { "mirrored", std::vector<double>{ -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1 }, false },
        { "mirrored on one axis", std::vector<double>{ -1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 }, false },
    };
    for (const Case& test : cases)
    {
        const std::string name = test.name;
        CAPTURE(name);
        auto context = makeWorld();
        // The transforms a USD context generates from the stored matrix, which a published state does not serve, here
        // disagree with it: a check that read them would refuse every case.
        context->setAttribute("/World/A/Imu", "xform:local:translation", { 0.0, 0.1, 0.0 });
        context->setAttribute("/World/A/Imu", "xform:local:orientation", { 0.0, 0.0, 1.0, 0.0 });
        if (test.matrix)
        {
            context->setAttribute("/World/A/Imu", "omni:xform", *test.matrix);
        }
        if (test.accepted)
        {
            CHECK_NOTHROW(makeSensor(context, "/World/A/Imu"));
            continue;
        }
        try
        {
            makeSensor(context, "/World/A/Imu");
            FAIL_CHECK("the IMU was accepted");
        }
        catch (const StatusError& error)
        {
            CHECK(error.getStatus().code == StatusCode::eInvalidArgument);
            CHECK(error.getStatus().message.find("local transform") != std::string::npos);
        }
    }
}

TEST_CASE("an IMU reads the body that the context reports as the parent of its prim")
{
    auto context = makeWorld();
    // A context with a stage reports the parent of a prim. Here it is a body that the path of the prim does not name.
    context->setParent("/World/Elsewhere/Imu", "/World/B");
    const auto elsewhere = makeSensor(context, "/World/Elsewhere/Imu");
    const auto direct = makeSensor(context, "/World/B/Imu");
    const std::optional<Sample> reported = elsewhere->compute(std::chrono::milliseconds(10));
    const std::optional<Sample> named = direct->compute(std::chrono::milliseconds(10));
    REQUIRE(reported.has_value());
    REQUIRE(named.has_value());
    CHECK(tensorOf(*reported, g_kImuCoordinateAccelerationName) == tensorOf(*named, g_kImuCoordinateAccelerationName));
}

TEST_CASE("an IMU requires its parent context to serve accelerations")
{
    auto context = makeWorld();
    // A read that fails for its own reason keeps its message, rather than being blamed on missing accelerations.
    context->engineRunning = false;
    try
    {
        (void)makeSensor(context, "/World/A/Imu");
        FAIL("an IMU was created with no engine running");
    }
    catch (const std::exception& error)
    {
        CHECK(std::string(error.what()).find("no physics engine is running") != std::string::npos);
        CHECK(std::string(error.what()).find("does not report rigid-body accelerations") == std::string::npos);
    }
    context->engineRunning = true;
    CHECK_THROWS_AS(makeSensor(context, "/World/Missing/Imu"), std::runtime_error);
}

TEST_CASE("reads follow the world the context serves, so a replaced world is not read stale")
{
    auto context = makeWorld();
    const auto a = makeSensor(context, "/World/A/Imu");
    REQUIRE(specificForceOf(*a) == std::vector<double>{ 0.0, 0.0, -9.5 });

    // The world is replaced: the same paths, new states.
    context->state("/World/A/Imu").linearAcceleration = vec3(7.0, 0.0, 0.0);
    CHECK(specificForceOf(*a) == std::vector<double>{ 7.0, 0.0, 0.0 });
}

TEST_CASE("a body that left the world fails its own read and no other")
{
    auto context = makeWorld();
    const auto a = makeSensor(context, "/World/A/Imu");
    const auto b = makeSensor(context, "/World/B/Imu");
    REQUIRE_NOTHROW((void)b->compute(Duration::zero()));

    context->bodies.erase("/World/B");
    CHECK_THROWS_AS((void)b->compute(Duration::zero()), std::exception);
    CHECK(specificForceOf(*a) == std::vector<double>{ 0.0, 0.0, -9.5 }); // the other body is unaffected
}

TEST_CASE("a read never falls back to authored values when the engine goes away")
{
    auto context = makeWorld();
    const auto sensor = makeSensor(context, "/World/A/Imu");
    REQUIRE_NOTHROW((void)sensor->compute(Duration::zero()));

    context->engineRunning = false;
    CHECK_THROWS_AS((void)sensor->compute(Duration::zero()), std::exception);
}

TEST_CASE("an IMU reads each sample in two data calls, whether or not the context derives poses")
{
    // A remote context makes each data call as one call to its host. One whose host derives poses from the transforms
    // that physics publishes reads a batch that holds the pose column by column.
    for (const bool derivesPoses : { false, true })
    {
        CAPTURE(derivesPoses);
        auto context = makeWorld();
        context->derivesPoses = derivesPoses;
        const auto sensor = makeSensor(context, "/World/B/Imu");
        for (int sample = 0; sample < 2; ++sample)
        {
            const std::size_t before = context->dataCalls();
            REQUIRE(sensor->compute(Duration::zero()).has_value());
            CHECK(context->dataCalls() - before == 2);
        }
    }
}

TEST_CASE("an IMU samples, bit for bit, what the rigid body's own reads give")
{
    auto context = makeWorld();
    // Values that no float32 holds, so a conversion that differs from the rigid body's shows in the bits.
    context->state("/World/B/Imu") = RigidBodyState{ quat(0.1, -0.2, 0.3, 0.9), vec3(0.3, -1.7, 2.9),
                                                     vec3(0.1, -0.37, 0.731), vec3(-0.6, 0.11, 9.3) };
    const auto sensor = makeSensor(context, "/World/B/Imu");
    const std::optional<Sample> sample = sensor->compute(Duration::zero());
    REQUIRE(sample.has_value());

    namespace array = isaacsim::common::array;
    const auto row = [](const array::Array& values)
    { return values.toDtype(array::Dtype::Float64(), true).reshape(array::Shape({ values.shape()[1] })); };
    isaacsim::client::prims::physics::RigidBody body(context, "/World/B");
    const auto poses = body.getWorldPoses();
    const auto velocities = body.getVelocities();
    const auto accelerations = body.getAccelerations();
    RigidBodyState state;
    state.orientation = row(std::get<1>(poses));
    state.linearVelocity = row(std::get<0>(velocities));
    state.angularVelocity = row(std::get<1>(velocities));
    state.linearAcceleration = row(std::get<0>(accelerations));
    const ImuSample expected = ImuModel(vec3(0.0, 0.0, 0.0)).measure(state);
    CHECK(tensorOf(*sample, g_kImuSpecificForceName) == expected.specificForce.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuAngularVelocityName) == expected.angularVelocity.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuOrientationName) == expected.orientation.flatten().get<std::vector<double>>());
    CHECK(tensorOf(*sample, g_kImuCoordinateAccelerationName) ==
          expected.coordinateAcceleration.flatten().get<std::vector<double>>());
}

TEST_CASE("a failed batch fails the sample with its own status, without reading the fields again")
{
    auto context = makeWorld();
    const auto sensor = makeSensor(context, "/World/B/Imu");
    context->batchFailure = "the host's deadline expired";
    const std::size_t before = context->dataCalls();
    try
    {
        (void)sensor->compute(Duration::zero());
        FAIL("a failed batch gave a sample");
    }
    catch (const StatusError& error)
    {
        CHECK(error.getStatus().code == StatusCode::eInternalError);
        CHECK(error.getStatus().message.find("the host's deadline expired") != std::string::npos);
    }
    // The pose and the batch, and no other read.
    CHECK(context->dataCalls() - before == 2);
}

TEST_CASE("a motion column that is not one row of the field's width fails the sample")
{
    auto context = makeWorld();
    const auto sensor = makeSensor(context, "/World/B/Imu");
    // Six numbers, as the field holds, but as two rows of three, which the rigid body's own read refuses too.
    context->splitAccelerations = true;
    CHECK_THROWS_WITH_AS(
        (void)sensor->compute(Duration::zero()), doctest::Contains("unexpected shape"), std::runtime_error);
}
