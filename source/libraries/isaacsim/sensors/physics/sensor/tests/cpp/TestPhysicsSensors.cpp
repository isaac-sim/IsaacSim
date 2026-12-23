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
 * @brief Tests makePhysicsProvider(): what it refuses, what its provider claims, that the models it is given serve
 * the sensors, and that a provider nobody takes is destroyed.
 */

#include <doctest/doctest.h>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/integration/testing/MockSimulationData.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/interfaces/Strings.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>
#include <isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>
#include <ovsensors/ovsensors_provider.h>

#include <cstddef>
#include <memory>
#include <optional>
// doctest prints std::string_view values with operator<<, which MSVC declares in <ostream>.
#include <ostream> // IWYU pragma: keep
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace models = isaacsim::sensors::models;
using isaacsim::sensors::interfaces::SensorProviderHandle;
using isaacsim::sensors::interfaces::toString;
using isaacsim::sensors::interfaces::view;

constexpr char g_kImuPrim[] = "/World/A/Imu";

/** Check that ``created`` failed with StatusCode::eInvalidArgument and a message that contains ``message``. */
template <class Created>
void checkRefused(const Created& created, const std::string& message)
{
    REQUIRE_FALSE(created.hasValue());
    CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
    CHECK_MESSAGE(created.getError().message.find(message) != std::string::npos, created.getError().message);
}

/**
 * The angular velocity of the first sample that ``provider`` computes for an IMU on ``g_kImuPrim`` whose RenderProduct
 * is ``product``, driven through the provider's dispatch table as ovsensors drives it.
 */
std::vector<double> firstAngularVelocity(const ovsensors_provider_t& provider, const std::string& product)
{
    const ovsensors_provider_vtable_t& slots = *provider.vtable;
    // ovstage_instance_t is opaque; the provider only checks that the pointer it is given is not null.
    int stageStorage = 0;
    REQUIRE(slots.attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    const std::string prim = g_kImuPrim;
    const std::string schema = g_kImuSchema;
    const ovx_string_t source = view(prim);
    ovsensors_descriptor_t descriptor{};
    descriptor.name = view(product);
    descriptor.product = view(product);
    descriptor.sources = &source;
    descriptor.source_count = 1;
    descriptor.schema = view(schema);
    ovsensors_provider_sensor_t* imu = nullptr;
    REQUIRE(slots.create_sensor(provider.context, &descriptor, 1, &imu) == OVSENSORS_API_SUCCESS);

    ovsensors_provider_step_desc_t step{};
    step.ordinal = 1;
    step.delta_time = 1.0 / 60.0;
    step.sensors = &imu;
    step.sensor_count = 1;
    const ovsensors_enqueue_result_t enqueued = slots.step(provider.context, &step);
    REQUIRE(enqueued.status == OVSENSORS_API_SUCCESS);
    ovsensors_provider_result_set_t results{};
    REQUIRE(slots.fetch_result_set(provider.context, enqueued.op_index, OVSENSORS_TIMEOUT_POLL, &results) ==
            OVSENSORS_API_SUCCESS);
    REQUIRE(results.group_count == 1);
    REQUIRE(results.groups[0].frame_count == 1);
    // Each IMU quantity is an output of its own, holding one tensor of its name.
    const ovsensors_provider_frame_t& frame = results.groups[0].frames[0];
    const ovsensors_provider_output_t* output = nullptr;
    for (size_t index = 0; index < frame.output_count; ++index)
    {
        if (toString(frame.outputs[index].name) == g_kImuAngularVelocityName)
        {
            output = &frame.outputs[index];
        }
    }
    REQUIRE(output != nullptr);
    ovsensors_provider_mapped_t mapped{};
    REQUIRE(slots.map_output(provider.context, output->provider_output_handle, nullptr, OVSENSORS_TIMEOUT_POLL,
                             &mapped) == OVSENSORS_API_SUCCESS);
    REQUIRE(mapped.tensor_count == 1);
    REQUIRE(toString(mapped.tensors[0].name) == g_kImuAngularVelocityName);
    const auto* values = static_cast<const double*>(mapped.tensors[0].dl->data);
    const std::vector<double> angularVelocity(values, values + 3);
    REQUIRE(slots.unmap_output(provider.context, mapped.provider_map_handle, {}) == OVSENSORS_API_SUCCESS);
    REQUIRE(slots.release_result_set(provider.context, enqueued.op_index) == OVSENSORS_API_SUCCESS);
    REQUIRE(slots.destroy_sensor(provider.context, imu) == OVSENSORS_API_SUCCESS);
    REQUIRE(slots.detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    return angularVelocity;
}

} // namespace

TEST_CASE("by default the physics provider claims the IMU, joint state and contact schemas, and is destroyed when nobody takes it")
{
    auto world = std::make_shared<integration::testing::MockSimulationData>();
    std::weak_ptr<integration::testing::MockSimulationData> watched = world;
    {
        auto provider = makePhysicsProvider(std::move(world), "test.physics");
        REQUIRE_MESSAGE(provider.hasValue(), provider.getError().message);
        SensorProviderHandle handle(std::move(provider.getValue()));
        REQUIRE(handle.holds());
        const ovsensors_provider_t& bundle = handle.get()->bundle;
        const ovsensors_provider_claims_t* claims = bundle.vtable->claims(bundle.context);
        REQUIRE(claims != nullptr);
        CHECK(toString(claims->name) == "test.physics");
        REQUIRE(claims->schema_id_count == 3);
        CHECK(toString(claims->schema_ids[0]) == g_kImuSchema);
        CHECK(toString(claims->schema_ids[1]) == g_kJointStateSchema);
        CHECK(toString(claims->schema_ids[2]) == g_kContactSchema);
        // The sensors read the engine, so the provider leaves the stage to the participant's WorldState.
        CHECK_FALSE(handle.get()->writesStage);
        // The provider keeps its context until it is destroyed.
        CHECK_FALSE(watched.expired());
    }
    CHECK(watched.expired());
}

TEST_CASE("a released physics provider is destroyed by whoever took it, once")
{
    auto world = std::make_shared<integration::testing::MockSimulationData>();
    std::weak_ptr<integration::testing::MockSimulationData> watched = world;
    auto provider = makePhysicsProvider(std::move(world), "test.physics");
    REQUIRE(provider.hasValue());
    SensorProviderHandle handle(std::move(provider.getValue()));
    SensorProviderHandle moved(std::move(handle));
    CHECK_FALSE(handle.holds());
    CHECK(handle.get() == nullptr);
    REQUIRE(moved.get() != nullptr);
    const ovsensors_provider_t held = moved.get()->bundle;
    std::optional<isaacsim::sensors::interfaces::SensorProvider> released = moved.release();
    REQUIRE(released);
    CHECK(released->bundle.context == held.context);
    CHECK_FALSE(moved.holds());
    CHECK(moved.get() == nullptr);
    CHECK_FALSE(moved.release());
    CHECK_FALSE(watched.expired()); // neither handle destroys a provider it released
    REQUIRE(released->destroy != nullptr);
    released->destroy(released->bundle);
    CHECK(watched.expired());
}

TEST_CASE("a move-assigned handle destroys the provider it held and takes the other one")
{
    auto first = std::make_shared<integration::testing::MockSimulationData>();
    auto second = std::make_shared<integration::testing::MockSimulationData>();
    std::weak_ptr<integration::testing::MockSimulationData> watchedFirst = first;
    std::weak_ptr<integration::testing::MockSimulationData> watchedSecond = second;
    auto firstProvider = makePhysicsProvider(std::move(first), "test.first");
    auto secondProvider = makePhysicsProvider(std::move(second), "test.second");
    REQUIRE(firstProvider.hasValue());
    REQUIRE(secondProvider.hasValue());
    SensorProviderHandle handle(std::move(firstProvider.getValue()));
    {
        SensorProviderHandle other(std::move(secondProvider.getValue()));
        handle = std::move(other);
        CHECK(watchedFirst.expired()); // the provider the handle held is destroyed
        CHECK_FALSE(other.holds());
        CHECK(handle.holds());
    }
    CHECK_FALSE(watchedSecond.expired()); // the emptied source destroys nothing
    // Assigning a handle to itself keeps its provider.
    SensorProviderHandle& self = handle;
    handle = std::move(self);
    CHECK(handle.holds());
    CHECK_FALSE(watchedSecond.expired());
    handle = SensorProviderHandle();
    CHECK_FALSE(handle.holds());
    CHECK(watchedSecond.expired());
}

TEST_CASE("the physics provider claims exactly the schemas of the models it is given")
{
    auto world = std::make_shared<integration::testing::MockSimulationData>();
    auto provider = makePhysicsProvider(world, "test.joints", { std::make_shared<JointState>() });
    REQUIRE_MESSAGE(provider.hasValue(), provider.getError().message);
    SensorProviderHandle handle(std::move(provider.getValue()));
    const ovsensors_provider_t& bundle = handle.get()->bundle;
    const ovsensors_provider_claims_t* claims = bundle.vtable->claims(bundle.context);
    REQUIRE(claims != nullptr);
    REQUIRE(claims->schema_id_count == 1);
    CHECK(toString(claims->schema_ids[0]) == g_kJointStateSchema);
}

TEST_CASE("published models keep their schema when a caller constructs another model from them")
{
    const auto check = [](auto& model)
    {
        using Model = std::decay_t<decltype(model)>;
        static_assert(!std::is_copy_assignable_v<Model> && !std::is_move_assignable_v<Model>);
        const std::string schema = model.schema();
        const Model second(std::move(model));
        CHECK(second.schema() == schema);
        // The members are const, so the move copies and the moved-from model keeps its schema. Reading it is intended:
        // the provider keeps string_views into the schema of each model (`ctx->schemaIds.push_back(view(schema))` in
        // PhysicsProvider.cpp), so the schema must never change after construction.
        CHECK(model.schema() == schema); // NOLINT(bugprone-use-after-move)
    };
    Imu imu;
    NoisyImu noisy(models::ImuNoise{});
    JointState joints;
    check(imu);
    check(noisy);
    check(joints);
}

TEST_CASE("a provider of the noisy IMU adds noise, and a provider of the ideal IMU does not")
{
    auto world = std::make_shared<integration::testing::MockSimulationData>();
    world->addBody(g_kImuPrim, models::RigidBodyState{ models::quat(0.0, 0.0, 0.0, 1.0), models::vec3(0.0, 0.0, -1.0),
                                                       models::vec3(0.0, 0.0, 0.5), models::vec3(0.0, 0.0, -9.5) });
    const auto angularVelocity = [&](std::shared_ptr<const isaacsim::sensors::interfaces::SensorModel> imu)
    {
        auto provider = makePhysicsProvider(world, "test.physics", { std::move(imu) });
        REQUIRE_MESSAGE(provider.hasValue(), provider.getError().message);
        SensorProviderHandle handle(std::move(provider.getValue()));
        return firstAngularVelocity(handle.get()->bundle, "/Render/Imu");
    };
    const auto gravity = models::vec3(0.0, 0.0, 0.0);
    models::ImuNoise noise;
    noise.linearAccelerationStddev = 1.0;
    noise.angularVelocityStddev = 1.0;
    noise.seed = 7;
    const std::vector<double> body{ 0.0, 0.0, 0.5 };
    // The same body read by both models: the ideal IMU reports its angular velocity unchanged, the noisy one does not.
    CHECK(angularVelocity(std::make_shared<Imu>(gravity)) == body);
    const std::vector<double> noisy = angularVelocity(std::make_shared<NoisyImu>(noise, gravity));
    REQUIRE(noisy.size() == 3);
    CHECK(noisy != body);
    // The same seed and prim give the same noise.
    CHECK(angularVelocity(std::make_shared<NoisyImu>(noise, gravity)) == noisy);
    // Zero standard deviations add no noise.
    CHECK(angularVelocity(std::make_shared<NoisyImu>(models::ImuNoise{}, gravity)) == body);
}

TEST_CASE("the physics provider refuses a configuration it cannot serve when it is created")
{
    const auto world = std::make_shared<integration::testing::MockSimulationData>();
    const auto imu = std::make_shared<Imu>();
    checkRefused(makePhysicsProvider(world, "test.physics", {}), "no sensor models");
    checkRefused(makePhysicsProvider(world, "test.physics", { imu, nullptr }), "missing");
    checkRefused(
        makePhysicsProvider(world, "test.physics",
                            { imu, std::make_shared<JointState>(), std::make_shared<NoisyImu>(models::ImuNoise{}) }),
        std::string("two sensor models serve the ") + g_kImuSchema + " schema");
}

TEST_CASE("the authoring classes name the outputs and the provider token that the physics provider serves")
{
    namespace authoring = isaacsim::client::prims::sensors::physics;
    using std::string_view;
    // Each output a sensor's define() selects is one the provider's model publishes under the same name.
    CHECK(string_view(authoring::ImuSensor::s_kSpecificForce) == g_kImuSpecificForceName);
    CHECK(string_view(authoring::ImuSensor::s_kAngularVelocity) == g_kImuAngularVelocityName);
    CHECK(string_view(authoring::ImuSensor::s_kOrientation) == g_kImuOrientationName);
    CHECK(string_view(authoring::ImuSensor::s_kCoordinateAcceleration) == g_kImuCoordinateAccelerationName);
    CHECK(string_view(authoring::ContactSensor::s_kForceMagnitude) == g_kContactForceMagnitudeName);
    CHECK(string_view(authoring::ContactSensor::s_kInContact) == g_kContactInContactName);
    CHECK(string_view(authoring::ContactSensor::s_kContacts) == g_kContactContactsName);
    CHECK(string_view(authoring::ContactSensor::s_kPositionChannel) == g_kContactPositionChannel);
    CHECK(string_view(authoring::ContactSensor::s_kNormalChannel) == g_kContactNormalChannel);
    CHECK(string_view(authoring::ContactSensor::s_kImpulseChannel) == g_kContactImpulseChannel);
    CHECK(string_view(authoring::JointStateSensor::s_kPositions) == g_kJointStatePositionsName);
    CHECK(string_view(authoring::JointStateSensor::s_kVelocities) == g_kJointStateVelocitiesName);
    CHECK(string_view(authoring::JointStateSensor::s_kEfforts) == g_kJointStateEffortsName);
    // And the token the sensors author by default keys the physics provider.
    CHECK(string_view(authoring::PhysicsSensor::s_kDefaultProvider) == g_kProviderToken);
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
