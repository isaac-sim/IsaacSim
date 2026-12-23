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

/** Drives the physics provider vtable directly, independently of ovsensors core validation. */

#include "isaacsim/sensors/interfaces/Sensor.hpp"
#include "isaacsim/sensors/models/RigidBodyState.hpp"

#include <dlpack/dlpack.h>
#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/integration/testing/MockSimulationData.hpp>
#include <isaacsim/sensors/integration/testing/WarmupSensor.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/physics/providers/PhysicsProvider.hpp>
#include <isaacsim/sensors/physics/sensor/DefaultModels.hpp>
#include <isaacsim/sensors/physics/sensor/PhysicsSensors.hpp>
#include <isaacsim/sensors/physics/sensor/contact/ContactSensor.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>
#include <isaacsim/sensors/physics/sensor/joint_state/JointStateSensor.hpp>
#include <ovsensors/ovsensors_provider.h>
#include <ovsensors/ovsensors_types.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace isaacsim::sensors::physics::sensor;
using namespace isaacsim::sensors::interfaces;
using namespace isaacsim::sensors::models;
using namespace isaacsim::sensors::physics::providers;
using namespace isaacsim::sensors::models;
using isaacsim::common::array::Array;
using isaacsim::sensors::integration::testing::MockSimulationData;
using isaacsim::sensors::integration::testing::WarmupModel;

using isaacsim::common::interfaces::Duration;
namespace
{

using isaacsim::sensors::physics::providers::details::destroyProvider;
using isaacsim::sensors::physics::providers::details::ProviderConfig;

/** Creates a provider through the internal factory that makePhysicsProvider() uses, to drive its vtable directly. */
ovsensors_api_status_t createProvider(std::shared_ptr<isaacsim::common::interfaces::IContext> context,
                                      const ProviderConfig& config,
                                      ovsensors_provider_t* outProvider)
{
    std::string diagnostic;
    return isaacsim::sensors::physics::providers::details::createProviderWithDiagnostic(
        std::move(context), config, outProvider, diagnostic);
}

/** The elements of @p values. */
std::vector<double> v(const Array& values)
{
    return values.flatten().get<std::vector<double>>();
}


/** A request to map an output on the CPU. */
constexpr ovsensors_map_output_description_t g_kCpuRequest{ OVSENSORS_MAP_DEVICE_TYPE_CPU, 0 };

constexpr char g_kSchema[] = "TestImuSensorAPI";
constexpr double g_kGravity = 9.81;
constexpr double g_kSqrtHalf = 0.70710678118654752440;

ovx_string_t str(const std::string& text)
{
    return { text.data(), text.size() };
}

std::string toStd(ovx_string_t text)
{
    return (text.ptr != nullptr && text.length > 0) ? std::string{ text.ptr, text.length } : std::string{};
}

RigidBodyState restingBody()
{
    return RigidBodyState{};
}

/** One IMU sample read back through the provider's mapping, in the body frame. */
struct Mapped
{
    std::array<double, 3> specificForce{};
    std::array<double, 3> coordinateAcceleration{};
    std::array<double, 3> angularVelocity{};
    std::array<double, 4> orientation{}; ///< (x, y, z, w)
};

/** A provider over a mock engine context, attached to a dummy stage, with helpers over the raw vtable. */
class Harness
{
public:
    ovsensors_rational_t start{ 0, 0 };

    /**
     * @param attach Whether to attach the provider to a stage.
     * @param extraModels Models served beside the IMU model.
     * @param warmup Whether to wrap the IMU model in a model whose sensors have no sample on their first step.
     * @param imuModel The model for the IMU schema. The default is the ideal IMU model.
     */
    explicit Harness(bool attach = true,
                     SensorModels extraModels = {},
                     bool warmup = false,
                     std::shared_ptr<const SensorModel> imuModel = nullptr)
    {
        world = std::make_shared<MockSimulationData>();
        ProviderConfig config;
        config.name = "test.physics";
        const std::shared_ptr<const SensorModel> imu =
            imuModel ? imuModel : std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema);
        config.models = { warmup ? std::make_shared<WarmupModel>(imu) : imu };
        config.models.insert(config.models.end(), extraModels.begin(), extraModels.end());
        REQUIRE(createProvider(world, config, &provider) == OVSENSORS_API_SUCCESS);
        if (attach)
        {
            REQUIRE(provider.vtable->attach_ovstage(provider.context, stage) == OVSENSORS_API_SUCCESS);
        }
    }

    ~Harness()
    {
        destroyProvider(&provider);
    }

    ovsensors_api_status_t create(const std::string& imuPath,
                                  ovsensors_provider_sensor_t** out,
                                  ovsensors_rational_t rate = { 0, 0 },
                                  const std::string& schema = g_kSchema)
    {
        m_paths.push_back(imuPath);
        m_schemas.push_back(schema);
        const ovx_string_t source = str(m_paths.back());
        m_sources.push_back(source);
        ovsensors_descriptor_t descriptor{};
        descriptor.name = str(imuPath);
        descriptor.sources = &m_sources.back();
        descriptor.source_count = 1;
        descriptor.schema = str(m_schemas.back());
        descriptor.rate = rate;
        descriptor.start = start;
        *out = nullptr;
        return provider.vtable->create_sensor(provider.context, &descriptor, 1, out);
    }

    ovsensors_provider_sensor_t* makeSensor(const std::string& imuPath,
                                            const RigidBodyState& state,
                                            ovsensors_rational_t rate = { 0, 0 })
    {
        world->addBody(imuPath, state);
        ovsensors_provider_sensor_t* sensor = nullptr;
        REQUIRE(create(imuPath, &sensor, rate) == OVSENSORS_API_SUCCESS);
        REQUIRE(sensor != nullptr);
        return sensor;
    }

    ovsensors_enqueue_result_t step(const std::vector<ovsensors_provider_sensor_t*>& set,
                                    double delta,
                                    ovstage_ordinal_t ordinal = 1)
    {
        ovsensors_provider_step_desc_t desc{};
        desc.ordinal = ordinal;
        desc.delta_time = delta;
        desc.sensors = set.empty() ? nullptr : set.data();
        desc.sensor_count = set.size();
        return provider.vtable->step(provider.context, &desc);
    }

    ovsensors_op_id_t stepOk(const std::vector<ovsensors_provider_sensor_t*>& set, double delta)
    {
        const ovsensors_enqueue_result_t result = step(set, delta);
        REQUIRE(result.status == OVSENSORS_API_SUCCESS);
        REQUIRE(result.op_index != OVSENSORS_INVALID_OP_ID);
        return result.op_index;
    }

    ovsensors_provider_result_set_t fetch(ovsensors_op_id_t op)
    {
        ovsensors_provider_result_set_t results{};
        REQUIRE(provider.vtable->fetch_result_set(provider.context, op, OVSENSORS_TIMEOUT_POLL, &results) ==
                OVSENSORS_API_SUCCESS);
        return results;
    }

    void release(ovsensors_op_id_t op)
    {
        REQUIRE(provider.vtable->release_result_set(provider.context, op) == OVSENSORS_API_SUCCESS);
    }

    /** Step one sensor, fetch it and release the operation: the single group's result and sample. */
    struct Sample
    {
        ovsensors_api_status_t status = OVSENSORS_API_SUCCESS;
        std::string error;
        size_t frames = 0;
        bool valid = false;
        double endTime = 0.0;
        Mapped data{};
    };

    Sample sampleOnce(ovsensors_provider_sensor_t* sensor, double delta)
    {
        const ovsensors_op_id_t op = stepOk({ sensor }, delta);
        Sample sample = read(fetch(op), 0);
        release(op);
        return sample;
    }

    /** Group @p index of a fetched set, with its first frame's outputs, one per tensor, mapped and copied out. */
    Sample read(const ovsensors_provider_result_set_t& results, size_t index)
    {
        REQUIRE(index < results.group_count);
        const ovsensors_provider_sensor_result_t& group = results.groups[index];
        Sample sample;
        sample.status = group.status;
        sample.error = toStd(group.error_message);
        sample.frames = group.frame_count;
        if (group.frame_count == 0)
        {
            return sample;
        }
        const ovsensors_provider_frame_t& frame = group.frames[0];
        sample.endTime = frame.frame_end_time;
        // Each of the IMU's four quantities is an output of its own; the frame's validity is each output's.
        REQUIRE(frame.output_count == 4);
        sample.valid = frame.outputs[0].validity == OVSENSORS_OUTPUT_VALID;
        for (size_t index = 0; index < frame.output_count; ++index)
        {
            CHECK((frame.outputs[index].validity == OVSENSORS_OUTPUT_VALID) == sample.valid);
            ovsensors_provider_mapped_t mapped{};
            REQUIRE(provider.vtable->map_output(provider.context, frame.outputs[index].provider_output_handle,
                                                &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL, &mapped) == OVSENSORS_API_SUCCESS);
            CHECK(toStd(mapped.name) == toStd(frame.outputs[index].name));
            copy(mapped, &sample.data);
            REQUIRE(provider.vtable->unmap_output(provider.context, mapped.provider_map_handle, {}) ==
                    OVSENSORS_API_SUCCESS);
        }
        return sample;
    }

    /** Copy the one tensor of a mapped IMU output, which has the output's name, into @p out. */
    static void copy(const ovsensors_provider_mapped_t& mapped, Mapped* out)
    {
        REQUIRE(mapped.tensor_count == 1);
        {
            const std::string name = toStd(mapped.tensors[0].name);
            CHECK(name == toStd(mapped.name));
            const DLTensor& dl = *mapped.tensors[0].dl;
            const auto* values = static_cast<const double*>(dl.data);
            if (name == "SpecificForce")
            {
                std::copy(values, values + 3, out->specificForce.begin());
            }
            else if (name == "CoordinateAcceleration")
            {
                std::copy(values, values + 3, out->coordinateAcceleration.begin());
            }
            else if (name == "AngularVelocity")
            {
                std::copy(values, values + 3, out->angularVelocity.begin());
            }
            else if (name == "Orientation")
            {
                std::copy(values, values + 4, out->orientation.begin());
            }
            else
            {
                FAIL("unexpected tensor name " << name);
            }
        }
    }

    std::string lastError() const
    {
        return toStd(provider.vtable->get_last_error(provider.context));
    }

    ovsensors_provider_t provider{};
    std::shared_ptr<MockSimulationData> world; ///< The scripted engine the provider reads bodies from.
    /** ovstage_instance_t is opaque; the provider only checks the pointer it is given is not null. */
    int stageStorage = 0;
    ovstage_instance_t* stage = reinterpret_cast<ovstage_instance_t*>(&stageStorage);

private:
    // Descriptors borrow these, so they must not move.
    std::deque<std::string> m_paths;
    std::deque<std::string> m_schemas;
    std::deque<ovx_string_t> m_sources;
};

} // namespace

TEST_CASE("claims name the provider and its schema")
{
    Harness harness(false);
    const ovsensors_provider_claims_t* claims = harness.provider.vtable->claims(harness.provider.context);
    REQUIRE(claims != nullptr);
    CHECK(toStd(claims->name) == "test.physics");
    REQUIRE(claims->schema_id_count == 1);
    CHECK(toStd(claims->schema_ids[0]) == g_kSchema);
}

TEST_CASE("createProvider refuses invalid inputs")
{
    ProviderConfig config;
    config.name = "x";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), "y") };
    ovsensors_provider_t provider{};
    auto context = std::make_shared<MockSimulationData>();

    ProviderConfig noModels = config;
    noModels.models.clear();
    CHECK(createProvider(context, noModels, &provider) == OVSENSORS_API_INVALID_ARGUMENT);

    ProviderConfig nullModel = config;
    nullModel.models.push_back(nullptr);
    CHECK(createProvider(context, nullModel, &provider) == OVSENSORS_API_INVALID_ARGUMENT);

    ProviderConfig repeated = config;
    repeated.models.push_back(std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), "y"));
    CHECK(createProvider(context, repeated, &provider) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(provider.vtable == nullptr);
}

TEST_CASE("an IMU model refuses an empty schema and a gravity that is not a finite vector of three")
{
    CHECK_THROWS_AS(Imu(vec3(0.0, 0.0, -g_kGravity), ""), std::invalid_argument);
    CHECK_THROWS_AS(Imu(std::nullopt, ""), std::invalid_argument);
    CHECK_THROWS_AS(Imu(vec3(0.0, std::nan(""), -g_kGravity), "y"), std::invalid_argument);
    CHECK_THROWS_AS(Imu(vec3(std::numeric_limits<double>::infinity(), 0.0, 0.0)), std::invalid_argument);
    CHECK_THROWS_AS(Imu(Array(std::vector<double>{ 0.0, -g_kGravity })), std::invalid_argument);
}

TEST_CASE("an IMU model claims its schema and keeps its gravity")
{
    const Imu ideal;
    CHECK(ideal.schema() == g_kImuSchema);
    CHECK_FALSE(ideal.gravity().has_value());

    const Imu custom(vec3(0.0, 0.0, -g_kGravity), "CustomImuAPI");
    CHECK(custom.schema() == "CustomImuAPI");
    REQUIRE(custom.gravity().has_value());
    CHECK(v(*custom.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
}

TEST_CASE("an IMU model keeps its own copy of its gravity")
{
    Array gravity = vec3(0.0, 0.0, -g_kGravity);
    const Imu ideal(gravity);
    const NoisyImu noisy(ImuNoise{}, gravity);
    // Writing to the caller's array, which an Array copy would share, leaves the models unchanged.
    static_cast<double*>(gravity.data())[2] = std::nan("");
    CHECK(v(*ideal.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
    CHECK(v(*noisy.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
    // The model's copy cannot be written through an alias either.
    Array alias = *ideal.gravity();
    CHECK_THROWS_AS(alias.data(), std::runtime_error);
    Array noisyAlias = *noisy.gravity();
    CHECK_THROWS_AS(noisyAlias.data(), std::runtime_error);
}

TEST_CASE("an IMU model keeps its own float64 copy of a view or a float32 gravity")
{
    Array rows(std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 }, { 0.0, 0.0, -g_kGravity } });
    // A view at an offset into a shared buffer.
    const Imu view(rows.at(1));
    static_cast<double*>(rows.data())[5] = 0.0;
    CHECK(view.gravity()->dtype() == isaacsim::common::array::Dtype::Float64());
    CHECK(v(*view.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
    // A zero-stride broadcast view.
    const Imu broadcast(Array(std::vector<double>{ -1.0 }).broadcastTo({ 3 }));
    CHECK(v(*broadcast.gravity()) == std::vector<double>{ -1.0, -1.0, -1.0 });

    const Imu narrow(vec3(0.0, 0.0, -2.0).toDtype(isaacsim::common::array::Dtype::Float32()));
    CHECK(narrow.gravity()->dtype() == isaacsim::common::array::Dtype::Float64());
    CHECK(v(*narrow.gravity()) == std::vector<double>{ 0.0, 0.0, -2.0 });
}

TEST_CASE("an IMU model keeps a CPU float64 copy of a CUDA gravity, and checks it")
{
    using isaacsim::common::array::Device;
    if (!Device::Cuda().isAvailable())
    {
        MESSAGE("Skipping: no CUDA device available");
        return;
    }
    const Imu ideal(vec3(0.0, 0.0, -g_kGravity).toDevice(Device::Cuda()));
    CHECK(ideal.gravity()->device() == Device::Cpu());
    CHECK(ideal.gravity()->dtype() == isaacsim::common::array::Dtype::Float64());
    CHECK_FALSE(ideal.gravity()->isWriteable());
    CHECK(v(*ideal.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
    const NoisyImu noisy(
        ImuNoise{}, vec3(0.0, 0.0, -2.0).toDtype(isaacsim::common::array::Dtype::Float32()).toDevice(Device::Cuda()));
    CHECK(noisy.gravity()->device() == Device::Cpu());
    CHECK(v(*noisy.gravity()) == std::vector<double>{ 0.0, 0.0, -2.0 });
    CHECK_THROWS_AS(Imu(Array(std::vector<double>{ 1.0, 2.0 }).toDevice(Device::Cuda())), std::invalid_argument);
}

TEST_CASE("a noisy IMU model claims its schema and keeps its noise and gravity")
{
    ImuNoise noise;
    noise.linearAccelerationStddev = 0.2;
    noise.angularVelocityStddev = 0.02;
    noise.seed = 7;
    const NoisyImu noisy(noise);
    CHECK(noisy.schema() == g_kImuSchema);
    CHECK(noisy.noise().linearAccelerationStddev == 0.2);
    CHECK(noisy.noise().angularVelocityStddev == 0.02);
    CHECK(noisy.noise().seed == 7);
    CHECK_FALSE(noisy.gravity().has_value());

    const NoisyImu custom(noise, vec3(0.0, 0.0, -g_kGravity), "CustomImuAPI");
    CHECK(custom.schema() == "CustomImuAPI");
    REQUIRE(custom.gravity().has_value());
    CHECK(v(*custom.gravity()) == std::vector<double>{ 0.0, 0.0, -g_kGravity });
}

TEST_CASE("defaultModels is an ideal IMU that reads the gravity of the scene, a joint state model and a contact model")
{
    const SensorModels models = defaultModels();
    REQUIRE(models.size() == 3);
    CHECK(models[0]->schema() == g_kImuSchema);
    CHECK(models[1]->schema() == g_kJointStateSchema);
    CHECK(models[2]->schema() == g_kContactSchema);
    CHECK(dynamic_cast<const isaacsim::sensors::physics::sensor::Contact*>(models[2].get()) != nullptr);
    const auto* imu = dynamic_cast<const Imu*>(models[0].get());
    REQUIRE(imu != nullptr);
    CHECK_FALSE(imu->gravity().has_value());
    CHECK(dynamic_cast<const isaacsim::sensors::physics::sensor::JointState*>(models[1].get()) != nullptr);
}

TEST_CASE("a provider with the IMU and joint state models claims their schemas")
{
    auto context = std::make_shared<MockSimulationData>();
    ProviderConfig config;
    config.name = "test.physics";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity)),
                      std::make_shared<isaacsim::sensors::physics::sensor::JointState>() };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(context, config, &provider) == OVSENSORS_API_SUCCESS);
    const ovsensors_provider_claims_t* claims = provider.vtable->claims(provider.context);
    REQUIRE(claims != nullptr);
    REQUIRE(claims->schema_id_count == 2);
    CHECK(toStd(claims->schema_ids[0]) == g_kImuSchema);
    CHECK(toStd(claims->schema_ids[1]) == g_kJointStateSchema);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);

    // Made without a context or a name, the provider takes them when it is bound, and keeps ones it has.
    config.name.clear();
    REQUIRE(createProvider(nullptr, config, &provider) == OVSENSORS_API_SUCCESS);
    isaacsim::sensors::physics::providers::details::bindProvider(provider, context, "physics");
    CHECK(toStd(provider.vtable->claims(provider.context)->name) == "physics");
    isaacsim::sensors::physics::providers::details::bindProvider(provider, nullptr, "other");
    CHECK(toStd(provider.vtable->claims(provider.context)->name) == "physics");
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("destroyProvider is idempotent")
{
    Harness harness(false);
    ovsensors_provider_t copy = harness.provider;
    CHECK(destroyProvider(&copy) == OVSENSORS_API_SUCCESS);
    CHECK(copy.context == nullptr);
    CHECK(destroyProvider(&copy) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(nullptr) == OVSENSORS_API_SUCCESS);
    harness.provider = {};
}

TEST_CASE("sensor creation needs an attached stage and a claimed schema")
{
    Harness harness(false);
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_OP_FAILED);
    CHECK(sensor == nullptr);

    REQUIRE(harness.provider.vtable->attach_ovstage(harness.provider.context, harness.stage) == OVSENSORS_API_SUCCESS);
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "OtherAPI") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK(harness.lastError().find("schema OtherAPI is not claimed") != std::string::npos);
    // An explicit selection names the provider but no schema; the schemas the prim applies choose the sensor.
    harness.world->setAppliedSchemas("/w/body/imu", { "OtherAPI", g_kSchema });
    REQUIRE(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_SUCCESS);
    REQUIRE(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_SUCCESS);
    CHECK(harness.create("/w/none/imu", &sensor) == OVSENSORS_API_OP_FAILED);
    CHECK(harness.lastError().find("no rigid body at /w/none") != std::string::npos);
    CHECK(harness.create("/w/body/imu", &sensor, { -5, 1 }) == OVSENSORS_API_INVALID_ARGUMENT);
    REQUIRE(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("attach is exclusive")
{
    Harness harness(false);
    CHECK(harness.provider.vtable->attach_ovstage(harness.provider.context, harness.stage) == OVSENSORS_API_SUCCESS);
    CHECK(harness.provider.vtable->attach_ovstage(harness.provider.context, harness.stage) == OVSENSORS_API_OP_FAILED);
    CHECK(harness.provider.vtable->attach_ovstage(harness.provider.context, nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
}

TEST_CASE("detach requires every sensor gone, then refuses further work")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    CHECK(harness.provider.vtable->detach_ovstage(harness.provider.context) == OVSENSORS_API_OP_FAILED);

    CHECK(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_SUCCESS);
    CHECK(harness.provider.vtable->detach_ovstage(harness.provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(harness.step({}, 0.1).status == OVSENSORS_API_OP_FAILED);
}

TEST_CASE("the IMU reports specific force at rest from its first sample")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());

    const Harness::Sample first = harness.sampleOnce(sensor, 0.5);
    REQUIRE(first.status == OVSENSORS_API_SUCCESS);
    REQUIRE(first.frames == 1);
    CHECK(first.valid);
    CHECK(first.endTime == doctest::Approx(0.5));
    // A body at rest reports no acceleration, so it reads +g upward.
    CHECK(first.data.specificForce[0] == doctest::Approx(0.0));
    CHECK(first.data.specificForce[1] == doctest::Approx(0.0));
    CHECK(first.data.specificForce[2] == doctest::Approx(g_kGravity));
    CHECK(first.data.orientation == std::array<double, 4>{ 0, 0, 0, 1 });

    const Harness::Sample second = harness.sampleOnce(sensor, 0.5);
    REQUIRE(second.frames == 1);
    CHECK(second.valid);
    CHECK(second.endTime == doctest::Approx(1.0));
}

TEST_CASE("free fall reads zero and the engine's acceleration less gravity is what the IMU reads")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());

    // In free fall the engine reports gravity as the acceleration, so a - g is zero.
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, -g_kGravity);
    const Harness::Sample fall = harness.sampleOnce(sensor, 0.5);
    REQUIRE(fall.valid);
    CHECK(fall.data.specificForce[2] == doctest::Approx(0.0).epsilon(1e-9));

    // A body pushed upward at a = 2 reads 2 + g.
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, 2.0);
    const Harness::Sample push = harness.sampleOnce(sensor, 0.5);
    CHECK(push.data.specificForce[2] == doctest::Approx(2.0 + g_kGravity));
}

TEST_CASE("outputs are in the body frame")
{
    Harness harness;
    RigidBodyState tilted;
    // Rotate +90 degrees about x: body +y is world +z.
    tilted.orientation = quat(g_kSqrtHalf, 0.0, 0.0, g_kSqrtHalf);
    tilted.angularVelocity = vec3(0.0, 0.0, 2.0);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", tilted);

    const Harness::Sample sample = harness.sampleOnce(sensor, 0.5);
    REQUIRE(sample.valid);
    // World up is body +y.
    CHECK(sample.data.specificForce[0] == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sample.data.specificForce[1] == doctest::Approx(g_kGravity));
    CHECK(sample.data.specificForce[2] == doctest::Approx(0.0).epsilon(1e-9));
    // World +z rate is body +y rate.
    CHECK(sample.data.angularVelocity[1] == doctest::Approx(2.0));
    // (x, y, z, w), as the engine reports it: a +90 degree rotation about x.
    CHECK(sample.data.orientation[0] == doctest::Approx(g_kSqrtHalf));
    CHECK(sample.data.orientation[1] == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sample.data.orientation[2] == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sample.data.orientation[3] == doctest::Approx(g_kSqrtHalf));
    // The coordinate acceleration keeps gravity out: a at rest is zero.
    CHECK(sample.data.coordinateAcceleration[0] == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sample.data.coordinateAcceleration[1] == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(sample.data.coordinateAcceleration[2] == doctest::Approx(0.0).epsilon(1e-9));
}

TEST_CASE("an unnormalized orientation is normalized")
{
    Harness harness;
    RigidBodyState scaled;
    scaled.orientation = quat(0.0, 0.0, 0.0, 4.0);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", scaled);
    const Harness::Sample sample = harness.sampleOnce(sensor, 0.5);
    CHECK(sample.data.orientation[3] == doctest::Approx(1.0));
    CHECK(sample.data.specificForce[2] == doctest::Approx(g_kGravity));
}

TEST_CASE("a step between two authored sample times is a hold")
{
    Harness harness;
    // 10 Hz sampled by 0.04 s steps: ends at 0.04, 0.08, 0.12, 0.16, 0.20.
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    std::vector<size_t> frames;
    std::vector<double> ends;
    std::vector<bool> valid;
    for (int i = 0; i < 5; ++i)
    {
        const Harness::Sample sample = harness.sampleOnce(sensor, 0.04);
        REQUIRE(sample.status == OVSENSORS_API_SUCCESS);
        frames.push_back(sample.frames);
        valid.push_back(sample.valid);
        if (sample.frames > 0)
        {
            ends.push_back(sample.endTime);
        }
    }
    CHECK(frames == std::vector<size_t>{ 0, 0, 1, 0, 1 });
    REQUIRE(ends.size() == 2);
    CHECK(ends[0] == doctest::Approx(0.12));
    CHECK(ends[1] == doctest::Approx(0.20));
    CHECK(valid[2]);
    CHECK(valid[4]);
}

TEST_CASE("a held step still advances a sensor that keeps history")
{
    Harness harness(true, {}, true);
    // 10 Hz sampled by 0.04 s steps: the first due sample is the third step, which a warm-up sensor has seen twice.
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    std::vector<bool> valid;
    for (int i = 0; i < 3; ++i)
    {
        const Harness::Sample sample = harness.sampleOnce(sensor, 0.04);
        REQUIRE(sample.status == OVSENSORS_API_SUCCESS);
        if (sample.frames > 0)
        {
            valid.push_back(sample.valid);
        }
    }
    REQUIRE(valid.size() == 1);
    CHECK(valid[0]);
}

TEST_CASE("the first sample of a sensor that keeps history is invalid")
{
    Harness harness(true, {}, true);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    const Harness::Sample first = harness.sampleOnce(sensor, 0.5);
    REQUIRE(first.frames == 1);
    CHECK_FALSE(first.valid);
    CHECK(first.endTime == doctest::Approx(0.5));
    CHECK(harness.sampleOnce(sensor, 0.5).valid);
}

TEST_CASE("a sensor left out of a step loses its history")
{
    Harness harness(true, {}, true);
    ovsensors_provider_sensor_t* a = harness.makeSensor("/w/a/imu", restingBody());
    ovsensors_provider_sensor_t* b = harness.makeSensor("/w/b/imu", restingBody());

    ovsensors_op_id_t op = harness.stepOk({ a, b }, 0.1);
    harness.release(op);
    op = harness.stepOk({ a, b }, 0.1);
    {
        const ovsensors_provider_result_set_t results = harness.fetch(op);
        REQUIRE(results.group_count == 2);
        CHECK(harness.read(results, 0).valid);
        CHECK(harness.read(results, 1).valid);
    }
    harness.release(op);

    harness.release(harness.stepOk({ a }, 0.1));

    op = harness.stepOk({ a, b }, 0.1);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    REQUIRE(results.group_count == 2);
    bool aValid = false;
    bool bValid = true;
    for (size_t i = 0; i < 2; ++i)
    {
        const bool isA = results.groups[i].sensor == a;
        const Harness::Sample sample = harness.read(results, i);
        (isA ? aValid : bValid) = sample.valid;
    }
    CHECK(aValid);
    CHECK_FALSE(bValid);
    harness.release(op);
}

TEST_CASE("a sensor that cannot be read fails alone")
{
    Harness harness(true, {}, true);
    ovsensors_provider_sensor_t* good = harness.makeSensor("/w/good/imu", restingBody());
    ovsensors_provider_sensor_t* bad = harness.makeSensor("/w/bad/imu", restingBody());

    harness.release(harness.stepOk({ good, bad }, 0.1));
    harness.world->setFailing("/w/bad/imu");
    const ovsensors_op_id_t op = harness.stepOk({ good, bad }, 0.1);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    REQUIRE(results.group_count == 2);
    for (size_t i = 0; i < 2; ++i)
    {
        const bool isBad = results.groups[i].sensor == bad;
        const Harness::Sample sample = harness.read(results, i);
        if (isBad)
        {
            CHECK(sample.status == OVSENSORS_API_OP_FAILED);
            CHECK(sample.error.find("unreadable") != std::string::npos);
            CHECK(sample.frames == 0);
        }
        else
        {
            CHECK(sample.status == OVSENSORS_API_SUCCESS);
            CHECK(sample.valid);
        }
    }
    harness.release(op);

    // The failed sensor lost its history, so its first sample after recovery is invalid.
    harness.world->setFailing("/w/bad/imu", false);
    const Harness::Sample recovered = harness.sampleOnce(bad, 0.1);
    CHECK(recovered.status == OVSENSORS_API_SUCCESS);
    CHECK_FALSE(recovered.valid);
}

TEST_CASE("a step reads the body of each sensor in it, and only those")
{
    Harness harness;
    ovsensors_provider_sensor_t* first = harness.makeSensor("/w/a/imu", restingBody());
    ovsensors_provider_sensor_t* second = harness.makeSensor("/w/b/imu", restingBody());
    ovsensors_provider_sensor_t* third = harness.makeSensor("/w/c/imu", restingBody());
    const std::size_t created = harness.world->transformReads();

    // Each sensor reads its own body, once per step.
    harness.release(harness.stepOk({ first, second, third }, 0.1));
    CHECK(harness.world->transformReads() == created + 3);
    CHECK(harness.world->lastTransformPaths() == 1);

    // Only the sensors in a step are read, and a step with none reads nothing.
    harness.release(harness.stepOk({ second }, 0.1));
    CHECK(harness.world->transformReads() == created + 4);
    harness.release(harness.stepOk({}, 0.1));
    CHECK(harness.world->transformReads() == created + 4);
}

TEST_CASE("a non-finite body state fails the sensor, not the step")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    harness.world->state("/w/body/imu").linearVelocity = vec3(std::nan(""), 0.0, 0.0);
    const Harness::Sample sample = harness.sampleOnce(sensor, 0.1);
    CHECK(sample.status == OVSENSORS_API_OP_FAILED);
    CHECK_FALSE(sample.error.empty());
    CHECK(sample.frames == 0);

    harness.world->state("/w/body/imu") = restingBody();
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, std::nan(""));
    CHECK(harness.sampleOnce(sensor, 0.1).status == OVSENSORS_API_OP_FAILED);
}

TEST_CASE("an engine that reports no accelerations fails the IMU at creation, saying why")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    harness.world->reportAccelerations = false;
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.create("/w/body/imu", &sensor) != OVSENSORS_API_SUCCESS);
    CHECK(sensor == nullptr);
    const std::string error = harness.lastError();
    CHECK(error.find("accelerations") != std::string::npos);
    CHECK(error.find("MuJoCo-Warp") != std::string::npos);

    harness.world->reportAccelerations = true;
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a step that runs out of memory while its sensors compute asks for a reset and leaves no operation")
{
    Harness harness(true, {}, true);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    harness.sampleOnce(sensor, 0.5);
    CHECK(harness.sampleOnce(sensor, 0.5).valid);

    harness.world->throwBadAlloc = true;
    const ovsensors_enqueue_result_t failed = harness.step({ sensor }, 0.5);
    CHECK(failed.status == OVSENSORS_API_RESET_REQUIRED);
    CHECK(failed.op_index == OVSENSORS_INVALID_OP_ID);
    CHECK(harness.lastError().find("out of memory") != std::string::npos);
    harness.world->throwBadAlloc = false;

    // Until a reset, every step is refused without reading a body.
    const std::size_t reads = harness.world->readCount();
    CHECK(harness.step({ sensor }, 0.5).status == OVSENSORS_API_RESET_REQUIRED);
    CHECK(harness.step({}, 0.5).status == OVSENSORS_API_RESET_REQUIRED);
    CHECK(harness.world->readCount() == reads);

    // The failed step left no operation, so the reset is accepted; the sensor then starts over from its history.
    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 1.0, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    const Harness::Sample first = harness.sampleOnce(sensor, 0.5);
    CHECK_FALSE(first.valid);
    CHECK(first.endTime == doctest::Approx(1.5));
    CHECK(harness.sampleOnce(sensor, 0.5).valid);
}

TEST_CASE("a step that fails before any sensor computes asks for no reset")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    auto* unknown = reinterpret_cast<ovsensors_provider_sensor_t*>(static_cast<std::uintptr_t>(0x1000));
    CHECK(harness.step({ sensor, unknown }, 0.5).status == OVSENSORS_API_INVALID_HANDLE);
    CHECK(harness.step({ sensor }, 0.0).status == OVSENSORS_API_OP_FAILED);
    const Harness::Sample next = harness.sampleOnce(sensor, 0.5);
    CHECK(next.status == OVSENSORS_API_SUCCESS);
    CHECK(next.endTime == doctest::Approx(0.5));
}

TEST_CASE("step validates its handles before any effect")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    auto* unknown = reinterpret_cast<ovsensors_provider_sensor_t*>(static_cast<std::uintptr_t>(0x1000));

    const std::size_t before = harness.world->readCount();
    CHECK(harness.step({ sensor, unknown }, 0.1).status == OVSENSORS_API_INVALID_HANDLE);
    CHECK(harness.step({ sensor, sensor }, 0.1).status == OVSENSORS_API_INVALID_HANDLE);
    CHECK(harness.world->readCount() == before);
    CHECK(harness.step({ sensor }, 0.0).status == OVSENSORS_API_OP_FAILED);
    CHECK(harness.step({ sensor }, std::nan("")).status == OVSENSORS_API_OP_FAILED);
}

TEST_CASE("a step with no sensors yields an empty result set")
{
    Harness harness;
    const ovsensors_op_id_t op = harness.stepOk({}, 0.1);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    CHECK(results.group_count == 0);
    harness.release(op);
}

TEST_CASE("fetch is repeatable and release consumes the operation")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.1);
    const ovsensors_provider_result_set_t first = harness.fetch(op);
    const ovsensors_provider_result_set_t second = harness.fetch(op);
    CHECK(first.groups == second.groups);
    harness.release(op);
    CHECK(harness.provider.vtable->release_result_set(harness.provider.context, op) == OVSENSORS_API_INVALID_HANDLE);
    ovsensors_provider_result_set_t results{};
    CHECK(harness.provider.vtable->fetch_result_set(harness.provider.context, op, OVSENSORS_TIMEOUT_POLL, &results) ==
          OVSENSORS_API_INVALID_HANDLE);
}

TEST_CASE("a mapping outlives its operation")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    harness.sampleOnce(sensor, 0.5);

    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.5);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    REQUIRE(results.group_count == 1);
    REQUIRE(results.groups[0].frame_count == 1);
    // Each tensor is an output of its own: SpecificForce comes first.
    REQUIRE(results.groups[0].frames[0].output_count == 4);
    CHECK(toStd(results.groups[0].frames[0].outputs[0].name) == "SpecificForce");
    CHECK(toStd(results.groups[0].frames[0].outputs[2].name) == "Orientation");
    const std::uint64_t output = results.groups[0].frames[0].outputs[0].provider_output_handle;

    // The payload is CPU memory, so a CUDA request is refused, and the default and CPU requests are served.
    ovsensors_provider_mapped_t refused{};
    const ovsensors_map_output_description_t cudaRequest{ OVSENSORS_MAP_DEVICE_TYPE_CUDA, 0 };
    CHECK(harness.provider.vtable->map_output(harness.provider.context, output, &cudaRequest, OVSENSORS_TIMEOUT_POLL,
                                              &refused) == OVSENSORS_API_NOT_SUPPORTED);
    CHECK(refused.provider_map_handle == 0);
    ovsensors_provider_mapped_t mapped{};
    REQUIRE(harness.provider.vtable->map_output(
                harness.provider.context, output, nullptr, OVSENSORS_TIMEOUT_POLL, &mapped) == OVSENSORS_API_SUCCESS);
    CHECK(mapped.status == OVSENSORS_EVENT_COMPLETED);
    CHECK(mapped.cuda_sync.stream == 0);
    CHECK(mapped.cuda_sync.wait_event == 0);
    CHECK(mapped.provider_map_handle != 0);

    harness.release(op);
    // The operation is gone, but the mapped payload must still be intact.
    Mapped copy;
    Harness::copy(mapped, &copy);
    CHECK(toStd(mapped.name) == "SpecificForce");
    CHECK(copy.specificForce[2] == doctest::Approx(g_kGravity));
    CHECK(mapped.tensors[0].dl->device.device_type == kDLCPU);
    CHECK(mapped.tensors[0].dl->dtype.code == kDLFloat);
    CHECK(mapped.tensors[0].dl->dtype.bits == 64);
    CHECK(mapped.tensors[0].dl->ndim == 1);
    CHECK(mapped.tensors[0].dl->shape[0] == 3);

    // A released output can no longer be mapped, and an unmapped handle is gone.
    ovsensors_provider_mapped_t again{};
    CHECK(harness.provider.vtable->map_output(harness.provider.context, output, &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL,
                                              &again) == OVSENSORS_API_INVALID_HANDLE);
    CHECK(harness.provider.vtable->unmap_output(harness.provider.context, mapped.provider_map_handle, {}) ==
          OVSENSORS_API_SUCCESS);
    CHECK(harness.provider.vtable->unmap_output(harness.provider.context, mapped.provider_map_handle, {}) ==
          OVSENSORS_API_INVALID_HANDLE);
}

TEST_CASE("a sensor in a live operation cannot be destroyed")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.1);
    CHECK(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_BUSY);
    harness.release(op);
    CHECK(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_SUCCESS);
    CHECK(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_INVALID_HANDLE);
}

TEST_CASE("reset restarts the clock and every sensor's history")
{
    Harness harness(true, {}, true);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    harness.sampleOnce(sensor, 0.5);
    CHECK(harness.sampleOnce(sensor, 0.5).valid);

    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 10.0, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    const Harness::Sample first = harness.sampleOnce(sensor, 0.5);
    CHECK_FALSE(first.valid);
    CHECK(first.endTime == doctest::Approx(10.5));
    CHECK(harness.sampleOnce(sensor, 0.5).valid);
}

TEST_CASE("reset refuses while an operation is live")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.1);
    CHECK(harness.provider.vtable->reset(harness.provider.context, 0.0, OVSENSORS_TIMEOUT_POLL) ==
          OVSENSORS_API_OP_FAILED);
    harness.release(op);
    CHECK(harness.provider.vtable->reset(harness.provider.context, std::nan(""), OVSENSORS_TIMEOUT_POLL) ==
          OVSENSORS_API_OP_FAILED);
    CHECK(harness.provider.vtable->reset(harness.provider.context, 0.0, OVSENSORS_TIMEOUT_POLL) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a sample exactly at the clock origin belongs to no step")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    // After a reset to t = 1.0 the sample at 1.0 is the origin; the first emitted is at 1.1.
    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 1.0, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    const Harness::Sample sample = harness.sampleOnce(sensor, 0.1);
    REQUIRE(sample.frames == 1);
    CHECK(sample.endTime == doctest::Approx(1.1));
}

TEST_CASE("many small steps do not drift the clock")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    Harness::Sample last;
    for (int i = 0; i < 100000; ++i)
    {
        last = harness.sampleOnce(sensor, 0.001);
    }
    CHECK(last.endTime == doctest::Approx(100.0).epsilon(1e-12));
}

TEST_CASE("destroying the provider releases its bodies")
{
    auto world = std::make_shared<MockSimulationData>();
    world->addBody("/w/body/imu", restingBody());
    ProviderConfig config;
    config.name = "p";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(world, config, &provider) == OVSENSORS_API_SUCCESS);
    int stageStorage = 0;
    ovstage_instance_t* stage = reinterpret_cast<ovstage_instance_t*>(&stageStorage);
    REQUIRE(provider.vtable->attach_ovstage(provider.context, stage) == OVSENSORS_API_SUCCESS);
    ovsensors_provider_sensor_t* sensor = nullptr;
    const std::string path = "/w/body/imu";
    const ovx_string_t source = str(path);
    const std::string schema = g_kSchema;
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &source;
    descriptor.source_count = 1;
    descriptor.schema = str(schema);
    REQUIRE(provider.vtable->create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_SUCCESS);

    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a long reader error is capped so one sensor cannot fail the whole result set")
{
    Harness harness;
    ovsensors_provider_sensor_t* bad = harness.makeSensor("/w/bad/imu", {});
    ovsensors_provider_sensor_t* good = harness.makeSensor("/w/good/imu", {});
    harness.world->setFailing("/w/bad/imu");
    harness.world->failureMessage = std::string(5000, 'x');

    const ovsensors_op_id_t op = harness.stepOk({ bad, good }, 0.5);
    const auto results = harness.fetch(op);
    REQUIRE(results.group_count == 2);
    CHECK(results.groups[0].status == OVSENSORS_API_OP_FAILED);
    CHECK(results.groups[0].error_message.length == 1024);
    CHECK(results.groups[1].status == OVSENSORS_API_SUCCESS);
    harness.release(op);
}

TEST_CASE("the error cap does not split a UTF-8 character")
{
    Harness harness;
    ovsensors_provider_sensor_t* bad = harness.makeSensor("/w/bad/imu", {});
    harness.world->setFailing("/w/bad/imu");
    // The two-byte character straddles the cap: its first byte is byte 1023, its second would be byte 1024.
    harness.world->failureMessage = std::string(1023, 'x') + "\xC3\xA9" + std::string(100, 'y');

    const ovsensors_op_id_t op = harness.stepOk({ bad }, 0.5);
    const auto results = harness.fetch(op);
    REQUIRE(results.group_count == 1);
    CHECK(results.groups[0].error_message.length == 1023);
    harness.release(op);
}

TEST_CASE("a failed or held group ahead of a framed group does not take its frame")
{
    Harness harness;
    ovsensors_provider_sensor_t* bad = harness.makeSensor("/w/bad/imu", {});
    ovsensors_provider_sensor_t* good = harness.makeSensor("/w/good/imu", {});
    harness.world->setFailing("/w/bad/imu");

    const ovsensors_op_id_t op = harness.stepOk({ bad, good }, 0.5);
    const auto sample = harness.read(harness.fetch(op), 1);
    CHECK(sample.status == OVSENSORS_API_SUCCESS);
    CHECK(sample.frames == 1);
    CHECK(sample.endTime == doctest::Approx(0.5));
    harness.release(op);
}

TEST_CASE("a malformed authored start is refused")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", {});
    ovsensors_provider_sensor_t* sensor = nullptr;
    harness.start = { 5, 0 };
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    harness.start = { 1, -2 };
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    harness.start = { 0, 0 };
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("extreme authored rates stay defined")
{
    Harness harness;
    ovsensors_provider_sensor_t* fast = harness.makeSensor("/w/fast/imu", {}, { INT64_MAX, 1 });
    ovsensors_provider_sensor_t* slow = harness.makeSensor("/w/slow/imu", {}, { 1, INT64_MAX });
    const ovsensors_op_id_t op = harness.stepOk({ fast, slow }, 1.0e9);
    const auto results = harness.fetch(op);
    CHECK(results.group_count == 2);
    harness.release(op);
}

namespace
{

constexpr char g_kCounterSchema[] = "TestCounterAPI";

/**
 * A second sensor type: counts the steps it has taken since its last reset, and fails on one chosen step. It can also
 * run out of memory on one chosen call of compute(), counted across every sensor that shares the call counter.
 */
class CountingSensor final : public Sensor
{
public:
    explicit CountingSensor(int failOn, std::shared_ptr<int> calls = nullptr, int outOfMemoryAt = 0)
        : m_failOn(failOn), m_calls(std::move(calls)), m_outOfMemoryAt(outOfMemoryAt)
    {
    }

    std::optional<Sample> compute(Duration) override
    {
        ++m_count;
        if (m_calls && ++*m_calls == m_outOfMemoryAt)
        {
            throw std::bad_alloc();
        }
        if (m_count == m_failOn)
        {
            throw std::runtime_error("counter failed");
        }
        return _invalidSampleWith(static_cast<double>(m_count));
    }

    void reset() noexcept override
    {
        m_count = 0;
    }

    Sample invalidSample() const override
    {
        return _invalidSampleWith(0.0);
    }

private:
    static Sample _invalidSampleWith(double value)
    {
        return Sample{ { SampleTensor{ "value", isaacsim::common::array::Array(std::vector<double>{ value }) } } };
    }

    int m_count = 0;
    int m_failOn;
    std::shared_ptr<int> m_calls;
    int m_outOfMemoryAt;
};

class CountingModel final : public SensorModel
{
public:
    explicit CountingModel(int failOn,
                           std::string schema = g_kCounterSchema,
                           std::shared_ptr<int> calls = nullptr,
                           int outOfMemoryAt = 0)
        : m_schema(std::move(schema)), m_failOn(failOn), m_calls(std::move(calls)), m_outOfMemoryAt(outOfMemoryAt)
    {
    }

    const std::string& schema() const override
    {
        return m_schema;
    }

    std::unique_ptr<Sensor> create(const std::shared_ptr<isaacsim::common::interfaces::IContext>&,
                                   const SensorSpec&) const override
    {
        return std::make_unique<CountingSensor>(m_failOn, m_calls, m_outOfMemoryAt);
    }

private:
    std::string m_schema;
    int m_failOn;
    std::shared_ptr<int> m_calls;
    int m_outOfMemoryAt;
};

} // namespace

namespace
{

constexpr char g_kElapsedSchema[] = "TestElapsedAPI";

/** A sensor that records the step length that each compute() receives. */
class ElapsedSensor final : public Sensor
{
public:
    explicit ElapsedSensor(std::shared_ptr<std::vector<Duration>> lengths) : m_lengths(std::move(lengths))
    {
    }

    std::optional<Sample> compute(Duration elapsed) override
    {
        m_lengths->push_back(elapsed);
        return invalidSample();
    }

    void reset() noexcept override
    {
    }

    Sample invalidSample() const override
    {
        return Sample{ { SampleTensor{ "value", isaacsim::common::array::Array(std::vector<double>{ 0.0 }) } } };
    }

private:
    std::shared_ptr<std::vector<Duration>> m_lengths;
};

class ElapsedModel final : public SensorModel
{
public:
    explicit ElapsedModel(std::shared_ptr<std::vector<Duration>> lengths) : m_lengths(std::move(lengths))
    {
    }

    const std::string& schema() const override
    {
        return m_schema;
    }

    std::unique_ptr<Sensor> create(const std::shared_ptr<isaacsim::common::interfaces::IContext>&,
                                   const SensorSpec&) const override
    {
        return std::make_unique<ElapsedSensor>(m_lengths);
    }

private:
    std::string m_schema = g_kElapsedSchema;
    std::shared_ptr<std::vector<Duration>> m_lengths;
};

} // namespace

TEST_CASE("a sensor receives each step's length in integer nanoseconds, converted from ovsensors' seconds")
{
    auto lengths = std::make_shared<std::vector<Duration>>();
    Harness harness(true, { std::make_shared<ElapsedModel>(lengths) });
    harness.world->addBody("/w/elapsed", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/elapsed", &sensor, { 0, 0 }, g_kElapsedSchema) == OVSENSORS_API_SUCCESS);
    // A host that keeps integer nanoseconds hands ovsensors seconds; the provider recovers the nanoseconds exactly.
    for (const std::int64_t nanoseconds : { std::int64_t{ 16'666'667 }, std::int64_t{ 1'000'000 }, std::int64_t{ 1 } })
    {
        harness.release(harness.stepOk({ sensor }, static_cast<double>(nanoseconds) * 1e-9));
    }
    CHECK(*lengths == std::vector<Duration>{ Duration(16'666'667), Duration(1'000'000), Duration(1) });
}

TEST_CASE("steps that are not whole nanoseconds keep the clock on ovsensors' time, with no drift")
{
    // 1/120 s physics for an hour, with a 60 Hz sensor. Rounding each step on its own would lose a third of a
    // nanosecond per step, and the sensor's frames would start coming a step late.
    auto lengths = std::make_shared<std::vector<Duration>>();
    Harness harness(true, { std::make_shared<ElapsedModel>(lengths) });
    harness.world->addBody("/w/elapsed", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/elapsed", &sensor, { 60, 1 }, g_kElapsedSchema) == OVSENSORS_API_SUCCESS);
    constexpr int kSteps = 432000;
    int frames = 0;
    int lateFrames = 0;
    double lastEnd = 0.0;
    for (int step = 1; step <= kSteps; ++step)
    {
        const ovsensors_op_id_t op = harness.stepOk({ sensor }, 1.0 / 120.0);
        const ovsensors_provider_result_set_t results = harness.fetch(op);
        REQUIRE(results.group_count == 1);
        if (results.groups[0].frame_count == 1)
        {
            ++frames;
            lateFrames += step % 2 != 0 ? 1 : 0;
            lastEnd = results.groups[0].frames[0].frame_end_time;
        }
        harness.release(op);
    }
    CHECK(frames == kSteps / 2);
    CHECK(lateFrames == 0);
    CHECK(lastEnd == doctest::Approx(3600.0).epsilon(1e-15));
    // Each length is the difference of two rounded times, so the lengths add up to the hour exactly.
    REQUIRE(lengths->size() == static_cast<std::size_t>(kSteps));
    std::int64_t total = 0;
    bool wholeOrNext = true;
    for (const Duration length : *lengths)
    {
        total += length.count();
        wholeOrNext = wholeOrNext && (length.count() == 8'333'333 || length.count() == 8'333'334);
    }
    CHECK(wholeOrNext);
    CHECK(total == std::int64_t{ 3'600'000'000'000 });
}

TEST_CASE("a step shorter than half a nanosecond lasts zero nanoseconds, and such steps still add up")
{
    auto lengths = std::make_shared<std::vector<Duration>>();
    Harness harness(true, { std::make_shared<ElapsedModel>(lengths) });
    harness.world->addBody("/w/elapsed", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/elapsed", &sensor, { 0, 0 }, g_kElapsedSchema) == OVSENSORS_API_SUCCESS);
    for (int step = 0; step < 10; ++step)
    {
        harness.release(harness.stepOk({ sensor }, 1e-10));
    }
    REQUIRE(lengths->size() == 10);
    std::int64_t total = 0;
    for (const Duration length : *lengths)
    {
        CHECK(length.count() >= 0);
        CHECK(length.count() <= 1);
        total += length.count();
    }
    CHECK(total == 1);
}

TEST_CASE("a step or a reset that would take the nanosecond clock past its range is refused before any sensor computes")
{
    auto lengths = std::make_shared<std::vector<Duration>>();
    Harness harness(true, { std::make_shared<ElapsedModel>(lengths) });
    harness.world->addBody("/w/elapsed", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/elapsed", &sensor, { 0, 0 }, g_kElapsedSchema) == OVSENSORS_API_SUCCESS);

    // Past the 292 years that int64 nanoseconds hold.
    CHECK(harness.step({ sensor }, 1e10).status == OVSENSORS_API_OP_FAILED);
    CHECK(harness.provider.vtable->reset(harness.provider.context, 1e10, OVSENSORS_TIMEOUT_POLL) ==
          OVSENSORS_API_OP_FAILED);
    // A step that would carry the clock past the range is refused too.
    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 9.0e9, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    CHECK(harness.step({ sensor }, 5.0e8).status == OVSENSORS_API_OP_FAILED);
    CHECK(lengths->empty());

    // None of them asks for a reset: the next step is served.
    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.5);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    REQUIRE(results.group_count == 1);
    CHECK(results.groups[0].status == OVSENSORS_API_SUCCESS);
    REQUIRE(results.groups[0].frame_count == 1);
    CHECK(results.groups[0].frames[0].frame_end_time == doctest::Approx(9.0e9 + 0.5));
    harness.release(op);
    CHECK(*lengths == std::vector<Duration>{ std::chrono::milliseconds(500) });
}

TEST_CASE("the provider factory refuses a missing provider output, saying why")
{
    auto context = std::make_shared<MockSimulationData>();
    const ProviderConfig config{ "test.no_output", defaultModels() };
    std::string diagnostic;
    CHECK(isaacsim::sensors::physics::providers::details::createProviderWithDiagnostic(
              context, config, nullptr, diagnostic) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(diagnostic == "missing provider output");
}

TEST_CASE("both physics provider factories reject a custom model with an empty schema")
{
    auto context = std::make_shared<MockSimulationData>();
    const ProviderConfig config{ "test.empty_schema", { std::make_shared<CountingModel>(0, "") } };

    const ovsensors_provider_vtable_t originalTable{};
    ovsensors_provider_t provider{ &originalTable, nullptr };
    CHECK(createProvider(context, config, &provider) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(provider.vtable == &originalTable);
    CHECK(provider.context == nullptr);

    auto created = makePhysicsProvider(context, config.name, config.models);
    REQUIRE_FALSE(created.hasValue());
    CHECK(created.getError().code == isaacsim::common::interfaces::StatusCode::eInvalidArgument);
    CHECK(created.getError().message.find("empty schema") != std::string::npos);
}

TEST_CASE("a caller can extend defaultModels with its own models")
{
    SensorModels models = defaultModels();
    models.push_back(std::make_shared<CountingModel>(3));
    ProviderConfig config;
    config.name = "test.extended";
    config.models = models;
    auto context = std::make_shared<MockSimulationData>();
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(context, config, &provider) == OVSENSORS_API_SUCCESS);
    const ovsensors_provider_claims_t* claims = provider.vtable->claims(provider.context);
    REQUIRE(claims->schema_id_count == 4);
    CHECK(toStd(claims->schema_ids[0]) == g_kImuSchema);
    CHECK(toStd(claims->schema_ids[1]) == g_kJointStateSchema);
    CHECK(toStd(claims->schema_ids[2]) == g_kContactSchema);
    CHECK(toStd(claims->schema_ids[3]) == g_kCounterSchema);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("one provider serves several sensor types and routes each sensor by its schema")
{
    auto world = std::make_shared<MockSimulationData>();
    world->addBody("/w/body/imu", restingBody());
    ProviderConfig config;
    config.name = "test.multi";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema), std::make_shared<CountingModel>(3) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(world, config, &provider) == OVSENSORS_API_SUCCESS);
    const ovsensors_provider_vtable_t& slots = *provider.vtable;

    const ovsensors_provider_claims_t* claims = slots.claims(provider.context);
    REQUIRE(claims->schema_id_count == 2);
    CHECK(toStd(claims->schema_ids[0]) == g_kSchema);
    CHECK(toStd(claims->schema_ids[1]) == g_kCounterSchema);

    int stageStorage = 0;
    REQUIRE(slots.attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    const std::string imuPath = "/w/body/imu";
    const std::string counterPath = "/w/any";
    const std::string imuSchema = g_kSchema;
    const std::string counterSchema = g_kCounterSchema;
    const std::string otherSchema = "TestOtherAPI";
    const ovx_string_t imuSource = str(imuPath);
    const ovx_string_t counterSource = str(counterPath);
    const auto create = [&](const ovx_string_t& source, const std::string& schema, ovsensors_provider_sensor_t** out)
    {
        ovsensors_descriptor_t descriptor{};
        descriptor.sources = &source;
        descriptor.source_count = 1;
        descriptor.schema = str(schema);
        return slots.create_sensor(provider.context, &descriptor, 1, out);
    };
    ovsensors_provider_sensor_t* imu = nullptr;
    ovsensors_provider_sensor_t* counter = nullptr;
    ovsensors_provider_sensor_t* other = nullptr;
    REQUIRE(create(imuSource, imuSchema, &imu) == OVSENSORS_API_SUCCESS);
    REQUIRE(create(counterSource, counterSchema, &counter) == OVSENSORS_API_SUCCESS);
    CHECK(create(counterSource, otherSchema, &other) == OVSENSORS_API_NOT_SUPPORTED);

    const std::vector<ovsensors_provider_sensor_t*> both{ imu, counter };
    const auto stepAndFetch = [&](ovsensors_provider_result_set_t* results)
    {
        ovsensors_provider_step_desc_t desc{};
        desc.ordinal = 1;
        desc.delta_time = 0.01;
        desc.sensors = both.data();
        desc.sensor_count = both.size();
        const ovsensors_enqueue_result_t stepped = slots.step(provider.context, &desc);
        REQUIRE(stepped.status == OVSENSORS_API_SUCCESS);
        REQUIRE(slots.fetch_result_set(provider.context, stepped.op_index, OVSENSORS_TIMEOUT_POLL, results) ==
                OVSENSORS_API_SUCCESS);
        return stepped.op_index;
    };
    /** The first frame's first output name and its single tensor's first value, with the tensor's name. */
    const auto outputOf = [&](const ovsensors_provider_sensor_result_t& group, std::string* output, std::string* tensor,
                              double* first, size_t* tensors)
    {
        const ovsensors_provider_output_t& out = group.frames[0].outputs[0];
        *output = toStd(out.name);
        ovsensors_provider_mapped_t mapped{};
        REQUIRE(slots.map_output(provider.context, out.provider_output_handle, &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL,
                                 &mapped) == OVSENSORS_API_SUCCESS);
        *tensors = mapped.tensor_count;
        *tensor = toStd(mapped.tensors[0].name);
        *first = static_cast<const double*>(mapped.tensors[0].dl->data)[0];
        REQUIRE(slots.unmap_output(provider.context, mapped.provider_map_handle, {}) == OVSENSORS_API_SUCCESS);
    };

    for (int step = 1; step <= 2; ++step)
    {
        ovsensors_provider_result_set_t results{};
        const ovsensors_op_id_t op = stepAndFetch(&results);
        REQUIRE(results.group_count == 2);
        std::string output, tensor;
        double first = 0.0;
        size_t tensors = 0;
        REQUIRE(results.groups[0].frame_count == 1);
        outputOf(results.groups[0], &output, &tensor, &first, &tensors);
        CHECK(results.groups[0].frames[0].output_count == 4);
        CHECK(output == "SpecificForce");
        CHECK(tensors == 1);
        CHECK(tensor == "SpecificForce");
        REQUIRE(results.groups[1].frame_count == 1);
        outputOf(results.groups[1], &output, &tensor, &first, &tensors);
        CHECK(output == "value");
        CHECK(tensors == 1);
        CHECK(tensor == "value");
        CHECK(first == doctest::Approx(static_cast<double>(step)));
        REQUIRE(slots.release_result_set(provider.context, op) == OVSENSORS_API_SUCCESS);
    }

    // The counter fails on its third step; the IMU beside it is unaffected, and the counter restarts afterwards.
    ovsensors_provider_result_set_t results{};
    const ovsensors_op_id_t failing = stepAndFetch(&results);
    REQUIRE(results.group_count == 2);
    CHECK(results.groups[0].status == OVSENSORS_API_SUCCESS);
    CHECK(results.groups[1].status == OVSENSORS_API_OP_FAILED);
    CHECK(toStd(results.groups[1].error_message) == "counter failed");
    REQUIRE(slots.release_result_set(provider.context, failing) == OVSENSORS_API_SUCCESS);
    ovsensors_provider_result_set_t after{};
    const ovsensors_op_id_t next = stepAndFetch(&after);
    std::string output, tensor;
    double first = 0.0;
    size_t tensors = 0;
    REQUIRE(after.groups[1].frame_count == 1);
    outputOf(after.groups[1], &output, &tensor, &first, &tensors);
    CHECK(first == doctest::Approx(1.0));
    REQUIRE(slots.release_result_set(provider.context, next) == OVSENSORS_API_SUCCESS);

    REQUIRE(slots.destroy_sensor(provider.context, counter) == OVSENSORS_API_SUCCESS);
    REQUIRE(slots.destroy_sensor(provider.context, imu) == OVSENSORS_API_SUCCESS);
    REQUIRE(slots.detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("sensors compute in place, and a step that fails after one of them computed asks for a reset of all")
{
    // Two counters share a call count; the fourth call, the second counter's in the second step, runs out of memory
    // after the first counter has counted that step.
    auto calls = std::make_shared<int>(0);
    auto world = std::make_shared<MockSimulationData>();
    ProviderConfig config;
    config.name = "test.in_place";
    config.models = { std::make_shared<CountingModel>(0, g_kCounterSchema, calls, 4) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(world, config, &provider) == OVSENSORS_API_SUCCESS);
    const ovsensors_provider_vtable_t& slots = *provider.vtable;
    int stageStorage = 0;
    REQUIRE(slots.attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    const std::string schema = g_kCounterSchema;
    const std::string firstPath = "/w/first";
    const std::string secondPath = "/w/second";
    const auto create = [&](const std::string& path)
    {
        const ovx_string_t source = str(path);
        ovsensors_descriptor_t descriptor{};
        descriptor.sources = &source;
        descriptor.source_count = 1;
        descriptor.schema = str(schema);
        ovsensors_provider_sensor_t* sensor = nullptr;
        REQUIRE(slots.create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_SUCCESS);
        return sensor;
    };
    const std::vector<ovsensors_provider_sensor_t*> both{ create(firstPath), create(secondPath) };
    const auto step = [&]()
    {
        ovsensors_provider_step_desc_t desc{};
        desc.ordinal = 1;
        desc.delta_time = 0.01;
        desc.sensors = both.data();
        desc.sensor_count = both.size();
        return slots.step(provider.context, &desc);
    };
    // Each group's value: the steps its counter has taken since its last reset.
    const auto values = [&](ovsensors_op_id_t op)
    {
        ovsensors_provider_result_set_t results{};
        REQUIRE(slots.fetch_result_set(provider.context, op, OVSENSORS_TIMEOUT_POLL, &results) == OVSENSORS_API_SUCCESS);
        std::vector<double> counted;
        for (std::size_t group = 0; group < results.group_count; ++group)
        {
            REQUIRE(results.groups[group].frame_count == 1);
            ovsensors_provider_mapped_t mapped{};
            REQUIRE(slots.map_output(provider.context, results.groups[group].frames[0].outputs[0].provider_output_handle,
                                     &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL, &mapped) == OVSENSORS_API_SUCCESS);
            counted.push_back(static_cast<const double*>(mapped.tensors[0].dl->data)[0]);
            REQUIRE(slots.unmap_output(provider.context, mapped.provider_map_handle, {}) == OVSENSORS_API_SUCCESS);
        }
        REQUIRE(slots.release_result_set(provider.context, op) == OVSENSORS_API_SUCCESS);
        return counted;
    };

    const ovsensors_enqueue_result_t first = step();
    REQUIRE(first.status == OVSENSORS_API_SUCCESS);
    CHECK(values(first.op_index) == std::vector<double>{ 1.0, 1.0 });

    // The first counter counted this step before the second ran out of memory, so the clock and the sensors disagree.
    const ovsensors_enqueue_result_t failed = step();
    CHECK(failed.status == OVSENSORS_API_RESET_REQUIRED);
    CHECK(failed.op_index == OVSENSORS_INVALID_OP_ID);
    CHECK(*calls == 4);
    // Nothing computes until a reset.
    CHECK(step().status == OVSENSORS_API_RESET_REQUIRED);
    CHECK(*calls == 4);

    // The reset restarts every sensor, and the next step counts from one again.
    REQUIRE(slots.reset(provider.context, 0.0, OVSENSORS_TIMEOUT_POLL) == OVSENSORS_API_SUCCESS);
    const ovsensors_enqueue_result_t next = step();
    REQUIRE(next.status == OVSENSORS_API_SUCCESS);
    CHECK(values(next.op_index) == std::vector<double>{ 1.0, 1.0 });

    for (ovsensors_provider_sensor_t* sensor : both)
    {
        REQUIRE(slots.destroy_sensor(provider.context, sensor) == OVSENSORS_API_SUCCESS);
    }
    REQUIRE(slots.detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a body stays resolved until its sensor is destroyed, also after a step that failed as a whole")
{
    Harness harness;
    ovsensors_provider_sensor_t* first = harness.makeSensor("/w/a/imu", restingBody());
    ovsensors_provider_sensor_t* second = harness.makeSensor("/w/b/imu", restingBody());
    for (int step = 0; step < 3; ++step)
    {
        harness.release(harness.stepOk({ first, second }, 0.01));
    }
    // A step that fails part-way releases nothing; the sensors keep their bodies through the reset that it asks for.
    harness.world->throwBadAlloc = true;
    CHECK(harness.step({ first, second }, 0.01).status == OVSENSORS_API_RESET_REQUIRED);
    harness.world->throwBadAlloc = false;
    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 0.0, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    harness.release(harness.stepOk({ first, second }, 0.01));

    REQUIRE(harness.provider.vtable->destroy_sensor(harness.provider.context, first) == OVSENSORS_API_SUCCESS);
    REQUIRE(destroyProvider(&harness.provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("an IMU product must name exactly one prim")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    const std::string path = "/w/body/imu";
    const std::string schema = g_kSchema;
    const std::array<ovx_string_t, 2> sources{ str(path), str(path) };
    for (const size_t count : { size_t{ 0 }, size_t{ 2 } })
    {
        ovsensors_descriptor_t descriptor{};
        descriptor.sources = count == 0 ? nullptr : sources.data();
        descriptor.source_count = count;
        descriptor.schema = str(schema);
        ovsensors_provider_sensor_t* sensor = nullptr;
        CHECK(harness.provider.vtable->create_sensor(harness.provider.context, &descriptor, 1, &sensor) ==
              OVSENSORS_API_INVALID_ARGUMENT);
        CHECK(sensor == nullptr);
        CHECK(harness.lastError().find("exactly one") != std::string::npos);
    }
}

namespace
{

constexpr char g_kScriptedSchema[] = "TestScriptedAPI";

/** How a scripted sensor misbehaves, to check what the provider guards against. */
enum class Misbehavior
{
    eNoSensor, ///< The model returns no sensor.
    eCreateThrows, ///< The model throws an ordinary exception when it creates the sensor.
    eCreateOutOfMemory, ///< The model runs out of memory when it creates the sensor.
    eCreateThrowsNonStd, ///< The model throws something that is not a std::exception when it creates the sensor.
    eBadDtype, ///< A sample's tensor is float32, which the provider does not serve.
    eDuplicateName, ///< A sample has two tensors of one name, which would be two outputs of one name.
    eNoTensors, ///< A sample has no tensors, so no outputs.
    eThrowsNonStd, ///< step() throws something that is not a std::exception.
    eReadThrows, ///< compute() throws, as when the sensor's body cannot be read.
    eInvalidSampleThrows, ///< compute() has no sample yet and invalidSample() throws.
    eInvalidSampleThrowsNonStd, ///< compute() has no sample yet and invalidSample() throws a non-std value.
    eUnnamedTensor, ///< A sample's tensor has no name, so its output would have none.
    eLacksOutput, ///< A sample lacks an output that the invalid sample declares; not a misbehavior.
};

class ScriptedSensor final : public Sensor
{
public:
    explicit ScriptedSensor(Misbehavior mode) : m_mode(mode)
    {
    }

    std::optional<Sample> compute(Duration) override
    {
        if (m_mode == Misbehavior::eThrowsNonStd)
        {
            throw 42;
        }
        if (m_mode == Misbehavior::eReadThrows)
        {
            throw std::runtime_error("cannot read the body");
        }
        if (m_mode == Misbehavior::eInvalidSampleThrows || m_mode == Misbehavior::eInvalidSampleThrowsNonStd)
        {
            return std::nullopt;
        }
        Sample sample = invalidSample();
        if (m_mode == Misbehavior::eBadDtype)
        {
            sample.tensors[0].values = isaacsim::common::array::Array(std::vector<float>{ 1.0f, 2.0f, 3.0f });
        }
        if (m_mode == Misbehavior::eDuplicateName)
        {
            sample.tensors.push_back(sample.tensors[0]);
        }
        if (m_mode == Misbehavior::eNoTensors)
        {
            sample.tensors.clear();
        }
        if (m_mode == Misbehavior::eUnnamedTensor)
        {
            sample.tensors[0].name.clear();
        }
        if (m_mode == Misbehavior::eLacksOutput)
        {
            sample.tensors.pop_back();
        }
        return sample;
    }

    void reset() noexcept override
    {
    }

    Sample invalidSample() const override
    {
        if (m_mode == Misbehavior::eInvalidSampleThrows)
        {
            throw std::runtime_error("no layout");
        }
        if (m_mode == Misbehavior::eInvalidSampleThrowsNonStd)
        {
            throw 7;
        }
        Sample sample{ { SampleTensor{ "value", isaacsim::common::array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }) } } };
        if (m_mode == Misbehavior::eLacksOutput)
        {
            sample.tensors.push_back({ "declared", isaacsim::common::array::Array(std::vector<double>{ 0.0 }) });
        }
        return sample;
    }

private:
    Misbehavior m_mode;
};

class ScriptedModel final : public SensorModel
{
public:
    explicit ScriptedModel(Misbehavior mode) : m_mode(mode)
    {
    }

    const std::string& schema() const override
    {
        return m_schema;
    }

    std::unique_ptr<Sensor> create(const std::shared_ptr<isaacsim::common::interfaces::IContext>&,
                                   const SensorSpec&) const override
    {
        if (m_mode == Misbehavior::eNoSensor)
        {
            return nullptr;
        }
        if (m_mode == Misbehavior::eCreateThrows)
        {
            throw std::runtime_error("cannot resolve");
        }
        if (m_mode == Misbehavior::eCreateOutOfMemory)
        {
            throw std::bad_alloc();
        }
        if (m_mode == Misbehavior::eCreateThrowsNonStd)
        {
            throw 42;
        }
        return std::make_unique<ScriptedSensor>(m_mode);
    }

private:
    std::string m_schema = g_kScriptedSchema;
    Misbehavior m_mode;
};

} // namespace

namespace
{

void checkContained(Misbehavior mode)
{
    auto world = std::make_shared<MockSimulationData>();
    world->addBody("/w/body/imu", restingBody());
    ProviderConfig config;
    config.name = "test.scripted";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema),
                      std::make_shared<ScriptedModel>(mode) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(world, config, &provider) == OVSENSORS_API_SUCCESS);
    const ovsensors_provider_vtable_t& slots = *provider.vtable;
    int stageStorage = 0;
    REQUIRE(slots.attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);

    const std::string path = "/w/body/imu";
    const std::string imuSchema = g_kSchema;
    const std::string scriptedSchema = g_kScriptedSchema;
    const ovx_string_t source = str(path);
    const auto create = [&](const std::string& schema, ovsensors_provider_sensor_t** out)
    {
        ovsensors_descriptor_t descriptor{};
        descriptor.sources = &source;
        descriptor.source_count = 1;
        descriptor.schema = str(schema);
        *out = nullptr;
        return slots.create_sensor(provider.context, &descriptor, 1, out);
    };
    ovsensors_provider_sensor_t* imu = nullptr;
    ovsensors_provider_sensor_t* scripted = nullptr;
    REQUIRE(create(imuSchema, &imu) == OVSENSORS_API_SUCCESS);
    const ovsensors_api_status_t created = create(scriptedSchema, &scripted);
    if (mode == Misbehavior::eNoSensor)
    {
        CHECK(created == OVSENSORS_API_INTERNAL);
    }
    else if (mode == Misbehavior::eCreateThrows)
    {
        CHECK(created == OVSENSORS_API_OP_FAILED);
        CHECK(toStd(slots.get_last_error(provider.context)) == "cannot resolve");
    }
    else if (mode == Misbehavior::eCreateOutOfMemory)
    {
        CHECK(created == OVSENSORS_API_OUT_OF_MEMORY);
        CHECK(toStd(slots.get_last_error(provider.context)) == "out of memory");
        CHECK(scripted == nullptr);
    }
    else if (mode == Misbehavior::eCreateThrowsNonStd)
    {
        CHECK(created == OVSENSORS_API_INTERNAL);
        CHECK(toStd(slots.get_last_error(provider.context)) == "unknown exception");
        CHECK(scripted == nullptr);
    }
    else
    {
        REQUIRE(created == OVSENSORS_API_SUCCESS);
        const std::vector<ovsensors_provider_sensor_t*> both{ imu, scripted };
        ovsensors_provider_step_desc_t desc{};
        desc.ordinal = 1;
        desc.delta_time = 0.01;
        desc.sensors = both.data();
        desc.sensor_count = both.size();
        // The misbehaving sensor fails its own group, and the step succeeds without asking for a reset.
        for (int step = 0; step < 2; ++step)
        {
            const ovsensors_enqueue_result_t stepped = slots.step(provider.context, &desc);
            REQUIRE(stepped.status == OVSENSORS_API_SUCCESS);
            ovsensors_provider_result_set_t results{};
            REQUIRE(slots.fetch_result_set(provider.context, stepped.op_index, OVSENSORS_TIMEOUT_POLL, &results) ==
                    OVSENSORS_API_SUCCESS);
            REQUIRE(results.group_count == 2);
            CHECK(results.groups[0].status == OVSENSORS_API_SUCCESS);
            if (mode == Misbehavior::eLacksOutput)
            {
                // The declared output the sample lacks is published, invalid, after the sample's own.
                REQUIRE(results.groups[1].frame_count == 1);
                const ovsensors_provider_frame_t& frame = results.groups[1].frames[0];
                REQUIRE(frame.output_count == 2);
                CHECK(toStd(frame.outputs[1].name) == "declared");
                CHECK(frame.outputs[0].validity == OVSENSORS_OUTPUT_VALID);
                CHECK(frame.outputs[1].validity == OVSENSORS_OUTPUT_INVALID);
            }
            else
            {
                CHECK(results.groups[1].status == OVSENSORS_API_OP_FAILED);
                CHECK(results.groups[1].frame_count == 0);
                const std::string error = toStd(results.groups[1].error_message);
                CHECK(!error.empty());
                if (mode == Misbehavior::eInvalidSampleThrowsNonStd)
                {
                    CHECK(error == "sensor failed with an unknown exception");
                }
                else if (mode == Misbehavior::eUnnamedTensor)
                {
                    CHECK(error == "a sensor returned a tensor without a name");
                }
            }
            REQUIRE(slots.release_result_set(provider.context, stepped.op_index) == OVSENSORS_API_SUCCESS);
        }
        REQUIRE(slots.destroy_sensor(provider.context, scripted) == OVSENSORS_API_SUCCESS);
    }
    REQUIRE(slots.destroy_sensor(provider.context, imu) == OVSENSORS_API_SUCCESS);
    // A call that succeeds clears the error of the one before it.
    CHECK(toStd(slots.get_last_error(provider.context)).empty());
    REQUIRE(slots.detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

} // namespace

TEST_CASE("a misbehaving sensor is contained, and an output its sample lacks is published invalid")
{
    for (const Misbehavior mode :
         { Misbehavior::eNoSensor, Misbehavior::eCreateThrows, Misbehavior::eCreateOutOfMemory,
           Misbehavior::eCreateThrowsNonStd, Misbehavior::eBadDtype, Misbehavior::eDuplicateName, Misbehavior::eNoTensors,
           Misbehavior::eThrowsNonStd, Misbehavior::eReadThrows, Misbehavior::eInvalidSampleThrows,
           Misbehavior::eInvalidSampleThrowsNonStd, Misbehavior::eUnnamedTensor, Misbehavior::eLacksOutput })
    {
        CAPTURE(static_cast<int>(mode));
        checkContained(mode);
    }
}

namespace
{

constexpr char g_kNoisySchema[] = "TestNoisyImuSensorAPI";

} // namespace

TEST_CASE("the NoisyImu sensor model refuses bad noise, an empty schema and a gravity that is not finite")
{
    const Array gravity = vec3(0.0, 0.0, -g_kGravity);
    ImuNoise noise;
    noise.linearAccelerationStddev = -0.1;
    CHECK_THROWS_AS(NoisyImu(noise, gravity, g_kNoisySchema), std::invalid_argument);
    noise.linearAccelerationStddev = 0.0;
    noise.angularVelocityStddev = std::nan("");
    // Without a gravity, the noise is still checked when the model is built.
    CHECK_THROWS_AS(NoisyImu{ noise }, std::invalid_argument);
    CHECK_THROWS_AS(NoisyImu(ImuNoise{}, gravity, ""), std::invalid_argument);
    CHECK_THROWS_AS(NoisyImu(ImuNoise{}, vec3(0.0, std::nan(""), 0.0), g_kNoisySchema), std::invalid_argument);
}

TEST_CASE("the noisy IMU model serves its own schema beside the ideal IMU, with noise per sensor")
{
    ImuNoise noise;
    noise.linearAccelerationStddev = 0.3;
    noise.seed = 5;
    Harness harness(true, { std::make_shared<NoisyImu>(noise, vec3(0.0, 0.0, -g_kGravity), g_kNoisySchema) });

    const auto makeNoisy = [&](const std::string& path)
    {
        harness.world->addBody(path, restingBody());
        ovsensors_provider_sensor_t* sensor = nullptr;
        REQUIRE(harness.create(path, &sensor, { 0, 0 }, g_kNoisySchema) == OVSENSORS_API_SUCCESS);
        return sensor;
    };
    ovsensors_provider_sensor_t* noisyA = makeNoisy("/w/a/imu");
    ovsensors_provider_sensor_t* noisyB = makeNoisy("/w/b/imu");
    ovsensors_provider_sensor_t* ideal = harness.makeSensor("/w/c/imu", restingBody());

    const ovsensors_op_id_t op = harness.stepOk({ noisyA, noisyB, ideal }, 0.1);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    const Harness::Sample a = harness.read(results, 0);
    const Harness::Sample b = harness.read(results, 1);
    const Harness::Sample c = harness.read(results, 2);
    harness.release(op);

    REQUIRE((a.valid && b.valid && c.valid));
    CHECK(c.data.specificForce == std::array<double, 3>{ 0.0, 0.0, g_kGravity });
    CHECK(a.data.specificForce != c.data.specificForce);
    CHECK(b.data.specificForce != c.data.specificForce);
    CHECK(a.data.specificForce != b.data.specificForce);
    CHECK(a.data.orientation == std::array<double, 4>{ 0, 0, 0, 1 });

    // A sensor's noise depends on its own seed only, so a sensor stepped alone draws what it drew beside others: no
    // generator is shared.
    Harness alone(true, { std::make_shared<NoisyImu>(noise, vec3(0.0, 0.0, -g_kGravity), g_kNoisySchema) });
    alone.world->addBody("/w/b/imu", restingBody());
    ovsensors_provider_sensor_t* soloB = nullptr;
    REQUIRE(alone.create("/w/b/imu", &soloB, { 0, 0 }, g_kNoisySchema) == OVSENSORS_API_SUCCESS);
    const ovsensors_op_id_t soloOp = alone.stepOk({ soloB }, 0.1);
    const ovsensors_provider_result_set_t soloResults = alone.fetch(soloOp);
    const Harness::Sample soloSample = alone.read(soloResults, 0);
    alone.release(soloOp);
    REQUIRE(soloSample.valid);
    CHECK(soloSample.data.specificForce == b.data.specificForce);
}

TEST_CASE("the IMU publishes the outputs of the IsaacImuSensor contract")
{
    Harness harness;
    RigidBodyState state = restingBody();
    state.linearAcceleration = vec3(1.0, 2.0, 3.0);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", state);

    const Harness::Sample sample = harness.sampleOnce(sensor, 0.5);
    REQUIRE(sample.valid);
    // CoordinateAcceleration is a with no gravity subtracted; SpecificForce is a - g.
    CHECK(sample.data.coordinateAcceleration == std::array<double, 3>{ 1.0, 2.0, 3.0 });
    CHECK(sample.data.specificForce == std::array<double, 3>{ 1.0, 2.0, 3.0 + g_kGravity });
}

TEST_CASE("an IMU averages over the filter widths authored on its prim")
{
    Harness harness;
    harness.world->setAttribute("/w/body/imu", "linearAccelerationFilterWidth", 2);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());

    // At rest a = 0, so the first sample reads +g; pushed at a = 2 the next reads 2 + g, and the average of the two.
    const Harness::Sample first = harness.sampleOnce(sensor, 0.5);
    REQUIRE(first.valid);
    CHECK(first.data.specificForce[2] == doctest::Approx(g_kGravity));
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, 2.0);
    const Harness::Sample second = harness.sampleOnce(sensor, 0.5);
    REQUIRE(second.valid);
    CHECK(second.data.specificForce[2] == doctest::Approx(g_kGravity + 1.0));
    // The angular velocity and orientation have no width authored, so they are not averaged.
    CHECK(second.data.orientation == std::array<double, 4>{ 0, 0, 0, 1 });
}

TEST_CASE("an IMU with a filter width that is not a positive integer is refused when created")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    harness.world->setAttribute("/w/body/imu", "orientationFilterWidth", 0);
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(sensor == nullptr);
    CHECK(harness.lastError().find("orientationFilterWidth") != std::string::npos);
    harness.world->setAttribute("/w/body/imu", "orientationFilterWidth", 1);
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("the provider serves an ordinary IMU prim with the noisy model when its configuration says so")
{
    ImuNoise noise;
    noise.linearAccelerationStddev = 0.3;
    noise.seed = 9;
    const Array gravity = vec3(0.0, 0.0, -g_kGravity);
    Harness noisy(true, {}, false, std::make_shared<NoisyImu>(noise, gravity, g_kSchema));
    Harness ideal;
    ovsensors_provider_sensor_t* noisySensor = noisy.makeSensor("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* idealSensor = ideal.makeSensor("/w/body/imu", restingBody());

    const Harness::Sample withNoise = noisy.sampleOnce(noisySensor, 0.5);
    const Harness::Sample without = ideal.sampleOnce(idealSensor, 0.5);
    REQUIRE((withNoise.valid && without.valid));
    // Same prim and schema; only the configured model differs.
    CHECK(without.data.specificForce == std::array<double, 3>{ 0.0, 0.0, g_kGravity });
    CHECK(withNoise.data.specificForce != without.data.specificForce);
    // The noise is shared by the two linear outputs, so they stay consistent.
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        CHECK(withNoise.data.specificForce[axis] - withNoise.data.coordinateAcceleration[axis] ==
              doctest::Approx(without.data.specificForce[axis] - without.data.coordinateAcceleration[axis]));
    }
    CHECK(withNoise.data.orientation == without.data.orientation);
}

TEST_CASE("a frame rate of zero over a positive denominator is the schema default and samples every step")
{
    Harness harness;
    // omni:sensor:frameRate defaults to (0, 1) on a sensor schema, which ovsensors reports as is: the provider's own
    // cadence, so the sensor samples on every step.
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/body/imu", &sensor, { 0, 1 }) == OVSENSORS_API_SUCCESS);
    for (int step = 0; step < 3; ++step)
    {
        const Harness::Sample sample = harness.sampleOnce(sensor, 0.25);
        REQUIRE(sample.frames == 1);
        CHECK(sample.valid);
    }
    // A negative numerator, or a zero denominator under a positive one, is still malformed.
    ovsensors_provider_sensor_t* refused = nullptr;
    CHECK(harness.create("/w/body/imu", &refused, { 1, 0 }) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(harness.create("/w/body/imu", &refused, { 0, -1 }) == OVSENSORS_API_INVALID_ARGUMENT);
}

TEST_CASE("an IMU with a local transform is refused when created, with the model's reason")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    // The stored local matrix, row-major, of a rotated IMU. TestImuSensor.cpp covers every kind of transform.
    harness.world->setAttribute("/w/body/imu", "omni:xform",
                                { 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0 });
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(sensor == nullptr);
    CHECK(harness.lastError().find("local transform") != std::string::npos);
}

TEST_CASE("an IMU at its rigid body's origin with the body's axes is served")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    harness.world->setAttribute("/w/body/imu", "omni:xform",
                                { 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0 });
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.create("/w/body/imu", &sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("an IMU path that cannot name a sensor on a body is an invalid argument, not a failed operation")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.create("imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(harness.create("/imu", &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
}

TEST_CASE("an IMU's body is read only when a sample is due")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    const std::size_t created = harness.world->transformReads();

    // Steps of 0.05 s at 10 Hz: every other step is due, and a step that is not reads nothing.
    std::size_t frames = 0;
    for (int step = 0; step < 6; ++step)
    {
        frames += harness.sampleOnce(sensor, 0.05).frames;
    }
    CHECK(frames == 3);
    CHECK(harness.world->transformReads() == created + frames);
}

TEST_CASE("the noise of an IMU advances by sample, not by physics step")
{
    ImuNoise noise;
    noise.linearAccelerationStddev = 0.3;
    noise.angularVelocityStddev = 0.03;
    noise.seed = 4;
    const Array gravity = vec3(0.0, 0.0, -g_kGravity);

    // One sample at 10 Hz, reached in two steps of 0.05 s or in one of 0.1 s: the same first draw of the noise.
    Harness fine(true, {}, false, std::make_shared<NoisyImu>(noise, gravity, g_kSchema));
    ovsensors_provider_sensor_t* fineSensor = fine.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    const Harness::Sample skipped = fine.sampleOnce(fineSensor, 0.05);
    REQUIRE(skipped.frames == 0);
    const Harness::Sample twoSteps = fine.sampleOnce(fineSensor, 0.05);

    Harness coarse(true, {}, false, std::make_shared<NoisyImu>(noise, gravity, g_kSchema));
    ovsensors_provider_sensor_t* coarseSensor = coarse.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    const Harness::Sample oneStep = coarse.sampleOnce(coarseSensor, 0.1);

    REQUIRE((twoSteps.valid && oneStep.valid));
    CHECK(twoSteps.data.specificForce == oneStep.data.specificForce);
    CHECK(twoSteps.data.angularVelocity == oneStep.data.angularVelocity);
}

TEST_CASE("a sensor that keeps history is still stepped on every step, and an IMU's filter is fed by sample")
{
    // The warmup sensor keeps history, so it is computed on every step and has no sample for its first.
    Harness warmup(true, {}, true);
    ovsensors_provider_sensor_t* history = warmup.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    const std::size_t created = warmup.world->transformReads();
    for (int step = 0; step < 4; ++step)
    {
        (void)warmup.sampleOnce(history, 0.05);
    }
    CHECK(warmup.world->transformReads() == created + 4);

    // An IMU averages over its latest samples, not its latest steps: at 10 Hz in steps of 0.05 s, a width of 2 covers
    // 0.2 s, so the second sample averages two pushes 0.1 s apart.
    Harness harness;
    harness.world->setAttribute("/w/body/imu", "linearAccelerationFilterWidth", 2);
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    (void)harness.sampleOnce(sensor, 0.05);
    const Harness::Sample first = harness.sampleOnce(sensor, 0.05); // t = 0.1: a = 0, reads +g
    REQUIRE(first.valid);
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, 4.0);
    (void)harness.sampleOnce(sensor, 0.05); // t = 0.15: not due, so this push is never read
    harness.world->state("/w/body/imu").linearAcceleration = vec3(0.0, 0.0, 2.0);
    const Harness::Sample second = harness.sampleOnce(sensor, 0.05); // t = 0.2: a = 2, reads 2 + g
    REQUIRE(second.valid);
    CHECK(second.data.specificForce[2] == doctest::Approx(g_kGravity + 1.0)); // (g + (2 + g)) / 2
}

TEST_CASE("an explicitly selected sensor is served by the model whose schema its prim applies")
{
    Harness harness(true, { std::make_shared<CountingModel>(0) });
    harness.world->addBody("/w/body/imu", restingBody());
    harness.world->setAppliedSchemas("/w/body/imu", { "OtherAPI", g_kSchema });
    ovsensors_provider_sensor_t* sensor = nullptr;
    REQUIRE(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_SUCCESS);
    // Served by the IMU, not the counter: the sample has the IMU's four tensors.
    const Harness::Sample sample = harness.sampleOnce(sensor, 1.0 / 60.0);
    CHECK(sample.status == OVSENSORS_API_SUCCESS);
    CHECK(sample.valid);
    CHECK(sample.data.specificForce[2] == doctest::Approx(g_kGravity));
}

TEST_CASE("an explicitly selected sensor whose prim applies no claimed schema, or more than one, is refused")
{
    Harness harness(true, { std::make_shared<CountingModel>(0) });
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;
    const std::string claimed = std::string("claimed: ") + g_kSchema + ", " + g_kCounterSchema;

    // A prim that applies no schema.
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK(sensor == nullptr);
    CHECK_MESSAGE(
        harness.lastError().find("apply no schema that the provider claims") != std::string::npos, harness.lastError());
    CHECK_MESSAGE(harness.lastError().find("/w/body/imu applies no schema") != std::string::npos, harness.lastError());
    CHECK_MESSAGE(harness.lastError().find(claimed) != std::string::npos, harness.lastError());

    // A joint state prim, which this provider has no model for.
    harness.world->setAppliedSchemas("/w/body/imu", { g_kJointStateSchema });
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(harness.lastError().find(std::string("/w/body/imu applies ") + g_kJointStateSchema) != std::string::npos,
                  harness.lastError());

    // A prim that applies two claimed schemas.
    harness.world->setAppliedSchemas("/w/body/imu", { g_kSchema, g_kCounterSchema });
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(harness.lastError().find("more than one schema") != std::string::npos, harness.lastError());
    CHECK(sensor == nullptr);
}

TEST_CASE("an explicitly selected sensor of several prims is served by the model whose schema every prim applies")
{
    Harness harness(true, { std::make_shared<CountingModel>(0) });
    const std::vector<std::string> prims{ "/w/a", "/w/b" };
    std::vector<ovx_string_t> sources;
    for (const std::string& prim : prims)
    {
        sources.push_back(str(prim));
    }
    const auto create = [&](ovsensors_provider_sensor_t** out)
    {
        ovsensors_descriptor_t descriptor{};
        descriptor.sources = sources.data();
        descriptor.source_count = sources.size();
        *out = nullptr;
        return harness.provider.vtable->create_sensor(harness.provider.context, &descriptor, 1, out);
    };
    ovsensors_provider_sensor_t* sensor = nullptr;
    // Each prim applies a claimed schema, but no claimed schema is applied by both.
    harness.world->setAppliedSchemas(prims[0], { g_kSchema });
    harness.world->setAppliedSchemas(prims[1], { g_kCounterSchema });
    CHECK(create(&sensor) == OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(
        harness.lastError().find("apply no schema that the provider claims") != std::string::npos, harness.lastError());
    // The first prim applies both claimed schemas and the second only the counter's: the counter serves the sensor.
    harness.world->setAppliedSchemas(prims[0], { g_kSchema, g_kCounterSchema });
    REQUIRE(create(&sensor) == OVSENSORS_API_SUCCESS);
    REQUIRE(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("an explicitly selected sensor is refused when its prims' schemas cannot be read")
{
    Harness harness;
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;

    // A sensor with no prims.
    ovsensors_descriptor_t empty{};
    CHECK(harness.provider.vtable->create_sensor(harness.provider.context, &empty, 1, &sensor) ==
          OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(harness.lastError().find("the sensor has no prims") != std::string::npos, harness.lastError());

    // A read that fails.
    harness.world->schemasFailure = "the stage is gone";
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_OP_FAILED);
    CHECK_MESSAGE(harness.lastError().find("could not read the applied schemas of /w/body/imu: the stage is gone") !=
                      std::string::npos,
                  harness.lastError());
    harness.world->schemasFailure.clear();

    // A value that is not a list of names.
    harness.world->setAttribute("/w/body/imu", "usd-schemas", 3);
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_OP_FAILED);
    CHECK_MESSAGE(
        harness.lastError().find("usd-schemas is not a list of names") != std::string::npos, harness.lastError());
    CHECK(sensor == nullptr);
}

TEST_CASE("an explicitly selected sensor is refused by a provider whose context cannot read data")
{
    // A context that serves no data: only explicit selection needs it before a sensor is created.
    class NoDataContext final : public isaacsim::common::interfaces::IContext
    {
    };
    ProviderConfig config;
    config.name = "test.nodata";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(std::make_shared<NoDataContext>(), config, &provider) == OVSENSORS_API_SUCCESS);
    int stageStorage = 0;
    REQUIRE(provider.vtable->attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    const std::string prim = "/w/body/imu";
    const ovx_string_t source = str(prim);
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &source;
    descriptor.source_count = 1;
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(provider.vtable->create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_OP_FAILED);
    const std::string error = toStd(provider.vtable->get_last_error(provider.context));
    CHECK_MESSAGE(error.find("the context cannot read the applied schemas of a prim") != std::string::npos, error);
    REQUIRE(provider.vtable->detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("an explicitly selected sensor's prim applies the schemas that either schema attribute lists")
{
    Harness harness(true, { std::make_shared<CountingModel>(0) });
    harness.world->addBody("/w/body/imu", restingBody());
    ovsensors_provider_sensor_t* sensor = nullptr;

    // A schema in the authored metadata only, as an unregistered schema is, serves the sensor.
    harness.world->setAppliedSchemas("/w/body/imu", { "OtherAPI" });
    harness.world->setAuthoredSchemas("/w/body/imu", { "OtherAPI", g_kSchema });
    REQUIRE(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_SUCCESS);
    CHECK(harness.sampleOnce(sensor, 1.0 / 60.0).valid);
    REQUIRE(harness.provider.vtable->destroy_sensor(harness.provider.context, sensor) == OVSENSORS_API_SUCCESS);
    sensor = nullptr;

    // The refusals name what the prim applies from both attributes, each once.
    harness.world->setAuthoredSchemas("/w/body/imu", { "OtherAPI", "MadeUpAPI" });
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(
        harness.lastError().find("/w/body/imu applies OtherAPI, MadeUpAPI;") != std::string::npos, harness.lastError());
    harness.world->setAppliedSchemas("/w/body/imu", { g_kSchema, "OtherAPI" });
    harness.world->setAuthoredSchemas("/w/body/imu", { "OtherAPI", g_kSchema, g_kCounterSchema });
    CHECK(harness.create("/w/body/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_NOT_SUPPORTED);
    CHECK_MESSAGE(harness.lastError().find("more than one schema") != std::string::npos, harness.lastError());
    CHECK_MESSAGE(harness.lastError().find(std::string("/w/body/imu applies ") + g_kSchema + ", OtherAPI, " +
                                           g_kCounterSchema + ";") != std::string::npos,
                  harness.lastError());
    CHECK(sensor == nullptr);
}

TEST_CASE("an explicitly selected sensor whose prim does not exist is refused as unreadable, not as schema-less")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.create("/w/nowhere/imu", &sensor, { 0, 0 }, "") == OVSENSORS_API_OP_FAILED);
    CHECK_MESSAGE(harness.lastError().find("could not read the applied schemas of /w/nowhere/imu") != std::string::npos,
                  harness.lastError());
    CHECK(sensor == nullptr);
}

TEST_CASE("a sensor whose authored start lies after the clock origin holds until its start, then samples at its rate")
{
    Harness harness;
    // 10 Hz from 0.25 s: the samples are at 0.25, 0.35, 0.45 s and on.
    harness.start = { 1, 4 };
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody(), { 10, 1 });
    // A hold is a successful group with no frame, not a failed one.
    for (int step = 0; step < 2; ++step)
    {
        CAPTURE(step);
        const Harness::Sample held = harness.sampleOnce(sensor, 0.1);
        CHECK(held.status == OVSENSORS_API_SUCCESS);
        CHECK(held.frames == 0);
    }
    const Harness::Sample first = harness.sampleOnce(sensor, 0.1);
    REQUIRE(first.frames == 1);
    CHECK(first.endTime == doctest::Approx(0.3));
    const Harness::Sample second = harness.sampleOnce(sensor, 0.1);
    REQUIRE(second.frames == 1);
    CHECK(second.endTime == doctest::Approx(0.4));

    // A reset to a time before the start holds again until the start.
    REQUIRE(harness.provider.vtable->reset(harness.provider.context, 0.1, OVSENSORS_TIMEOUT_POLL) ==
            OVSENSORS_API_SUCCESS);
    const Harness::Sample heldAfterReset = harness.sampleOnce(sensor, 0.1);
    CHECK(heldAfterReset.status == OVSENSORS_API_SUCCESS);
    CHECK(heldAfterReset.frames == 0);
    CHECK(harness.sampleOnce(sensor, 0.1).endTime == doctest::Approx(0.3));
}

TEST_CASE("every slot refuses a null context or a null required argument and leaves the provider as it was")
{
    Harness harness;
    const ovsensors_provider_vtable_t& slots = *harness.provider.vtable;
    ovsensors_provider_context_t* const context = harness.provider.context;

    // The version slot needs no context and writes only the outputs it is given. The sentinel is not a version, so
    // an unwritten output shows.
    std::uint32_t major = OVSENSORS_VERSION_MAJOR + 1;
    slots.get_api_version(nullptr, nullptr, nullptr, nullptr);
    slots.get_api_version(nullptr, &major, nullptr, nullptr);
    CHECK(major == OVSENSORS_VERSION_MAJOR);
    CHECK(slots.claims(nullptr) == nullptr);
    const ovx_string_t noError = slots.get_last_error(nullptr);
    CHECK(noError.ptr == nullptr);
    CHECK(noError.length == 0);

    ovsensors_descriptor_t descriptor{};
    ovsensors_provider_sensor_t* sensor = nullptr;
    ovsensors_provider_step_desc_t step{};
    step.delta_time = 0.1;
    ovsensors_provider_result_set_t results{};
    // A mapping left over from an earlier call, which every refusal must clear.
    const ovsensors_tensor_t staleTensor{};
    ovsensors_provider_mapped_t mapped{};
    mapped.tensors = &staleTensor;
    mapped.tensor_count = 1;
    mapped.provider_map_handle = 7;
    mapped.status = OVSENSORS_EVENT_COMPLETED;
    mapped.name = { "stale", 5 };
    mapped.version = 1;
    mapped.param_count = 1;
    CHECK(slots.attach_ovstage(nullptr, harness.stage) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.detach_ovstage(nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.create_sensor(nullptr, &descriptor, 1, &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.create_sensor(context, nullptr, 1, &sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.create_sensor(context, &descriptor, 1, nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
    const ovsensors_enqueue_result_t noContext = slots.step(nullptr, &step);
    CHECK(noContext.status == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(noContext.op_index == OVSENSORS_INVALID_OP_ID);
    const ovsensors_enqueue_result_t noStep = slots.step(context, nullptr);
    CHECK(noStep.status == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(noStep.op_index == OVSENSORS_INVALID_OP_ID);
    CHECK(slots.fetch_result_set(nullptr, 1, OVSENSORS_TIMEOUT_POLL, &results) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.fetch_result_set(context, 1, OVSENSORS_TIMEOUT_POLL, nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.map_output(nullptr, 1, &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL, &mapped) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(mapped.tensors == nullptr);
    CHECK(mapped.tensor_count == 0);
    CHECK(mapped.provider_map_handle == 0);
    CHECK(mapped.status == ovsensors_event_status_t{});
    CHECK(mapped.name.ptr == nullptr);
    CHECK(mapped.name.length == 0);
    CHECK(mapped.version == 0);
    CHECK(mapped.param_count == 0);
    CHECK(slots.map_output(context, 1, &g_kCpuRequest, OVSENSORS_TIMEOUT_POLL, nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.unmap_output(nullptr, 1, {}) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.release_result_set(nullptr, 1) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.reset(nullptr, 0.0, OVSENSORS_TIMEOUT_POLL) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.destroy_sensor(nullptr, sensor) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(slots.destroy_sensor(context, nullptr) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(sensor == nullptr);

    // The refusals left the provider attached, with its clock at zero.
    const Harness::Sample sample = harness.sampleOnce(harness.makeSensor("/w/body/imu", restingBody()), 0.5);
    CHECK(sample.frames == 1);
    CHECK(sample.endTime == doctest::Approx(0.5));
}

TEST_CASE("detaching a provider that is not attached succeeds and leaves it detached")
{
    Harness harness(false);
    CHECK(harness.provider.vtable->detach_ovstage(harness.provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(harness.step({}, 0.1).status == OVSENSORS_API_OP_FAILED);
    CHECK(harness.provider.vtable->attach_ovstage(harness.provider.context, harness.stage) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a provider made without a context refuses sensors until it is bound to one")
{
    auto world = std::make_shared<MockSimulationData>();
    world->addBody("/w/body/imu", restingBody());
    ProviderConfig config;
    config.name = "test.unbound";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(nullptr, config, &provider) == OVSENSORS_API_SUCCESS);
    int stageStorage = 0;
    REQUIRE(provider.vtable->attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    const std::string prim = "/w/body/imu";
    const std::string schema = g_kSchema;
    const ovx_string_t source = str(prim);
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &source;
    descriptor.source_count = 1;
    descriptor.schema = str(schema);
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(provider.vtable->create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_NOT_SUPPORTED);
    const std::string error = toStd(provider.vtable->get_last_error(provider.context));
    CHECK_MESSAGE(error.find("no simulation data context") != std::string::npos, error);
    CHECK(sensor == nullptr);

    isaacsim::sensors::physics::providers::details::bindProvider(provider, world, "");
    REQUIRE(provider.vtable->create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_SUCCESS);
    REQUIRE(provider.vtable->destroy_sensor(provider.context, sensor) == OVSENSORS_API_SUCCESS);
    REQUIRE(provider.vtable->detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}

TEST_CASE("a sensor or a step that counts items but passes none is refused before any effect")
{
    Harness harness;
    const std::string schema = g_kSchema;
    ovsensors_descriptor_t descriptor{};
    descriptor.source_count = 1;
    descriptor.schema = str(schema);
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(harness.provider.vtable->create_sensor(harness.provider.context, &descriptor, 1, &sensor) ==
          OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(harness.lastError() == "a nonzero source count requires sources");
    CHECK(sensor == nullptr);

    ovsensors_provider_step_desc_t step{};
    step.delta_time = 0.5;
    step.sensor_count = 1;
    const ovsensors_enqueue_result_t refused = harness.provider.vtable->step(harness.provider.context, &step);
    CHECK(refused.status == OVSENSORS_API_INVALID_HANDLE);
    CHECK(refused.op_index == OVSENSORS_INVALID_OP_ID);
    CHECK(harness.lastError() == "a nonzero sensor count requires sensors");
    // The refused step did not move the clock.
    const Harness::Sample sample = harness.sampleOnce(harness.makeSensor("/w/body/imu", restingBody()), 0.5);
    CHECK(sample.endTime == doctest::Approx(0.5));
}

TEST_CASE("an output is mapped on the CPU only: a CUDA array is not supported")
{
    Harness harness;
    ovsensors_provider_sensor_t* sensor = harness.makeSensor("/w/body/imu", restingBody());
    const ovsensors_op_id_t op = harness.stepOk({ sensor }, 0.5);
    const ovsensors_provider_result_set_t results = harness.fetch(op);
    REQUIRE(results.group_count == 1);
    REQUIRE(results.groups[0].frame_count == 1);
    const std::uint64_t output = results.groups[0].frames[0].outputs[0].provider_output_handle;

    ovsensors_provider_mapped_t refused{};
    const ovsensors_map_output_description_t cudaArray{ OVSENSORS_MAP_DEVICE_TYPE_CUDA_ARRAY, 0 };
    CHECK(harness.provider.vtable->map_output(harness.provider.context, output, &cudaArray, OVSENSORS_TIMEOUT_POLL,
                                              &refused) == OVSENSORS_API_NOT_SUPPORTED);
    CHECK(harness.lastError() == "the physics provider serves its tensors on the CPU only");
    CHECK(refused.provider_map_handle == 0);
    harness.release(op);
}

TEST_CASE("destroyProvider refuses a provider of another vtable and leaves it alive")
{
    Harness harness;
    const ovsensors_provider_vtable_t otherVtable = *harness.provider.vtable;
    ovsensors_provider_t foreign{ &otherVtable, harness.provider.context };
    CHECK(destroyProvider(&foreign) == OVSENSORS_API_INVALID_ARGUMENT);
    CHECK(foreign.context == harness.provider.context);
    // The provider still works, and the harness destroys it.
    harness.release(harness.stepOk({}, 0.1));
}

namespace
{

namespace common_interfaces = isaacsim::common::interfaces;

/** A context whose reads throw an ordinary exception, which no slot catches before its firewall. */
class ThrowingDataContext final : public common_interfaces::IContext, public common_interfaces::IData
{
public:
    common_interfaces::Result<common_interfaces::Values> read(
        const common_interfaces::Query& /*paths*/,
        std::string_view /*attribute*/,
        std::optional<common_interfaces::Timestamp> /*time*/ = std::nullopt) const override
    {
        throw std::runtime_error("the reader broke");
    }

    common_interfaces::Result<void> write(const common_interfaces::Query& /*paths*/,
                                          std::string_view /*attribute*/,
                                          common_interfaces::Values /*values*/,
                                          std::optional<common_interfaces::Timestamp> /*time*/ = std::nullopt) override
    {
        return common_interfaces::Unexpected(
            common_interfaces::Status{ common_interfaces::StatusCode::eNotSupported, "read-only" });
    }
};

} // namespace

TEST_CASE("an ordinary exception that escapes a slot's work fails the call with INTERNAL and its message")
{
    ProviderConfig config;
    config.name = "test.throwing";
    config.models = { std::make_shared<Imu>(vec3(0.0, 0.0, -g_kGravity), g_kSchema) };
    ovsensors_provider_t provider{};
    REQUIRE(createProvider(std::make_shared<ThrowingDataContext>(), config, &provider) == OVSENSORS_API_SUCCESS);
    int stageStorage = 0;
    REQUIRE(provider.vtable->attach_ovstage(provider.context, reinterpret_cast<ovstage_instance_t*>(&stageStorage)) ==
            OVSENSORS_API_SUCCESS);
    // An explicit selection reads the applied schemas of the prim through the context, which throws.
    const std::string prim = "/w/body/imu";
    const ovx_string_t source = str(prim);
    ovsensors_descriptor_t descriptor{};
    descriptor.sources = &source;
    descriptor.source_count = 1;
    ovsensors_provider_sensor_t* sensor = nullptr;
    CHECK(provider.vtable->create_sensor(provider.context, &descriptor, 1, &sensor) == OVSENSORS_API_INTERNAL);
    CHECK(toStd(provider.vtable->get_last_error(provider.context)) == "the reader broke");
    CHECK(sensor == nullptr);
    REQUIRE(provider.vtable->detach_ovstage(provider.context) == OVSENSORS_API_SUCCESS);
    CHECK(destroyProvider(&provider) == OVSENSORS_API_SUCCESS);
}
