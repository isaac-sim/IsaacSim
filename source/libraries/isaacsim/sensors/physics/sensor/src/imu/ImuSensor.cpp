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

#include "../EngineRead.hpp"
#include "../Validation.hpp"
#include "isaacsim/sensors/interfaces/Sensor.hpp"
#include "isaacsim/sensors/models/RigidBodyState.hpp"
#include "isaacsim/sensors/models/imu/NoisyImuModel.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/physics/RigidBody.hpp>
#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/models/Noise.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>
#include <isaacsim/sensors/models/imu/ImuFilter.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/imu/ImuSensor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{
using interfaces::Sample;
using interfaces::SampleTensor;
using interfaces::Sensor;
using interfaces::SensorSpec;

using common::array::Array;
using models::ImuFilter;
using models::ImuFilterWidths;
using models::ImuModel;
using models::ImuNoise;
using models::ImuSample;
using models::NoisyImuModel;
using models::RigidBodyState;

namespace
{


/**
 * @brief Reads the linear acceleration of a rigid body from its context.
 *
 * @param[in,out] entity Rigid body to read.
 * @return The linear acceleration as a float64 array shaped `(3,)` on the CPU, in m/s^2.
 * @throws std::runtime_error if the context does not serve accelerations, with a message that says which engines do,
 * or if it returns an unexpected shape.
 * @throws common::interfaces::StatusError with the context's status for any other failed read.
 * @throws std::bad_alloc if memory runs out.
 */
common::array::Array readAcceleration(client::prims::physics::RigidBody& entity)
{
    try
    {
        return details::readRow(std::get<0>(entity.getAccelerations()), 3, "linear acceleration");
    }
    catch (const common::interfaces::StatusError& error)
    {
        if (!details::isUnserved(error.getStatus()))
        {
            throw;
        }
        throw std::runtime_error(std::string("the context does not report rigid-body accelerations (") + error.what() +
                                 "); ovphysx does, and Newton only with the MuJoCo-Warp solver");
    }
}

// The gravity of the context's one PhysicsScene.
//
// Throws std::runtime_error unless the context holds exactly one PhysicsScene, and common::interfaces::StatusError with
// the context's status for a scene attribute that it fails to read for a reason other than its absence.
common::array::Array readGravity(const std::shared_ptr<common::interfaces::IContext>& context)
{
    const std::vector<std::string> scenes = client::prims::physics_scenes::PhysicsScene::getPhysicsScenePaths(context);
    if (scenes.size() != 1)
    {
        throw std::runtime_error("expected one PhysicsScene to read the gravity from, found " +
                                 std::to_string(scenes.size()) + "; give the sensors their gravity instead");
    }
    // The scene's own attributes, which USD gives two independent defaults: a zero direction is the stage's down
    // direction, and a negative magnitude (its default is -inf) is standard gravity. An unauthored attribute is its
    // default. Every simulation stage is Z-up in meters (the simulation stage convention), so down is -Z and an
    // authored magnitude is in m/s^2.
    const client::prims::Prim scene(context, scenes.front());
    const auto readFloats = [&](const char* attribute, std::size_t count) -> std::vector<float>
    {
        try
        {
            const auto values = std::get<common::array::Array>(scene.getAttributeValues(attribute));
            auto result = values.flatten().get<std::vector<float>>();
            if (result.size() == count)
            {
                return result;
            }
        }
        catch (const common::interfaces::StatusError& error)
        {
            // Only an attribute the scene does not hold takes the default; a scene prim that is gone is a failure.
            if (common::interfaces::details::getAbsence(error.getStatus()) !=
                common::interfaces::details::Absence::eAttribute)
            {
                throw;
            }
        }
        return {};
    };
    const std::vector<float> magnitudeValue = readFloats("physics:gravityMagnitude", 1);
    const std::vector<float> directionValue = readFloats("physics:gravityDirection", 3);
    std::array<double, 3> direction{ 0.0, 0.0, -1.0 };
    if (directionValue.size() == 3)
    {
        const double length = std::sqrt(static_cast<double>(directionValue[0]) * directionValue[0] +
                                        static_cast<double>(directionValue[1]) * directionValue[1] +
                                        static_cast<double>(directionValue[2]) * directionValue[2]);
        if (length > 0.0)
        {
            direction = { directionValue[0] / length, directionValue[1] / length, directionValue[2] / length };
        }
    }
    constexpr double standardGravity = 9.81; // m/s^2
    // A negative magnitude asks for standard gravity.
    const double magnitude = (magnitudeValue.empty() || !(magnitudeValue[0] >= 0.0f)) ?
                                 standardGravity :
                                 static_cast<double>(magnitudeValue[0]);
    return models::vec3(direction[0] * magnitude, direction[1] * magnitude, direction[2] * magnitude);
}

// The body's motion fields that a sample reads together, in the order readSampleState() unpacks them. The pose is read
// on its own: a context that derives it from published transforms, as a host whose physics publishes them does,
// refuses it in a batch, and a remote context then reads every column of the batch separately.
const std::vector<std::string>& motionFields()
{
    static const std::vector<std::string> s_kFields{ "physics:velocity", "physics:angularVelocity", "accelerations" };
    return s_kFields;
}

// The state of the body at bodyPath for one sample: its pose, then its velocities and accelerations in one batch. On a
// remote context whose host serves the batch as one table, that is two calls to the host where there were three. Each
// field is converted as the RigidBody getter converts it, so the values match its reads bit for bit.
//
// Throws common::interfaces::StatusError with the context's status for a failed read, and std::runtime_error for a
// column that is not one row of the field's width.
models::RigidBodyState readSampleState(const common::interfaces::IData& data,
                                       const std::string& bodyPath,
                                       const client::prims::physics::RigidBody& body)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.sensor");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ImuSensor.readSampleState");
    namespace array = common::array;
    // As RigidBody::getVelocities() converts the context's degrees, in float32.
    constexpr float degreesToRadians = 0.01745329252f;
    models::RigidBodyState state;
    state.orientation = details::readRow(std::get<1>(body.getWorldPoses()), 4, "orientation");
    std::vector<common::interfaces::Values> columns = client::utils::take(
        data.readBatch(common::interfaces::Query(common::interfaces::Paths{ bodyPath }), motionFields()));
    const auto column = [&](std::size_t index) -> const Array&
    { return std::get<Array>(columns.at(index).getStorage()); };
    state.linearVelocity = details::readRow(column(0), 3, "linear velocity");
    state.angularVelocity =
        details::readRow(column(1).toDtype(array::Dtype::Float32()) * degreesToRadians, 3, "angular velocity");
    // The accelerations are the linear, then the angular.
    state.linearAcceleration =
        details::readRow(column(2), 6, "accelerations").at({ array::slice(std::nullopt, 3) }).copy();
    return state;
}

Sample makeSample(const ImuSample& imu)
{
    Sample sample;
    sample.tensors.push_back(SampleTensor{ g_kImuSpecificForceName, imu.specificForce });
    sample.tensors.push_back(SampleTensor{ g_kImuAngularVelocityName, imu.angularVelocity });
    sample.tensors.push_back(SampleTensor{ g_kImuOrientationName, imu.orientation });
    sample.tensors.push_back(SampleTensor{ g_kImuCoordinateAccelerationName, imu.coordinateAcceleration });
    return sample;
}

// One filter-width attribute of the IMU prim at imuPath. A width the stage does not hold is the schema's default of
// 1: OVStage returns only authored or populated values, and the schema's defaults are not supplied there.
//
// Throws common::interfaces::StatusError with eInvalidArgument for a width that is not a positive integer, or with the
// stage's own status when it cannot be read.
int readFilterWidth(const common::interfaces::IData& context, const std::string& imuPath, const char* attribute)
{
    namespace interfaces = common::interfaces;
    const auto read = context.read(interfaces::Paths{ imuPath }, attribute);
    if (!read)
    {
        if (interfaces::details::isAbsent(read.getError()))
        {
            return 1;
        }
        throw interfaces::StatusError(read.getError());
    }
    const auto* values = std::get_if<common::array::Array>(&read.getValue().getStorage());
    std::vector<std::int32_t> widths;
    if (values != nullptr)
    {
        widths = values->flatten().get<std::vector<std::int32_t>>();
    }
    if (widths.size() != 1 || widths.front() < 1)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                std::string(attribute) + " of " + imuPath + " must be one positive integer" });
    }
    return widths.front();
}

// Refuses an IMU that is not at its rigid body's origin with the body's axes: the model reports in the body frame, so a
// rotated or mirrored IMU would read in the wrong frame and an offset one would miss its lever-arm terms. A scale is
// allowed. The check reads the local matrix the stage stores, which a published state also serves, rather than the
// transforms a USD context generates from it. A transform the stage does not hold is the identity.
//
// Throws common::interfaces::StatusError with eInvalidArgument for a local transform that offsets, rotates or mirrors.
void requireNoMount(const common::interfaces::IData& context, const std::string& imuPath)
{
    namespace interfaces = common::interfaces;
    constexpr double tolerance = 1e-6;
    const auto read = context.read(interfaces::Paths{ imuPath }, "omni:xform");
    if (!read)
    {
        if (interfaces::details::isAbsent(read.getError()))
        {
            return;
        }
        throw interfaces::StatusError(read.getError());
    }
    const auto* values = std::get_if<common::array::Array>(&read.getValue().getStorage());
    // Row-major, in USD's row-vector convention: rows 0-2 are the scaled axes and row 3 the translation.
    const std::vector<double> m =
        values != nullptr ? values->flatten().get<std::vector<double>>() : std::vector<double>{};
    bool mounted = false;
    for (std::size_t row = 0; row < 3 && m.size() == 16; ++row)
    {
        // An axis that keeps its direction: no component off the diagonal, relative to its length.
        const double length = std::hypot(m[row * 4], m[row * 4 + 1], m[row * 4 + 2]);
        const double diagonal = m[row * 4 + row];
        // The negation also refuses a zero or NaN diagonal component: an axis without a direction, or no number.
        mounted = mounted || !(diagonal > 0.0) || std::abs(m[12 + row]) > tolerance;
        for (std::size_t column = 0; column < 3; ++column)
        {
            mounted = mounted || (column != row && std::abs(m[row * 4 + column]) > tolerance * length);
        }
    }
    if (mounted)
    {
        throw interfaces::StatusError(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument,
            "the IMU " + imuPath +
                " has a local transform; it must sit at its rigid body's origin with the body's axes" });
    }
}

ImuFilterWidths readFilterWidths(const common::interfaces::IData& context, const std::string& imuPath)
{
    ImuFilterWidths widths;
    widths.linearAcceleration = readFilterWidth(context, imuPath, g_kImuLinearAccelerationFilterWidth);
    widths.angularVelocity = readFilterWidth(context, imuPath, g_kImuAngularVelocityFilterWidth);
    widths.orientation = readFilterWidth(context, imuPath, g_kImuOrientationFilterWidth);
    return widths;
}

// Adapts an IMU model (ImuModel or NoisyImuModel) to Sensor, averaging its samples as the IMU prim's widths ask.
template <class Model>
class ImuSensor final : public Sensor
{
public:
    ImuSensor(std::shared_ptr<common::interfaces::IContext> context,
              std::string bodyPath,
              std::shared_ptr<client::prims::physics::RigidBody> body,
              Model model,
              const ImuFilterWidths& widths)
        : m_context(std::move(context)),
          m_data(client::utils::getDataInterface(m_context)),
          m_bodyPath(std::move(bodyPath)),
          m_body(std::move(body)),
          m_imu(std::move(model)),
          m_filter(widths)
    {
    }

    std::optional<Sample> compute(common::interfaces::Duration /*elapsed*/) override
    {
        const RigidBodyState state = readSampleState(m_data, m_bodyPath, *m_body);
        if (!models::isUsable(state))
        {
            throw std::runtime_error("reader returned a non-finite or degenerate body state");
        }
        const auto sample = [&]()
        {
            ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.physics.sensor");
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ImuSensor.compute.model");
            return m_filter.apply(m_imu.measure(state));
        }();
        return makeSample(sample);
    }

    bool needsEveryStep() const noexcept override
    {
        // The whole sample comes from the engine's latest state, and the filter's window and the noise generator
        // advance by sample, so a step that is not due needs no read.
        return false;
    }

    void reset() noexcept override
    {
        // Forget the filter's window. A noisy IMU's generator carries on.
        m_filter.reset();
    }

    Sample invalidSample() const override
    {
        return makeSample(ImuSample{});
    }

private:
    std::shared_ptr<common::interfaces::IContext> m_context;
    const common::interfaces::IData& m_data; ///< Data capability of m_context, which owns it.
    std::string m_bodyPath;
    std::shared_ptr<client::prims::physics::RigidBody> m_body;
    Model m_imu;
    ImuFilter m_filter;
};

// Creates the IMU sensor of a spec around the model that makeModel builds for the IMU prim path and the gravity: the
// given one, or the gravity of the context's one PhysicsScene when there is none.
template <class Model, class MakeModel>
std::unique_ptr<Sensor> createImuSensor(const std::shared_ptr<common::interfaces::IContext>& context,
                                        const SensorSpec& spec,
                                        const std::optional<Array>& gravity,
                                        const MakeModel& makeModel)
{
    details::requireSourceCount(spec.sources, 1, "an IMU product");
    const std::string& imuPath = spec.sources.front();
    if (!context)
    {
        throw std::invalid_argument("an IMU sensor needs a simulation data context");
    }
    const common::interfaces::IData& data = client::utils::getDataInterface(context);
    requireNoMount(data, imuPath);
    const ImuFilterWidths widths = readFilterWidths(data, imuPath);
    // A path that cannot name a sensor on a body (no such prim, or no parent) is the descriptor's fault, and is
    // reported as such.
    std::string bodyPath = details::getParentPrimPath(context, imuPath, "rigid body");
    // Fail now, with the reason, rather than at the first step, if the engine reports no accelerations.
    auto body = std::make_shared<client::prims::physics::RigidBody>(context, bodyPath);
    (void)readAcceleration(*body);
    const Array worldGravity = gravity ? *gravity : readGravity(context);
    return std::make_unique<ImuSensor<Model>>(
        context, std::move(bodyPath), std::move(body), makeModel(imuPath, worldGravity), widths);
}

// The model's own read-only CPU float64 copy of a gravity: an Array copy shares its buffer, a model must not change
// after it is built, and the model subtracts the gravity from the CPU float64 accelerations of the engine.
std::optional<Array> ownGravity(const std::optional<Array>& gravity)
{
    if (!gravity)
    {
        return std::nullopt;
    }
    return gravity->toDevice(common::array::Device::Cpu(), true).toDtype(common::array::Dtype::Float64()).asReadOnly();
}

void checkImuArguments(const std::string& schema, const std::optional<Array>& gravity)
{
    details::requireSchema(schema, "an IMU model");
    if (gravity)
    {
        details::requireVector(*gravity, 3, "gravity");
    }
}

} // namespace

Imu::Imu(std::optional<Array> gravity, std::string schema) : m_schema(std::move(schema)), m_gravity(ownGravity(gravity))
{
    checkImuArguments(m_schema, m_gravity);
}

const std::string& Imu::schema() const
{
    return m_schema;
}

std::unique_ptr<Sensor> Imu::create(const std::shared_ptr<common::interfaces::IContext>& context,
                                    const SensorSpec& spec) const
{
    return createImuSensor<ImuModel>(
        context, spec, m_gravity, [](const std::string&, const Array& worldGravity) { return ImuModel(worldGravity); });
}

const std::optional<Array>& Imu::gravity() const noexcept
{
    return m_gravity;
}

NoisyImu::NoisyImu(ImuNoise noise, std::optional<Array> gravity, std::string schema)
    : m_noise(noise), m_gravity(ownGravity(gravity)), m_schema(std::move(schema))
{
    checkImuArguments(m_schema, m_gravity);
    // Refuse bad standard deviations now, not at the first sensor.
    (void)NoisyImuModel(m_gravity.value_or(models::vec3(0.0, 0.0, 0.0)), m_noise);
}

const std::string& NoisyImu::schema() const
{
    return m_schema;
}

std::unique_ptr<Sensor> NoisyImu::create(const std::shared_ptr<common::interfaces::IContext>& context,
                                         const SensorSpec& spec) const
{
    return createImuSensor<NoisyImuModel>(context, spec, m_gravity,
                                          [this](const std::string& imuPath, const Array& worldGravity)
                                          {
                                              ImuNoise sensorNoise = m_noise;
                                              sensorNoise.seed = models::sensorSeed(m_noise.seed, imuPath);
                                              return NoisyImuModel(worldGravity, sensorNoise);
                                          });
}

const ImuNoise& NoisyImu::noise() const noexcept
{
    return m_noise;
}

const std::optional<Array>& NoisyImu::gravity() const noexcept
{
    return m_gravity;
}

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
