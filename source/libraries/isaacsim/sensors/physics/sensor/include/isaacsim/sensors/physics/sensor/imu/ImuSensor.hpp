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
 * @brief Declares the IMU sensor models that a physics provider serves: Imu and NoisyImu.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/models/imu/NoisyImuModel.hpp>
#include <isaacsim/sensors/physics/sensor/Export.h>

#include <memory>
#include <optional>
#include <string>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{

/** @brief Applied schema that the IMU sensors carry. Imu and NoisyImu claim it by default. */
inline constexpr char g_kImuSchema[] = "IsaacImuSensorAPI";

/**
 * @brief Name of the output holding the specific force.
 * @details Each IMU output is one tensor of its name, and the source name of a RenderVar of the IsaacImuSensor
 * contract. Each sample holds the four outputs that these constants name.
 */
inline constexpr char g_kImuSpecificForceName[] = "SpecificForce";
/** @brief Name of the output holding the angular velocity. */
inline constexpr char g_kImuAngularVelocityName[] = "AngularVelocity";
/** @brief Name of the output holding the orientation. */
inline constexpr char g_kImuOrientationName[] = "Orientation";
/** @brief Name of the output holding the coordinate acceleration. */
inline constexpr char g_kImuCoordinateAccelerationName[] = "CoordinateAcceleration";

/** @brief Name of the IMU prim's filter width of the linear acceleration, the first of ImuFilterWidths. */
inline constexpr char g_kImuLinearAccelerationFilterWidth[] = "linearAccelerationFilterWidth";
/** @brief Name of the IMU prim's filter width of the angular velocity, the second of ImuFilterWidths. */
inline constexpr char g_kImuAngularVelocityFilterWidth[] = "angularVelocityFilterWidth";
/** @brief Name of the IMU prim's filter width of the orientation, the third of ImuFilterWidths. */
inline constexpr char g_kImuOrientationFilterWidth[] = "orientationFilterWidth";

/**
 * @class Imu
 * @brief The ideal IMU sensor model of the IsaacImuSensor contract, which measures with models::ImuModel.
 * @details
 * The IMU prim is the only source of a sensor. The parent of the IMU prim is the rigid body that carries the IMU. The
 * IMU is at the origin of the body and has the axes of the body. When a sensor is created, the model reports
 * INVALID_ARGUMENT if the local transform that the stage stores for the IMU prim, `omni:xform`, offsets, rotates or
 * mirrors it; a positive scale is allowed.
 *
 * Each sample has these outputs, each one float64 tensor of its name:
 * - SpecificForce, shaped `(3,)`, in m/s^2: the acceleration less gravity, in the body frame.
 * - AngularVelocity, shaped `(3,)`, in rad/s, in the body frame.
 * - Orientation, shaped `(4,)`: the body-to-world unit quaternion in (x, y, z, w) order, as common::math takes it.
 * - CoordinateAcceleration, shaped `(3,)`, in m/s^2: the acceleration with no gravity subtracted, in the body frame.
 *
 * Each sensor reads its rigid body only in the steps in which a sample is due. It averages its outputs over the filter
 * widths of the IMU prim (see ImuFilter), by sample. The model reads the widths when it creates the sensor. A width
 * that the prim does not author is 1.
 *
 * Without a gravity, each sensor uses the gravity of the one `PhysicsScene` of the simulation data context (the scene
 * attributes `physics:gravityDirection` and `physics:gravityMagnitude`, in m/s^2). A direction that the scene does not
 * author is -Z, and a magnitude that it does not author, or a negative one, is standard gravity, 9.81 m/s^2, as every
 * simulation stage is Z-up in meters. The model reads the gravity when it creates the sensor. Creating the sensor fails
 * with OP_FAILED unless the context holds exactly one `PhysicsScene`. It also fails if the context fails to read a
 * gravity attribute for a reason other than the attribute's absence, such as a scene prim that is gone: with
 * INVALID_ARGUMENT for a read that fails with StatusCode::eInvalidArgument, and with OP_FAILED for any other failure.
 *
 * The model does not change after it is built, so one model can serve many providers.
 */
class ISAACSIM_SENSORS_PHYSICS_SENSOR_API Imu final : public interfaces::SensorModel
{
public:
    /**
     * @brief Creates the ideal IMU model.
     *
     * @param[in] gravity World gravity vector in m/s^2, an array shaped `(3,)` on any device. The model keeps a CPU
     *                    float64 copy. A zero vector means no gravity. With no value, each sensor reads the gravity of
     *                    the one `PhysicsScene` of its context.
     * @param[in] schema Applied schema that the IMU sensors carry. It must not be empty.
     * @throws std::invalid_argument if @p schema is empty, or @p gravity is not shaped `(3,)` or is not finite.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if copying a CUDA @p gravity to the CPU fails.
     */
    explicit Imu(std::optional<common::array::Array> gravity = std::nullopt, std::string schema = g_kImuSchema);

    /**
     * @brief Gets the applied schema that the IMU sensors carry.
     *
     * @return The schema name, g_kImuSchema by default.
     */
    const std::string& schema() const override;

    /**
     * @brief Creates the IMU sensor of a spec.
     * @details The spec must name one IMU prim. The call resolves its parent rigid body, checks that the context
     * reports the accelerations of the body, reads the filter widths of the prim and, without a gravity of the model,
     * the gravity of the scene.
     *
     * @param[in] context Context to read the prim, the body and the scene through.
     * @param[in] spec Description of the sensor.
     * @return The new sensor.
     * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p spec does not name exactly one
     * prim, the prim has no parent or has a local transform that offsets, rotates or mirrors it, or a filter width is
     * not a positive integer.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::exception for any other failure, for example if the context cannot provide the rigid-body
     * accelerations, the sensor settings, or the gravity of the scene.
     */
    std::unique_ptr<interfaces::Sensor> create(const std::shared_ptr<common::interfaces::IContext>& context,
                                               const interfaces::SensorSpec& spec) const override;

    /**
     * @brief Gets the world gravity of the model.
     *
     * @return The gravity vector in m/s^2, a float64 array shaped `(3,)`, or no value if each sensor reads the gravity
     * of the scene. The array is the model's own read-only CPU float64 copy of the gravity it was given.
     */
    const std::optional<common::array::Array>& gravity() const noexcept;

private:
    const std::string m_schema;
    const std::optional<common::array::Array> m_gravity;
};

/**
 * @class NoisyImu
 * @brief The IMU sensor model with Gaussian noise, which measures with models::NoisyImuModel.
 * @details
 * The prims, outputs, tensors and gravity are the same as for Imu. Only the readings are different: the model adds
 * zero-mean Gaussian noise to the linear accelerations and to the angular velocity, then averages over the filter
 * widths of the prim.
 *
 * Each sensor has its own random number generator. The seed of the generator comes from the seed of the noise and the
 * path of the IMU prim, so two sensors do not share a noise sequence. A new sensor with the same seed and prim path
 * gives the same noise. A reset() of a sensor does not seed its generator again.
 *
 * A provider claims a schema one time. To serve noisy IMUs, pass this model in place of Imu. To serve ideal and noisy
 * IMUs in one participant, give each model its own provider and route each IMU product with its token.
 */
class ISAACSIM_SENSORS_PHYSICS_SENSOR_API NoisyImu final : public interfaces::SensorModel
{
public:
    /**
     * @brief Creates the noisy IMU model.
     *
     * @param[in] noise Standard deviations and base seed of the noise.
     * @param[in] gravity World gravity vector in m/s^2, an array shaped `(3,)` on any device. The model keeps a CPU
     *                    float64 copy. A zero vector means no gravity. With no value, each sensor reads the gravity of
     *                    the one `PhysicsScene` of its context.
     * @param[in] schema Applied schema that the noisy IMU sensors carry. It must not be empty.
     * @throws std::invalid_argument if @p schema is empty, @p gravity is not shaped `(3,)` or is not finite, or a
     * standard deviation of @p noise is negative or not finite.
     * @throws isaacsim::common::exceptions::CudaRuntimeError if copying a CUDA @p gravity to the CPU fails.
     */
    explicit NoisyImu(models::ImuNoise noise,
                      std::optional<common::array::Array> gravity = std::nullopt,
                      std::string schema = g_kImuSchema);

    /**
     * @brief Gets the applied schema that the noisy IMU sensors carry.
     *
     * @return The schema name, g_kImuSchema by default.
     */
    const std::string& schema() const override;

    /**
     * @brief Creates the noisy IMU sensor of a spec.
     * @details The sensor is created as Imu::create() creates it, with the generator of the sensor seeded from the
     * seed of the noise and the path of the IMU prim.
     *
     * @param[in] context Context to read the prim, the body and the scene through.
     * @param[in] spec Description of the sensor.
     * @return The new sensor.
     * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p spec does not name exactly one
     * prim, the prim has no parent or has a local transform that offsets, rotates or mirrors it, or a filter width is
     * not a positive integer.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::exception for any other failure, for example if the context cannot provide the rigid-body
     * accelerations, the sensor settings, or the gravity of the scene.
     */
    std::unique_ptr<interfaces::Sensor> create(const std::shared_ptr<common::interfaces::IContext>& context,
                                               const interfaces::SensorSpec& spec) const override;

    /**
     * @brief Gets the noise of the model.
     *
     * @return The standard deviations and the base seed of the noise.
     */
    const models::ImuNoise& noise() const noexcept;

    /**
     * @brief Gets the world gravity of the model.
     *
     * @return The gravity vector in m/s^2, a float64 array shaped `(3,)`, or no value if each sensor reads the gravity
     * of the scene. The array is the model's own read-only CPU float64 copy of the gravity it was given.
     */
    const std::optional<common::array::Array>& gravity() const noexcept;

private:
    const models::ImuNoise m_noise;
    const std::optional<common::array::Array> m_gravity;
    const std::string m_schema;
};

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
