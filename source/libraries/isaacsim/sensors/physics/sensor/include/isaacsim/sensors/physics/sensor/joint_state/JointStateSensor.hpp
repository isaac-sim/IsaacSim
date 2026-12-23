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
 * @brief Declares the joint state sensor model that a physics provider serves.
 */

#pragma once

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/sensor/Export.h>

#include <memory>
#include <string>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{

/** @brief Applied schema that the joint state sensors carry. JointState claims it by default. */
inline constexpr char g_kJointStateSchema[] = "IsaacJointStateSensorAPI";

/**
 * @brief Name of the output holding each DOF's position.
 * @details Each joint state output is one tensor of its name; each sample holds the outputs that these constants
 * name.
 */
inline constexpr char g_kJointStatePositionsName[] = "Positions";
/** @brief Name of the output holding each DOF's velocity. */
inline constexpr char g_kJointStateVelocitiesName[] = "Velocities";
/** @brief Name of the output holding each DOF's applied effort. */
inline constexpr char g_kJointStateEffortsName[] = "Efforts";

/**
 * @class JointState
 * @brief The joint state sensor model, which reports the joint state of one articulation.
 * @details
 * The sensor prim is the only source of a sensor. The parent of the sensor prim is the articulation root of the
 * articulation that the sensor reads. When a sensor is created, the model reports INVALID_ARGUMENT if the path of the
 * sensor prim has no parent. The context must supply the joint state of the parent articulation for at least one
 * degree of freedom (DOF).
 *
 * Each sample has these outputs, each one float64 tensor of its name, shaped `(D,)` for the D DOFs of the
 * articulation, in articulation order:
 * - Positions: radians for a revolute DOF, meters for a prismatic DOF.
 * - Velocities: radians per second, or meters per second.
 * - Efforts: the applied effort (projected joint force), in N·m for a revolute DOF and N for a prismatic DOF. These
 *   are SI units because every simulation stage is in meters and kilograms. A sensor whose context does not serve the
 *   projected joint forces leaves Efforts out of its samples, and the participant publishes the Efforts RenderVar as
 *   invalid; a warning at creation says how to enable it.
 *
 * The sample does not carry the names or the types of the DOFs. A sensor reads the articulation only when a sample is
 * due.
 *
 * The model does not change after it is built, so one model can serve many providers.
 */
class ISAACSIM_SENSORS_PHYSICS_SENSOR_API JointState final : public interfaces::SensorModel
{
public:
    /**
     * @brief Creates the joint state model.
     *
     * @param[in] schema Applied schema that the joint state sensors carry. It must not be empty.
     * @throws std::invalid_argument if @p schema is empty.
     */
    explicit JointState(std::string schema = g_kJointStateSchema);

    /**
     * @brief Gets the applied schema that the joint state sensors carry.
     *
     * @return The schema name, g_kJointStateSchema by default.
     */
    const std::string& schema() const override;

    /**
     * @brief Creates the joint state sensor of a spec.
     * @details The spec must name one sensor prim. The call resolves the parent articulation and reads its joint
     * state once.
     *
     * @param[in] context Context to read the prim and the articulation through.
     * @param[in] spec Description of the sensor.
     * @return The new sensor.
     * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p spec does not name exactly one
     * prim or the prim has no parent.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::exception for any other failure, for example if the context cannot supply the joint state of the
     * parent articulation, or it has no DOFs.
     */
    std::unique_ptr<interfaces::Sensor> create(const std::shared_ptr<common::interfaces::IContext>& context,
                                               const interfaces::SensorSpec& spec) const override;

private:
    const std::string m_schema;
};

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
