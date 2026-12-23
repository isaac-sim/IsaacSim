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
 * @brief Declares the contact sensor model that a physics provider serves.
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

/** @brief Applied schema that the contact sensors carry. Contact claims it by default. */
inline constexpr char g_kContactSchema[] = "IsaacContactSensorAPI";

/**
 * @brief Name of the default output holding the length of the contact force.
 * @details Each default contact output is one tensor of its name, and the source name of a default RenderVar of the
 * IsaacContactSensor contract. Each sample holds both default outputs.
 */
inline constexpr char g_kContactForceMagnitudeName[] = "ForceMagnitude";
/**
 * @brief Name of the default output that tells whether the measured contact force on the body is above 0 and reaches
 * the minimum of the sensor's threshold; a weaker contact reads as no contact.
 */
inline constexpr char g_kContactInContactName[] = "InContact";

/** @brief Name of the optional output with the contacts. */
inline constexpr char g_kContactContactsName[] = "Contacts";
/** @brief Name of the channel of the Contacts output with the position of each contact. */
inline constexpr char g_kContactPositionChannel[] = "Position";
/** @brief Name of the channel of the Contacts output with the normal of each contact. */
inline constexpr char g_kContactNormalChannel[] = "Normal";
/** @brief Name of the channel of the Contacts output with the impulse of each contact. */
inline constexpr char g_kContactImpulseChannel[] = "Impulse";

/** @brief Name of the threshold attribute of the contact sensor prim, which the model reads. */
inline constexpr char g_kContactThreshold[] = "threshold";
/** @brief Name of the radius attribute of the contact sensor prim, which the model reads. */
inline constexpr char g_kContactRadius[] = "radius";

/**
 * @class Contact
 * @brief The contact sensor model, which reports the contact force on one rigid body.
 * @details
 * The parent of the sensor prim is the rigid body that the sensor reads, through the client `RigidContact`. On PhysX
 * the parent needs the `PhysxContactReportAPI` schema, which the model does not apply. The model reads the `threshold`,
 * the `radius` and the selected outputs when it creates a sensor.
 *
 * Each sample has these outputs, each one float64 tensor of its name, shaped `(1,)`:
 * - ForceMagnitude: the length of the net contact force, clamped to the maximum of `threshold`, or 0 below its minimum.
 * - InContact: 1 if the force reaches the minimum of `threshold`, or 0.
 *
 * `threshold` is `(minimum, maximum)`, finite, not negative and ascending. It defaults to `(0.01, 100000)`. With a
 * `radius` above 0, only the contacts closer than the radius to the sensor prim count, and the force is the length of
 * the sum of `force * normal` over their records, which is the normal force and leaves out friction. With no radius,
 * the force is the engine's net contact force, which includes friction, so a sliding body can read a larger force
 * without a radius than with a very large one. The radius must be finite. The prim is at the body's position plus its
 * local translation, scaled and turned by the body.
 *
 * If a RenderVar of the RenderProduct selects Contacts, the sample also has the output Contacts, one float64 tensor
 * shaped `(N, C, 3)`: a row for each of the N contacts within the radius, and a vector for each of the C channels that
 * its RenderVars list. The channels are Position, Normal and Impulse (`force * normal` times the length of the step).
 * A RenderVar that lists none selects all three, and every RenderVar that selects Contacts must list the same
 * channels, each once. Only the first group of RenderVars of the product is read. The engine keeps a fixed
 * number of records, so a body with more contacts misses some, and a warning says so. The records are those of the
 * engine's last physics step, and the length of the step in Impulse is the time since the sensor participant last ran,
 * so the participant must run at the physics rate; the sensor's own rate can be lower.
 */
class ISAACSIM_SENSORS_PHYSICS_SENSOR_API Contact final : public interfaces::SensorModel
{
public:
    /**
     * @brief Creates the contact model.
     *
     * @param[in] schema Applied schema that the contact sensors carry. It must not be empty.
     * @throws std::invalid_argument if @p schema is empty.
     */
    explicit Contact(std::string schema = g_kContactSchema);

    /**
     * @brief Gets the applied schema that the contact sensors carry.
     *
     * @return The schema name, g_kContactSchema by default.
     */
    const std::string& schema() const override;

    /**
     * @brief Creates the contact sensor of a spec.
     * @details The spec must name one sensor prim. The call reads the threshold and the radius of the prim, resolves
     * the parent rigid body, and reads its contacts once, so the physics engine must be running and reporting the
     * body's contacts, and the sensor can only be created after that.
     *
     * @param[in] context Context to read the prim and the contacts through.
     * @param[in] spec Description of the sensor.
     * @return The new sensor.
     * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p spec does not name exactly one
     * prim, the prim has no parent, its threshold or radius is not valid, or its product selects a channel that the
     * sensor does not report or lists one twice.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if the engine does not report the contacts of the parent. On PhysX the parent needs
     * the `PhysxContactReportAPI` schema.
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
