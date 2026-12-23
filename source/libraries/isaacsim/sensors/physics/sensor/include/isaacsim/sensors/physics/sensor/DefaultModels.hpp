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
 * @brief Declares defaultModels(), the sensor models that a physics provider serves by default.
 */

#pragma once

#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/sensor/Export.h>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace sensor
{

/**
 * @brief Creates the sensor models that a physics provider serves by default.
 * @details
 * The models are an Imu with no gravity, which claims g_kImuSchema and reads the gravity of the one `PhysicsScene` of
 * its context when it creates a sensor, a JointState, which claims g_kJointStateSchema, and a Contact, which claims
 * g_kContactSchema. A caller can pass them to makePhysicsProvider(), with models of its own added to the list.
 *
 * @return The models: the Imu, the JointState and the Contact.
 */
ISAACSIM_SENSORS_PHYSICS_SENSOR_API interfaces::SensorModels defaultModels();

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
