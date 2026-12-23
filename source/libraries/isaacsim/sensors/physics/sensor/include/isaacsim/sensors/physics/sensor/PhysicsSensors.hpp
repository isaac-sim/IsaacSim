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
 * @brief Declares makePhysicsProvider(), which creates the physics provider that a sensor participant runs.
 */

#pragma once

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/interfaces/SensorProvider.hpp>
#include <isaacsim/sensors/physics/sensor/DefaultModels.hpp>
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

/**
 * @brief The token under which a sensor participant runs the physics provider: "physics".
 * @details The physics sensors of isaacsim.client.prims author it by default.
 */
inline constexpr char g_kProviderToken[] = "physics";

/**
 * @brief Creates a physics provider that serves the sensors of @p models, ready to hand to a sensor participant.
 * @details The provider claims the schema of each model. A product that its `isaac:sensor:provider` token routes to it
 * is served by the one model whose schema every sensor prim of the product applies. Pick the models in @p models: for
 * example a NoisyImu in place of the ideal Imu, and give each model its own provider when one participant runs both,
 * routing each product by its token.
 *
 * The provider keeps a reference to its context and reads the rigid bodies, the articulations and the sensors' authored
 * settings through it. The context must supply the state required by each sensor model.
 *
 * @param[in] context Simulation data context that the sensors read through, or null to read through the context of
 * the sensor participant that runs the provider.
 * @param[in] name Name of the provider, which ovsensors uses as the source name in its logs, or empty for the token
 * that the participant runs it under.
 * @param[in] models The models to serve, one for each applied schema. The default is defaultModels(): the ideal Imu,
 * which reads the gravity of the one `PhysicsScene` of the context, the JointState model and the Contact model.
 * @return The provider in its handle, which destroys it unless the caller hands it to a participant; or
 * StatusCode::eInvalidArgument for no models, a null model, an empty schema or two models of the same schema; or
 * StatusCode::eInternalError, naming the ovsensors status, if the provider cannot be created.
 */
ISAACSIM_SENSORS_PHYSICS_SENSOR_API common::interfaces::Result<sensors::interfaces::SensorProviderHandle> makePhysicsProvider(
    std::shared_ptr<common::interfaces::IContext> context = nullptr,
    const std::string& name = {},
    sensors::interfaces::SensorModels models = defaultModels());

} // namespace sensor
} // namespace physics
} // namespace sensors
} // namespace isaacsim
