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
 * @brief Declares the internal factory of the physics provider. Create the provider with
 * isaacsim::sensors::physics::sensor::makePhysicsProvider(), the one public entry point.
 */

#pragma once

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/sensors/interfaces/Sensor.hpp>
#include <isaacsim/sensors/physics/providers/Export.h>
#include <ovsensors/ovsensors_provider.h>

#include <memory>
#include <string>

namespace isaacsim
{
namespace sensors
{
namespace physics
{
namespace providers
{

namespace details
{

/** @brief Configuration of a provider. */
struct ProviderConfig
{
    std::string name; ///< Name of the provider, which ovsensors uses as the source name in its logs.
    /**
     * @brief The sensor models of the provider, one for each applied schema.
     * @details The provider claims the schema of every model. It creates a sensor routed to it by schema with the
     * model of that schema, and a sensor routed to it explicitly (with no schema) with the one model whose schema
     * every prim of the sensor applies. The list must not be empty, and the schemas must be different from each other.
     */
    sensors::interfaces::SensorModels models;
};

/**
 * @brief Creates a provider that serves the sensors of the given models, and reports which setting made its
 * configuration invalid.
 * @details
 * Internal: isaacsim::sensors::physics::sensor::makePhysicsProvider() calls it and wraps the provider in a handle.
 * The provider keeps a reference to @p context until destroyProvider() destroys it. The sensors read their rigid
 * bodies and authored settings through @p context. For a sensor routed to the provider explicitly, the provider also
 * reads the applied schemas of the sensor's prims (`usd-schemas` and `usd-metadata:apiSchemas`) through @p context,
 * which must then implement common::interfaces::IData; otherwise, or if no claimed schema or more than one matches, the
 * sensor is refused.
 * @p outProvider does not change if the function fails.
 *
 * @param[in] context Simulation data context that the sensors read through, or null to take one from bindProvider().
 * @param[in] config Name and sensor models of the provider; an empty name takes one from bindProvider(). No model can
 *                   be null, and the schemas of the models must be different and not empty.
 * @param[out] outProvider Receives the provider on success. A null pointer fails with
 *                         OVSENSORS_API_INVALID_ARGUMENT and a diagnostic.
 * @param[out] diagnostic Receives the reason when the function returns OVSENSORS_API_INVALID_ARGUMENT.
 * @return OVSENSORS_API_SUCCESS on success. OVSENSORS_API_INVALID_ARGUMENT if @p outProvider is null or @p config is
 *         not valid. OVSENSORS_API_OUT_OF_MEMORY if memory is not available.
 *         OVSENSORS_API_INTERNAL for any other failure.
 */
ISAACSIM_SENSORS_PHYSICS_PROVIDERS_API ovsensors_api_status_t
createProviderWithDiagnostic(std::shared_ptr<common::interfaces::IContext> context,
                             const details::ProviderConfig& config,
                             ovsensors_provider_t* outProvider,
                             std::string& diagnostic);

/**
 * @brief Gives @p context and @p name to a provider that createProviderWithDiagnostic() made without a context or a
 * name.
 *
 * @param[in] provider The provider.
 * @param[in] context Simulation data context, used only if the provider has none.
 * @param[in] name Name, used only if the provider has none.
 */
ISAACSIM_SENSORS_PHYSICS_PROVIDERS_API void bindProvider(ovsensors_provider_t provider,
                                                         std::shared_ptr<common::interfaces::IContext> context,
                                                         const std::string& name);

/**
 * @brief Destroys a provider that createProviderWithDiagnostic() created.
 * @details
 * Internal: the handle that makePhysicsProvider() returns calls it. Destroy the provider only after all sensors,
 * operations and mappings that it created are gone. After a successful destruction, @p provider is zeroed. A null
 * pointer, and a provider that is already destroyed, give OVSENSORS_API_SUCCESS and no other effect.
 *
 * @param[in,out] provider The provider to destroy. It can be null.
 * @return OVSENSORS_API_SUCCESS on success. OVSENSORS_API_INVALID_ARGUMENT if @p provider does not come from
 *         createProviderWithDiagnostic().
 */
ISAACSIM_SENSORS_PHYSICS_PROVIDERS_API ovsensors_api_status_t destroyProvider(ovsensors_provider_t* provider) noexcept;

} // namespace details

} // namespace providers
} // namespace physics
} // namespace sensors
} // namespace isaacsim
