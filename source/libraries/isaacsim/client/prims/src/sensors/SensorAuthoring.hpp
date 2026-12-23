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

#pragma once

#include "SensorOutputs.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// Internal helpers; this header is not installed.

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace details
{

/** @brief Prims created by a sensor authoring transaction, for rollback. */
struct AuthoredSensor
{
    std::vector<std::string> sensors; ///< Sensor paths, in batch order.
    std::vector<std::string> products; ///< Product paths, one per sensor.
    std::vector<std::string> created; ///< Prims defined by the transaction, in creation order.
    std::vector<std::string> ancestors; ///< Missing ancestors that defining the prims creates implicitly.
};

/**
 * @brief Author new sensors, their render products and output RenderVars.
 * @param[in] context Simulation data context.
 * @param[in] paths New literal sensor paths.
 * @param[in] typeName Sensor prim type.
 * @param[in] apiSchemas API schemas applied to every sensor.
 * @param[in] productPaths One product path per sensor, or empty for <sensor>/RenderProduct.
 * @param[in] outputs RenderVars authored under every product, in order.
 * @param[out] authored Prims created so far, for rollbackSensor().
 * @throws std::invalid_argument if a path is not a new literal prim path or overlaps another sensor or product path.
 * @throws interfaces::StatusError if the context fails to author the prims.
 */
ISAACSIM_CLIENT_PRIMS_API void authorSensor(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths,
                                            const std::string& typeName,
                                            const std::vector<std::string>& apiSchemas,
                                            const std::vector<std::string>& productPaths,
                                            const std::vector<Output>& outputs,
                                            AuthoredSensor& authored);

/**
 * @brief Convert frame rates to omni:sensor:frameRate rows.
 * @param[in] rates One rate per sensor; nullopt is the provider's cadence, (0, 1).
 * @param[in] argument Name of the caller's argument that holds the rates, for the error message.
 * @return Float64 (N, 2) numerator and denominator rows.
 * @throws std::invalid_argument if a numerator or denominator is zero, or a double cannot hold it exactly.
 */
ISAACSIM_CLIENT_PRIMS_API array::Array frameRateRows(const std::vector<std::optional<interfaces::RationalRate>>& rates,
                                                     const std::string& argument);

/**
 * @brief Author omni:sensor:frameRate on the selected sensors, creating the double2 attribute when it is missing.
 * @param[in] sensors Sensor prims.
 * @param[in] rows Float64 (N, 2) rows from frameRateRows(), one per selected sensor.
 * @param[in] indices Optional sensor selection.
 * @throws interfaces::StatusError if the context cannot create or write the attribute.
 */
ISAACSIM_CLIENT_PRIMS_API void writeFrameRates(const prims::Prim& sensors,
                                               const array::Array& rows,
                                               const std::optional<array::Array>& indices);

/**
 * @brief Remove the prims created by a failed authoring transaction. Call it while handling the failure.
 * @throws std::runtime_error nesting the exception being handled if a created prim cannot be removed.
 */
ISAACSIM_CLIENT_PRIMS_API void rollbackSensor(const std::shared_ptr<interfaces::IContext>& context,
                                              const AuthoredSensor& authored);

/**
 * @brief Reset the transform operations of new prims to identity, if the backend has transform operations.
 * @details Backends with native transform matrices have no USD operation stack to normalize, and new prims already
 *          have identity transforms there.
 * @throws interfaces::StatusError if the reset fails for another reason than lack of support.
 */
void resetXformOpsIfSupported(const std::shared_ptr<interfaces::IContext>& context,
                              const std::vector<std::string>& paths);

/**
 * @brief Author a sensor batch and wrap it, removing every created prim if authoring or wrapping fails.
 * @details Additional authoring is limited to new sensors/products and their descendants, so root cleanup covers it.
 */
template <class T>
T defineSensor(const std::shared_ptr<interfaces::IContext>& context,
               const interfaces::Paths& paths,
               const std::string& typeName,
               const std::vector<std::string>& apiSchemas,
               const std::vector<std::string>& productPaths,
               const std::vector<Output>& outputs,
               const std::optional<std::string>& provider,
               std::optional<uint32_t> host,
               std::optional<bool> enabled,
               std::optional<interfaces::RationalRate> frameRate,
               const std::function<void(const AuthoredSensor&)>& authorRig = {})
{
    // Check the rate before any prim is authored.
    const auto rate = frameRate ? std::optional<array::Array>(frameRateRows({ frameRate }, "frame_rate")) : std::nullopt;
    AuthoredSensor authored;
    try
    {
        authorSensor(context, paths, typeName, apiSchemas, productPaths, outputs, authored);
        prims::render::RenderProduct(context, authored.products).setPublication(provider, host, enabled);
        if (rate)
        {
            const auto count = static_cast<int64_t>(authored.sensors.size());
            writeFrameRates(prims::Prim(context, authored.sensors), rate->broadcastTo({ count, 2 }), std::nullopt);
        }
        if (authorRig)
        {
            authorRig(authored);
        }
        // Use the ordinary wrapping constructor. Guaranteed copy elision keeps all construction inside this scope.
        return T(context, authored.sensors, authored.products);
    }
    catch (...)
    {
        rollbackSensor(context, authored);
        throw;
    }
}

} // namespace details

namespace rendered
{
namespace details
{

using Output = sensors::details::Output;
using AuthoredSensor = sensors::details::AuthoredSensor;

/** @brief Select the supported image outputs shared by ordinary and structured-light cameras. */
std::vector<Output> cameraOutputs(const std::optional<std::vector<std::string>>& outputs,
                                  const OutputChannels& outputChannels);

/**
 * @brief Check that a model schema is a single-apply OmniSensor model applicable to a rendered sensor prim type.
 * @throws std::invalid_argument if the schema is not such a model.
 * @throws interfaces::StatusError if the backend cannot validate a custom model schema (eNotSupported).
 */
ISAACSIM_CLIENT_PRIMS_API void validateModel(const std::shared_ptr<interfaces::IContext>& context,
                                             const std::string& typeName,
                                             const std::string& schema);

/** @brief Validate the model schema, then author and wrap a rendered sensor batch (see sensors::details::defineSensor).
 */
template <class T>
T defineSensor(const std::shared_ptr<interfaces::IContext>& context,
               const interfaces::Paths& paths,
               const std::string& typeName,
               const std::string& modelSchema,
               const std::vector<std::string>& productPaths,
               const std::vector<Output>& outputs,
               const std::optional<std::string>& provider,
               std::optional<uint32_t> host,
               std::optional<bool> enabled,
               std::optional<interfaces::RationalRate> frameRate,
               const std::function<void(const AuthoredSensor&)>& authorRig = {})
{
    validateModel(context, typeName, modelSchema);
    return sensors::details::defineSensor<T>(context, paths, typeName, { modelSchema }, productPaths, outputs, provider,
                                             host, enabled, frameRate, authorRig);
}

} // namespace details
} // namespace rendered

namespace physics
{
namespace details
{

/**
 * @brief Check that a physics model schema is registered with its prim type.
 * @param[in] context Simulation data context.
 * @param[in] schema One of the packaged physics sensor model APIs, such as @c IsaacContactSensorAPI.
 * @return The prim type of the model, such as @c IsaacContactSensor.
 * @throws std::invalid_argument if the schema is not a packaged physics model, or the schema registry rejects or
 *         mis-declares the model.
 */
std::string validateModel(const std::shared_ptr<interfaces::IContext>& context, const std::string& schema);

/** @brief Validate the model schema, then author and wrap a physics sensor batch. */
template <class T>
T defineSensor(const std::shared_ptr<interfaces::IContext>& context,
               const interfaces::Paths& paths,
               const std::string& modelSchema,
               const std::vector<std::string>& productPaths,
               const std::vector<sensors::details::Output>& outputs,
               const std::optional<std::string>& provider,
               std::optional<uint32_t> host,
               std::optional<bool> enabled,
               std::optional<interfaces::RationalRate> frameRate)
{
    const auto typeName = validateModel(context, modelSchema);
    // Direct OVStage authoring needs explicit APIs; OpenUSD also composes them from the prim type.
    return sensors::details::defineSensor<T>(context, paths, typeName,
                                             { modelSchema, "IsaacPhysicsSensorAPI", "OmniSensorAPI" }, productPaths,
                                             outputs, provider, host, enabled, frameRate);
}

} // namespace details
} // namespace physics
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
