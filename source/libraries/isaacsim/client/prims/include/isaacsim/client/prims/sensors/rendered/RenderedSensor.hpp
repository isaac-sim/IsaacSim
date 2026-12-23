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

#include <isaacsim/client/prims/Camera.hpp>
#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>

#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace rendered
{
namespace prims = isaacsim::client::prims;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Batched rendered sensor configuration and output-prim authoring, independent of renderer lifetime.
 * @details Inherits pose, render product, and generic attribute APIs through sensors::Sensor. Constructors wrap
 *          without mutations. define() creates typed sensors, required schemas, one product per sensor, and output
 *          variables, and applies IsaacSensorPublicationAPI to the products when it authors one of its attributes.
 *          Schema defaults are not authored. On a context that cannot inspect schemas, only the built-in
 *          model schemas are accepted and configuration is limited to frame rates and explicit typed attributes. No
 *          output acquisition, Hydra textures, annotators, writers, or global renderer settings are managed here.
 */
class ISAACSIM_CLIENT_PRIMS_API RenderedSensor : public sensors::Sensor
{
public:
    /**
     * @brief Provider token that define() authors when no provider is given: "full.rtx".
     * @details The RENDERER_ID of isaacsim.rendering.full.rtx.
     */
    static constexpr char s_kDefaultProvider[] = "full.rtx";

    /**
     * @brief Identify the model API on each selected sensor.
     * @details On a context that cannot inspect schemas, only the built-in model schemas are recognized.
     * @param[in] indices Optional sensor selection.
     * @return One model schema name per sensor; cameras without a model use OmniSensorAPI.
     * @throws std::invalid_argument if a model is missing, incompatible, or ambiguous.
     * @throws std::out_of_range if an index is out of range.
     * @throws interfaces::StatusError if the applied schemas cannot be read or inspected.
     */
    std::vector<std::string> getModelSchemas(const std::optional<array::Array>& indices = std::nullopt) const override;

    /**
     * @brief Wrap camera sensor prims for lens configuration.
     * @return Camera batch.
     * @throws std::invalid_argument for lidar, radar, or acoustic sensors.
     */
    prims::Camera getCameras() const;

    /**
     * @brief Set an attribute declared by the sensor's registered schemas.
     * @param[in] name Attribute name.
     * @param[in] values Scalar values or one row per selected sensor. One array-valued row broadcasts across sensors.
     * @param[in] indices Optional sensor selection. An empty selection writes nothing.
     * @details Creates the attribute with its schema-declared type when it is missing. Use inherited
     *          getAttributeValues() to read configuration, and setFrameRates() to set omni:sensor:frameRate. Arbitrary
     *          custom properties can be authored with inherited createAttribute()/setAttributeValues().
     * @throws std::invalid_argument if @p name is omni:sensor:frameRate, the selected sensors' schemas do not declare
     *         the attribute or declare it with conflicting types, or an array-valued attribute receives an array that
     *         has no leading batch dimension or cannot be broadcast to the selection.
     * @throws std::out_of_range if an index is out of range.
     * @throws interfaces::StatusError if the context cannot inspect schema attributes (eNotSupported) or cannot
     *         create or write the attribute, for example when the value count does not match the selection.
     */
    void setConfiguration(const std::string& name,
                          const prims::InputValueType& values,
                          const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Wrap an existing batch and validate its required schemas and camera relationships.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Sensor paths or regular expressions.
     * @param[in] typeName Prim type for this sensor modality.
     * @param[in] productPaths One product per resolved sensor, or empty for <sensor>/RenderProduct.
     * @param[in] requiredSchemas Additional API schemas required on every sensor. Empty adds no checks.
     * @param[in] requiredVariables Required inputs on every product. Empty adds no metadata checks.
     * @throws std::invalid_argument if the model schema is missing, ambiguous, or not applicable, a required schema
     *         or input is missing, the product count does not match the sensor count, the product camera targets do
     *         not match the sensors in order, or a product references no render variables.
     * @throws std::runtime_error if a sensor or product path is missing or has the wrong prim type.
     * @throws interfaces::StatusError if the context cannot read the schemas or relationships.
     */
    RenderedSensor(std::shared_ptr<interfaces::IContext> context,
                   const interfaces::Paths& paths,
                   const std::string& typeName,
                   const std::vector<std::string>& productPaths = {},
                   std::initializer_list<std::string_view> requiredSchemas = {},
                   std::initializer_list<RenderVarRequirement> requiredVariables = {});
};

} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
