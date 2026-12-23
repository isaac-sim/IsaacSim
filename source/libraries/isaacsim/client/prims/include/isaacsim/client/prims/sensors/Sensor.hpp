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

#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{

/** @brief Requested channel names keyed by RenderVar source name, shared across a sensor batch. */
using OutputChannels = std::map<std::string, std::vector<std::string>>;

/** @brief Required input on each sensor product, matched by source name rather than prim name.
 * @details Additional variables are permitted. Strings must remain valid during wrapper construction.
 */
struct RenderVarRequirement
{
    std::string_view sourceName; ///< Required source name.
    std::string_view dataType; ///< Required RenderVar data type.
    std::string_view sourceType = "raw"; ///< Required source interpretation.
};

/**
 * @brief Common base for batched sensor prim wrappers.
 * @details Inherits transform, visibility, and generic attribute operations from Xform and Prim.
 *          Supplies rational frame rates, OmniSensor API application, and access to the render products and
 *          variables that carry each sensor's outputs. Subclasses identify their model schemas through
 *          getModelSchemas() and provide creation, configuration, and output APIs.
 *          Construct or define sensors through a concrete subclass.
 */
class ISAACSIM_CLIENT_PRIMS_API Sensor : public Xform
{
public:
    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c rendered::LidarSensor::define) instead.
     */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Identify the model schema for each selected sensor.
     * @param[in] indices Optional sensor selection.
     * @return One schema identifier per selected sensor, in selection order.
     * @details Each sensor family defines how its model schemas are identified and validated.
     */
    virtual std::vector<std::string> getModelSchemas(const std::optional<array::Array>& indices = std::nullopt) const = 0;

    /**
     * @brief Wrap the render products in sensor order and check their camera targets.
     * @details The products are read when this method is called, so changed relationships are reflected.
     * @return Batched product configuration, with one product per sensor.
     * @throws std::runtime_error if a product is missing or is not a RenderProduct.
     * @throws std::invalid_argument if the products' camera targets do not match the sensors in order.
     * @throws interfaces::StatusError if the product relationships cannot be read.
     */
    prims::render::RenderProduct getRenderProducts() const;

    /**
     * @brief Wrap the render variables of the products in product and orderedVars order.
     * @param[in] sourceName Optional source-name filter. Empty selects all associated variables.
     * @return Batched variable configuration; a variable shared by several products occurs only once.
     * @throws std::invalid_argument if the products reference no variables, none matches @p sourceName, or the
     *         products' camera targets do not match the sensors.
     * @throws std::runtime_error if a referenced product or variable is missing or has the wrong type.
     * @throws interfaces::StatusError if the relationships or variable attributes cannot be read.
     */
    prims::render::RenderVar getRenderVars(const std::string& sourceName = "") const;

    /**
     * @brief Set the selected sensors' frame rates, authored as omni:sensor:frameRate.
     * @details Creates the double2 attribute on the selected sensors when it is missing, and authors each rate as its
     *          numerator and denominator. nullopt authors (0, 1), which samples at the provider's own cadence. All
     *          rates are validated before any attribute is written.
     * @param[in] frameRates One rate for every selected sensor, or a list of one rate per selected sensor or of one
     *                       rate for all of them; nullopt selects the provider's cadence.
     * @param[in] indices Optional sensor selection.
     * @throws std::invalid_argument if @p frameRates is a list holding neither one rate nor one rate per selected
     *         sensor, or a numerator or denominator is zero or above 2^53.
     * @throws std::out_of_range if an index is out of range.
     * @throws interfaces::StatusError if the context cannot create or write the attribute.
     */
    void setFrameRates(const std::variant<std::optional<interfaces::RationalRate>,
                                          std::vector<std::optional<interfaces::RationalRate>>>& frameRates,
                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Read the selected sensors' frame rates from omni:sensor:frameRate.
     * @param[in] indices Optional sensor selection.
     * @return One rate per selected sensor, or nullopt where a zero numerator selects the provider's cadence.
     * @throws std::out_of_range if an index is out of range.
     * @throws std::runtime_error if a value does not hold two numeric components, or holds neither a zero numerator
     *         nor a positive one over a positive denominator, both integers of at most 2^53.
     * @throws interfaces::StatusError if the context cannot read omni:sensor:frameRate for a selected sensor, for
     *         example eInvalidArgument with the absence detail when no value is available.
     * @note On OVStage, which applies no schema defaults, a value that was never written throws
     *       interfaces::StatusError; OpenUSD returns the schema default.
     */
    std::vector<std::optional<interfaces::RationalRate>> getFrameRates(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Apply an additional sensor API, including multi-apply emitter or acoustic topology APIs.
     * @param[in] schemaType API schema name.
     * @param[in] instanceName Instance for multi-apply APIs, or nullopt.
     * @param[in] indices Optional sensor selection.
     * @details Checks that the schema is applicable to the sensor prim type before applying it. Schema defaults are
     *          not authored. A model API is accepted only when it is the model already applied to every selected
     *          sensor. On a context that cannot check schema applicability, use the inherited applyApi(), which
     *          applies the schema without these checks, and createAttribute()/setAttributeValues() for explicit values.
     * @throws std::invalid_argument if schemaType does not start with OmniSensor, the schema is not applicable to the
     *         sensor prim type, or a model API differs from the model already applied to a selected sensor.
     * @throws std::out_of_range if an index is out of range.
     * @throws interfaces::StatusError if the context does not implement IPrim or cannot check schema
     *         applicability (eNotSupported), or if applying the schema fails.
     */
    void applySensorApi(const std::string& schemaType,
                        const std::optional<std::string>& instanceName = std::nullopt,
                        const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Wrap existing sensor prims of the type required by a subclass.
     * @details The render products are not checked here: getRenderProducts() checks them when they are accessed.
     * @param[in] context Simulation data context retained by the wrapper.
     * @param[in] paths Sensor paths or regular expressions.
     * @param[in] typeName Prim type required by the sensor subclass.
     * @param[in] productPaths One product path per resolved sensor, or empty for <sensor>/RenderProduct.
     * @throws std::runtime_error if a path is missing or has the wrong prim type.
     * @throws std::invalid_argument if @p productPaths holds neither zero paths nor one path per sensor.
     */
    Sensor(std::shared_ptr<interfaces::IContext> context,
           const interfaces::Paths& paths,
           const std::string& typeName,
           const std::vector<std::string>& productPaths = {});

    std::string m_typeName; ///< Required prim type shared by schema-aware operations in sensor subclasses.
    std::vector<std::string> m_productPaths; ///< Product paths in sensor order, checked on access.
};

} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
