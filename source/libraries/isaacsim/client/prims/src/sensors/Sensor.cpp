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

#include "SensorAuthoring.hpp"
#include "SensorOutputs.hpp"
#include "SensorSchema.hpp"

#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/render/RenderProduct.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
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

namespace utils = isaacsim::client::utils;
using details::formatPaths;
using details::getModelName;
using details::schemaResult;

Sensor::Sensor(std::shared_ptr<interfaces::IContext> context,
               const interfaces::Paths& paths,
               const std::string& typeName,
               const std::vector<std::string>& productPaths)
    : Xform(std::move(context), paths, typeName),
      m_typeName(typeName),
      m_productPaths(details::productPathsFor(m_paths, productPaths))
{
}

prims::render::RenderProduct Sensor::getRenderProducts() const
{
    prims::render::RenderProduct products(m_context, m_productPaths);
    const auto cameraPaths = products.getCameraPaths();
    if (cameraPaths != m_paths)
    {
        throw std::invalid_argument("The camera targets of the render products " + formatPaths(m_productPaths) +
                                    " must match the sensors " + formatPaths(m_paths) + " in order, got " +
                                    formatPaths(cameraPaths));
    }
    return products;
}

prims::render::RenderVar Sensor::getRenderVars(const std::string& sourceName) const
{
    return details::getRenderVars(m_context, getRenderProducts().getOrderedVarPaths(), sourceName);
}

void Sensor::setFrameRates(const std::variant<std::optional<interfaces::RationalRate>,
                                              std::vector<std::optional<interfaces::RationalRate>>>& frameRates,
                           const std::optional<array::Array>& indices) const
{
    const auto count = _resolveIndexValues(indices).size();
    const auto* rate = std::get_if<std::optional<interfaces::RationalRate>>(&frameRates);
    const auto rates = rate ? std::vector<std::optional<interfaces::RationalRate>>{ *rate } :
                              std::get<std::vector<std::optional<interfaces::RationalRate>>>(frameRates);
    if (rates.size() != 1 && rates.size() != count)
    {
        throw std::invalid_argument("'frame_rates' must hold one rate or one rate per selected sensor, got " +
                                    std::to_string(rates.size()) + " for " + std::to_string(count) + " sensors");
    }
    const auto rows = details::frameRateRows(rates, "frame_rates");
    if (count != 0)
    {
        details::writeFrameRates(*this, rows.broadcastTo({ static_cast<int64_t>(count), 2 }), indices);
    }
}

std::vector<std::optional<interfaces::RationalRate>> Sensor::getFrameRates(const std::optional<array::Array>& indices) const
{
    const auto paths = _resolveIndexedPaths(indices);
    if (paths.empty())
    {
        return {};
    }
    const auto values = getAttributeValues("omni:sensor:frameRate", indices);
    const auto* numeric = std::get_if<array::Array>(&values);
    if (!numeric || numeric->size() != paths.size() * 2)
    {
        throw std::runtime_error("The 'omni:sensor:frameRate' values of the sensors " + formatPaths(paths) +
                                 " must hold two numeric components per sensor");
    }
    const auto lanes = numeric->toDtype(array::Dtype::Float64()).flatten().get<std::vector<double>>();
    // Lanes are integers that a double holds exactly, as setFrameRates() authors them and ovsensors reads them.
    const auto exact = [](double lane)
    {
        // Inside the lambda: MSVC does not let a capture-less lambda read a floating-point constexpr local.
        constexpr double maxExact = 9007199254740992.0; // 2^53
        return lane >= 0 && lane <= maxExact && std::floor(lane) == lane;
    };
    std::vector<std::optional<interfaces::RationalRate>> rates;
    rates.reserve(paths.size());
    for (size_t i = 0; i < paths.size(); ++i)
    {
        const double numerator = lanes[2 * i];
        const double denominator = lanes[2 * i + 1];
        if (!exact(numerator) || !exact(denominator) || denominator == 0)
        {
            std::ostringstream message;
            message << "The 'omni:sensor:frameRate' of the sensor '" << paths[i] << "' is (" << numerator << ", "
                    << denominator << "), which is neither a frame rate nor the provider's cadence: expected integer "
                    << "lanes of at most 2^53 over a positive denominator";
            throw std::runtime_error(message.str());
        }
        // A zero numerator selects the provider's cadence, whatever the denominator.
        rates.push_back(numerator == 0 ? std::nullopt :
                                         std::optional<interfaces::RationalRate>(interfaces::RationalRate{
                                             static_cast<uint64_t>(numerator), static_cast<uint64_t>(denominator) }));
    }
    return rates;
}

void Sensor::applySensorApi(const std::string& schemaType,
                            const std::optional<std::string>& instanceName,
                            const std::optional<array::Array>& indices) const
{
    if (schemaType.find("OmniSensor") != 0)
    {
        throw std::invalid_argument("Expected an OmniSensor API schema in 'schema_type', got '" + schemaType + "'");
    }
    const auto schema = schemaType + (instanceName ? ":" + *instanceName : "");
    auto& primInterface = utils::getPrimInterface(m_context);
    if (!schemaResult(primInterface.canApplyApiSchema(m_typeName, schema)))
    {
        throw std::invalid_argument("The sensor API schema '" + schema + "' is not applicable to the prim type '" +
                                    m_typeName + "'");
    }
    const bool isModel = !getModelName(schemaResult(primInterface.getSchemaAttributes(m_typeName, { schema }))).empty();
    if (isModel)
    {
        for (const auto& current : getModelSchemas(indices))
        {
            if (current != schema)
            {
                throw std::invalid_argument("Cannot apply the model '" + schema + "' to sensors with the model '" +
                                            current +
                                            "': applying another model is not a migration. Select the "
                                            "'model_schema' during creation");
            }
        }
    }
    applyApi(schemaType, instanceName, indices);
}

} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
