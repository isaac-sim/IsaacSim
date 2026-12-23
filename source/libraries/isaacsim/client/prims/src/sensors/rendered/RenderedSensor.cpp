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

#include "../SensorAuthoring.hpp"
#include "../SensorOutputs.hpp"
#include "../SensorSchema.hpp"

#include <isaacsim/client/prims/Camera.hpp>
#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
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
namespace rendered
{

namespace utils = isaacsim::client::utils;
using sensors::details::getKnownModelType;
using sensors::details::getModelName;
using sensors::details::schemaResult;

void details::validateModel(const std::shared_ptr<interfaces::IContext>& context,
                            const std::string& typeName,
                            const std::string& schema)
{
    if (schema.find("OmniSensor") != 0 || schema.find(':') != std::string::npos)
    {
        throw std::invalid_argument("Expected a single-apply sensor model API starting with OmniSensor, got '" +
                                    schema + "'");
    }
    auto& primInterface = utils::getPrimInterface(context);
    auto applicable = primInterface.canApplyApiSchema(typeName, schema);
    if (!applicable && applicable.getError().code == interfaces::StatusCode::eNotSupported)
    {
        const auto knownType = getKnownModelType(schema);
        if (knownType.empty())
        {
            throw interfaces::StatusError({ interfaces::StatusCode::eNotSupported,
                                            "This backend cannot validate custom sensor model schemas: " + schema,
                                            {} });
        }
        if (knownType != typeName)
        {
            throw std::invalid_argument("The sensor model schema '" + schema +
                                        "' is not applicable to the prim type '" + typeName + "'");
        }
        return;
    }
    if (!schemaResult(std::move(applicable)))
    {
        throw std::invalid_argument("The sensor model schema '" + schema + "' is not applicable to the prim type '" +
                                    typeName + "'");
    }
    const auto name = getModelName(schemaResult(primInterface.getSchemaAttributes(typeName, { schema })));
    if (name.empty() && !(typeName == "Camera" && schema == "OmniSensorAPI"))
    {
        throw std::invalid_argument("Expected a sensor model API with an omni:sensor:modelName default, got '" +
                                    schema + "'");
    }
}

RenderedSensor::RenderedSensor(std::shared_ptr<interfaces::IContext> context,
                               const interfaces::Paths& paths,
                               const std::string& typeName,
                               const std::vector<std::string>& productPaths,
                               std::initializer_list<std::string_view> requiredSchemas,
                               std::initializer_list<RenderVarRequirement> requiredVariables)
    : sensors::Sensor(std::move(context), paths, typeName, productPaths)
{
    getModelSchemas();
    sensors::details::validateRequiredSchemas(*this, requiredSchemas);
    // Rendered sensors require their outputs, so the products are checked on construction as well as on access.
    const auto orderedPaths = getRenderProducts().getOrderedVarPaths();
    for (size_t i = 0; i < orderedPaths.size(); ++i)
    {
        if (orderedPaths[i].empty())
        {
            throw std::invalid_argument("Every sensor product must reference render variables: the product '" +
                                        m_productPaths[i] + "' of the sensor '" + m_paths[i] + "' has none");
        }
    }
    sensors::details::getRenderVars(m_context, orderedPaths, "", requiredVariables);
}

std::vector<std::string> RenderedSensor::getModelSchemas(const std::optional<array::Array>& indices) const
{
    const auto paths = _resolveIndexedPaths(indices);
    const auto compositions = getAppliedSchemas(indices);
    std::map<std::vector<std::string>, std::string> resolved;
    std::map<std::string, bool> candidates;
    std::vector<std::string> result;
    result.reserve(compositions.size());
    for (size_t index = 0; index < compositions.size(); ++index)
    {
        const auto& applied = compositions[index];
        if (resolved.find(applied) == resolved.end())
        {
            std::string selected;
            for (const auto& schema : applied)
            {
                if (schema.find(':') != std::string::npos)
                {
                    continue;
                }
                auto found = candidates.find(schema);
                if (found == candidates.end())
                {
                    const bool isModel = sensors::details::isModelSchema(m_context, schema);
                    if (isModel)
                    {
                        details::validateModel(m_context, m_typeName, schema);
                    }
                    found = candidates.emplace(schema, isModel).first;
                }
                if (!found->second)
                {
                    continue;
                }
                if (!selected.empty())
                {
                    throw std::invalid_argument("Multiple sensor model schemas are applied to the prim at '" +
                                                paths[index] + "': '" + selected + "' and '" + schema + "'");
                }
                selected = schema;
            }
            if (selected.empty())
            {
                if (m_typeName != "Camera" || std::find(applied.begin(), applied.end(), "OmniSensorAPI") == applied.end())
                {
                    throw std::invalid_argument("Missing sensor model schema for the " + m_typeName + " prim at '" +
                                                paths[index] + "'");
                }
                selected = "OmniSensorAPI";
            }
            resolved.emplace(applied, selected);
        }
        result.push_back(resolved.at(applied));
    }
    return result;
}

prims::Camera RenderedSensor::getCameras() const
{
    if (m_typeName != "Camera")
    {
        throw std::invalid_argument("The " + m_typeName + " sensors are not cameras");
    }
    return prims::Camera(m_context, m_paths);
}

void RenderedSensor::setConfiguration(const std::string& name,
                                      const prims::InputValueType& values,
                                      const std::optional<array::Array>& indices) const
{
    if (name == "omni:sensor:frameRate")
    {
        // setFrameRates() checks every rate, and authors the provider's cadence too.
        throw std::invalid_argument("Set 'omni:sensor:frameRate' with setFrameRates(), set_frame_rates() in Python");
    }
    // Resolve every selected prim's schema before writing any values.
    const auto selectedPaths = _resolveIndexedPaths(indices);
    if (selectedPaths.empty())
    {
        return;
    }
    prims::Prim selected(m_context, selectedPaths);
    const auto schemas = selected.getAppliedSchemas();
    const std::set<std::vector<std::string>> distinctSchemas(schemas.begin(), schemas.end());
    std::optional<interfaces::SchemaAttribute> attribute;
    for (const auto& applied : distinctSchemas)
    {
        const auto attributes = schemaResult(utils::getPrimInterface(m_context).getSchemaAttributes(m_typeName, applied));
        const auto found =
            std::find_if(attributes.begin(), attributes.end(), [&](const auto& item) { return item.name == name; });
        if (found == attributes.end())
        {
            throw std::invalid_argument("The attribute '" + name + "' is not declared by the schemas of the " +
                                        m_typeName + " sensors");
        }
        if (attribute && attribute->typeName != found->typeName)
        {
            throw std::invalid_argument("The sensor schemas declare conflicting types for the attribute '" + name +
                                        "': '" + attribute->typeName + "' and '" + found->typeName + "'");
        }
        if (!attribute)
        {
            attribute = *found;
        }
    }
    selected.createAttribute(name, attribute->typeName);
    // Array properties accept one shared row as a sensor convenience. Scalar broadcasting,
    // numeric conversion, and batch validation belong to the generic attribute writer.
    std::visit(
        [&](const auto& value)
        {
            using Type = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Type, array::Array>)
            {
                if (attribute->typeName.find("[]") != std::string::npos)
                {
                    auto shape = value.shape().shape();
                    if (shape.empty())
                    {
                        throw std::invalid_argument("The array attribute '" + name +
                                                    "' requires values with a leading batch dimension, got a 0-d "
                                                    "array");
                    }
                    shape.front() = static_cast<int64_t>(selected.size());
                    selected.setAttributeValues(name, value.broadcastTo(array::Shape(shape)));
                    return;
                }
            }
            else if constexpr (std::is_same_v<Type, std::vector<std::vector<std::string>>> ||
                               std::is_same_v<Type, interfaces::Values::ArrayList>)
            {
                if (value.size() == 1)
                {
                    selected.setAttributeValues(name, Type(selected.size(), value.front()));
                    return;
                }
            }
            selected.setAttributeValues(name, value);
        },
        values);
}

} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
