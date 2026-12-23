// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../SensorAuthoring.hpp"
#include "../SensorOutputs.hpp"
#include "../SensorSchema.hpp"

#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace sensors
{
namespace physics
{

namespace utils = isaacsim::client::utils;
using sensors::details::getKnownModelType;
using sensors::details::getModelName;
using sensors::details::schemaResult;

std::string details::validateModel(const std::shared_ptr<interfaces::IContext>& context, const std::string& schema)
{
    // Subclasses of the protected PhysicsSensor constructor can pass any schema, so this check stays at runtime.
    const std::string typeName(getKnownModelType(schema));
    if (typeName.empty() || schema.find("Isaac") != 0)
    {
        throw std::invalid_argument("Unsupported physics sensor model '" + schema +
                                    "': expected IsaacContactSensorAPI, IsaacImuSensorAPI, IsaacJointStateSensorAPI "
                                    "or IsaacRaycastSensorAPI");
    }
    auto& primInterface = utils::getPrimInterface(context);
    auto applicable = primInterface.canApplyApiSchema(typeName, schema);
    if (!applicable && applicable.getError().code == interfaces::StatusCode::eNotSupported)
    {
        return typeName;
    }
    if (!schemaResult(std::move(applicable)))
    {
        throw std::invalid_argument("The physics sensor schema '" + schema + "' cannot be applied to the prim type '" +
                                    typeName + "'");
    }
    // Inspect on OmniSensor so built-in model APIs on concrete types do not hide a missing model default.
    const auto name = getModelName(schemaResult(primInterface.getSchemaAttributes("OmniSensor", { schema })));
    if (name != typeName)
    {
        throw std::invalid_argument("The physics model schema '" + schema + "' has the omni:sensor:modelName default '" +
                                    name + "', expected '" + typeName + "'");
    }
    return typeName;
}

PhysicsSensor::PhysicsSensor(std::shared_ptr<interfaces::IContext> context,
                             const interfaces::Paths& paths,
                             const std::string& modelSchema,
                             const std::vector<std::string>& productPaths,
                             std::initializer_list<std::string_view> requiredSchemas,
                             std::initializer_list<RenderVarRequirement> requiredVariables)
    : sensors::Sensor(std::move(context), paths, "OmniSensor", productPaths), m_modelSchema(modelSchema)
{
    getModelSchemas();
    sensors::details::validateRequiredSchemas(*this, requiredSchemas);
    if (requiredVariables.size() != 0)
    {
        sensors::details::getRenderVars(m_context, getRenderProducts().getOrderedVarPaths(), "", requiredVariables);
    }
}

std::vector<std::string> PhysicsSensor::getModelSchemas(const std::optional<array::Array>& indices) const
{
    const auto schemas = getAppliedSchemas(indices);
    if (schemas.empty())
    {
        return {};
    }
    const auto paths = _resolveIndexedPaths(indices);
    const auto primType = details::validateModel(m_context, m_modelSchema);
    const auto types = getTypeName(indices);
    for (size_t index = 0; index < types.size(); ++index)
    {
        // Early authoring assets used OmniSensor with an explicit physics model API.
        if (types[index] != primType && types[index] != "OmniSensor")
        {
            throw std::invalid_argument("The physics model '" + m_modelSchema + "' does not match the prim type '" +
                                        types[index] + "' of the prim at '" + paths[index] + "': expected '" +
                                        primType + "' or 'OmniSensor'");
        }
    }
    std::set<std::vector<std::string>> checked;
    std::map<std::string, bool> candidates;
    for (size_t index = 0; index < schemas.size(); ++index)
    {
        const auto& row = schemas[index];
        if (!checked.insert(row).second)
        {
            continue;
        }
        const auto contains = [&](const std::string& name)
        { return std::find(row.begin(), row.end(), name) != row.end(); };
        if (!contains(m_modelSchema) || !contains("OmniSensorAPI") || !contains("IsaacPhysicsSensorAPI"))
        {
            throw std::invalid_argument("Expected the physics model '" + m_modelSchema +
                                        "', IsaacPhysicsSensorAPI and OmniSensorAPI on the prim at '" + paths[index] +
                                        "'");
        }
        for (const auto& schema : row)
        {
            if (schema == m_modelSchema)
            {
                continue;
            }
            auto found = candidates.find(schema);
            if (found == candidates.end())
            {
                found = candidates.emplace(schema, sensors::details::isModelSchema(m_context, schema)).first;
            }
            if (found->second)
            {
                throw std::invalid_argument("Multiple sensor model schemas are applied to the prim at '" +
                                            paths[index] + "': '" + m_modelSchema + "' and '" + schema + "'");
            }
        }
    }
    return std::vector<std::string>(schemas.size(), m_modelSchema);
}

} // namespace physics
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
