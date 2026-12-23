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

#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>

#include <algorithm>
#include <stdexcept>
#include <string_view>
#include <utility>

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
namespace interfaces = isaacsim::common::interfaces;

// Known model/type pairs permit limited direct authoring without schema introspection.
inline constexpr std::pair<std::string_view, std::string_view> g_kModelTypes[]{
    { "OmniSensorGenericLidarWpmAPI", "OmniLidar" },
    { "OmniSensorGenericLidarCoreAPI", "OmniLidar" },
    { "OmniSensorGenericRadarWpmDmatAPI", "OmniRadar" },
    { "OmniSensorGenericAcousticWpmAPI", "OmniAcoustic" },
    { "OmniSensorGenericDepthSensorSingleViewAPI", "Camera" },
    { "OmniSensorAPI", "Camera" },
    { "IsaacContactSensorAPI", "IsaacContactSensor" },
    { "IsaacImuSensorAPI", "IsaacImuSensor" },
    { "IsaacJointStateSensorAPI", "IsaacJointStateSensor" },
    { "IsaacRaycastSensorAPI", "IsaacRaycastSensor" },
    { "OmniSensorGenericCameraCoreAPI", "Camera" },
};

inline constexpr std::string_view getKnownModelType(std::string_view schema)
{
    for (const auto& [name, type] : g_kModelTypes)
    {
        if (name == schema)
        {
            return type;
        }
    }
    return {};
}

// Keep validation errors consistent with the sensor authoring API.
template <class T>
T schemaResult(interfaces::Result<T> result)
{
    if (!result)
    {
        if (result.getError().code == interfaces::StatusCode::eInvalidArgument)
        {
            throw std::invalid_argument(result.getError().message);
        }
        throw interfaces::StatusError(std::move(result.getError()));
    }
    return std::move(result).getValue();
}

inline std::string getModelName(const std::vector<interfaces::SchemaAttribute>& attributes)
{
    const auto found = std::find_if(attributes.begin(), attributes.end(),
                                    [](const auto& attribute) { return attribute.name == "omni:sensor:modelName"; });
    if (found == attributes.end() || !found->fallback)
    {
        return {};
    }
    return std::get<std::string>(*found->fallback);
}

// Model detection includes other sensor families so wrappers can reject conflicting composition.
inline bool isModelSchema(const std::shared_ptr<interfaces::IContext>& context, const std::string& schema)
{
    auto attributes = utils::getPrimInterface(context).getSchemaAttributes("OmniSensor", { schema });
    if (!attributes && attributes.getError().code == interfaces::StatusCode::eNotSupported)
    {
        return schema != "OmniSensorAPI" && !getKnownModelType(schema).empty();
    }
    return !getModelName(schemaResult(std::move(attributes))).empty();
}

} // namespace details
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
