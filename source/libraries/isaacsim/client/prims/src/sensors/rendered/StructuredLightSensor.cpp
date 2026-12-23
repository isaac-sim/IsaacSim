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

#include "../../details/Arguments.hpp"
#include "../SensorAuthoring.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/lights/RectLight.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/StructuredLightSensor.hpp>
#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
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
namespace rendered
{

namespace utils = isaacsim::client::utils;

StructuredLightSensor::StructuredLightSensor(std::shared_ptr<interfaces::IContext> context,
                                             const interfaces::Paths& paths,
                                             const std::vector<std::string>& productPaths,
                                             const std::vector<std::string>& projectorPaths)
    : RenderedSensor(std::move(context), paths, "Camera", productPaths), m_projectorPaths(projectorPaths)
{
    if (m_projectorPaths.empty())
    {
        m_projectorPaths.reserve(size());
        for (const auto& path : this->paths())
        {
            m_projectorPaths.push_back(path + "/Projector");
        }
    }
    if (m_projectorPaths.size() != size())
    {
        throw std::invalid_argument("Expected " + std::to_string(size()) +
                                    " paths in 'projector_paths', one per camera, got " +
                                    std::to_string(m_projectorPaths.size()));
    }
    auto children = getProjectors().getChildren();
    std::vector<std::string> childPaths;
    for (auto& row : children)
    {
        std::sort(row.begin(), row.end());
        childPaths.insert(childPaths.end(), row.begin(), row.end());
    }
    const auto types =
        childPaths.empty() ? std::vector<std::string>{} : prims::Prim(m_context, childPaths, false).getTypeName();
    std::vector<std::string> patternPaths;
    patternPaths.reserve(childPaths.size());
    m_patternPaths.reserve(children.size());
    size_t index = 0;
    for (size_t camera = 0; camera < children.size(); ++camera)
    {
        auto& patterns = m_patternPaths.emplace_back();
        for (const auto& child : children[camera])
        {
            if (types[index++] == "RectLight")
            {
                patterns.push_back(child);
                patternPaths.push_back(child);
            }
        }
        if (patterns.empty())
        {
            throw std::invalid_argument("A projector must contain at least one pattern light: the projector '" +
                                        m_projectorPaths[camera] + "' has no RectLight child");
        }
    }
    // Child types were checked above; read the required attributes without resolving the same paths again.
    prims::Prim lights(m_context, patternPaths, false);
    const auto flags =
        std::get<array::Array>(lights.getAttributeValues("isProjector")).flatten().get<std::vector<bool>>();
    const auto shaping = lights.hasApi("ShapingAPI").flatten().get<std::vector<bool>>();
    const auto textures = std::get<std::vector<std::string>>(lights.getAttributeValues("inputs:texture:file"));
    const auto directions =
        std::get<std::vector<std::string>>(lights.getAttributeValues("projector:directionTexture:file"));
    for (size_t i = 0; i < lights.size(); ++i)
    {
        if (!flags[i] || !shaping[i] || textures[i].empty() || directions[i].empty())
        {
            throw std::invalid_argument("Invalid structured-light projector pattern: " + lights.paths()[i]);
        }
    }
}

StructuredLightSensor StructuredLightSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                                    const interfaces::Paths& paths,
                                                    const std::vector<std::string>& patternTextures,
                                                    const std::string& directionTexture,
                                                    const std::vector<std::string>& productPaths,
                                                    const std::string& modelSchema,
                                                    const std::optional<std::vector<std::string>>& outputs,
                                                    const OutputChannels& outputChannels,
                                                    const std::optional<std::string>& provider,
                                                    std::optional<uint32_t> host,
                                                    std::optional<bool> enabled,
                                                    std::optional<interfaces::RationalRate> frameRate)
{
    if (patternTextures.empty() || directionTexture.empty() ||
        std::any_of(patternTextures.begin(), patternTextures.end(), [](const auto& path) { return path.empty(); }))
    {
        throw std::invalid_argument(
            "Structured-light rigs require nonempty 'pattern_textures' and 'direction_texture' asset paths");
    }
    {
        const std::vector<std::string> sensors = prims::details::toStringList(paths);
        const std::unordered_set<std::string_view> sensorPaths(sensors.begin(), sensors.end());
        for (std::string_view product : productPaths)
        {
            for (auto ancestor = product; !ancestor.empty(); ancestor = ancestor.substr(0, ancestor.rfind('/')))
            {
                const auto separator = ancestor.rfind('/');
                if (separator == std::string_view::npos)
                {
                    break; // Shared authoring rejects malformed paths.
                }
                if (ancestor.substr(separator + 1) == "Projector" && sensorPaths.count(ancestor.substr(0, separator)))
                {
                    throw std::invalid_argument("Render products must be outside the projector subtree, got '" +
                                                std::string(product) + "'");
                }
            }
        }
    }
    return details::defineSensor<StructuredLightSensor>(
        context, paths, "Camera", modelSchema, productPaths, details::cameraOutputs(outputs, outputChannels), provider,
        host, enabled, frameRate,
        [&](const details::AuthoredSensor& rig)
        {
            auto& primInterface = utils::getPrimInterface(context);
            std::vector<std::string> projectors;
            projectors.reserve(rig.sensors.size());
            for (const auto& sensor : rig.sensors)
            {
                projectors.push_back(sensor + "/Projector");
                utils::take(primInterface.definePrim({ projectors.back() }, "Xform"));
            }
            sensors::details::resetXformOpsIfSupported(context, projectors);
            for (size_t index = 0; index < patternTextures.size(); ++index)
            {
                std::ostringstream suffix;
                suffix << "/Pattern_" << std::setw(8) << std::setfill('0') << index;
                std::vector<std::string> lightPaths;
                lightPaths.reserve(projectors.size());
                for (const auto& projector : projectors)
                {
                    lightPaths.push_back(projector + suffix.str());
                    utils::take(primInterface.definePrim({ lightPaths.back() }, "RectLight"));
                }
                prims::Prim lights(context, lightPaths);
                lights.applyApi("ShapingAPI");
                const auto numeric = [&](const std::string& name, const std::string& type, const array::Array& value)
                {
                    lights.createAttribute(name, type);
                    lights.setAttributeValues(name, value);
                };
                numeric("inputs:intensity", "float", array::Array(std::vector<float>{ 150000 }));
                numeric("inputs:width", "float", array::Array(std::vector<float>{ 1 }));
                numeric("inputs:height", "float", array::Array(std::vector<float>{ 1 }));
                numeric("isProjector", "bool", array::Array(std::vector<bool>{ true }));
                numeric("visibleInPrimaryRay", "bool", array::Array(std::vector<bool>{ false }));
                lights.createAttribute("inputs:texture:file", "asset");
                lights.setAttributeValues("inputs:texture:file", patternTextures[index]);
                lights.createAttribute("projector:directionTexture:file", "asset");
                lights.setAttributeValues("projector:directionTexture:file", directionTexture);
                lights.createAttribute("visibility", "token");
                lights.setAttributeValues("visibility", index == 0 ? std::string("inherited") : std::string("invisible"));
            }
        });
}

prims::Xform StructuredLightSensor::getProjectors() const
{
    return prims::Xform(getContext(), m_projectorPaths);
}

prims::lights::RectLight StructuredLightSensor::getPatternLights() const
{
    std::vector<std::string> paths;
    for (const auto& row : m_patternPaths)
    {
        paths.insert(paths.end(), row.begin(), row.end());
    }
    return prims::lights::RectLight(getContext(), paths);
}

const std::vector<std::vector<std::string>>& StructuredLightSensor::getPatternPaths() const
{
    return m_patternPaths;
}

void StructuredLightSensor::setActivePatterns(const array::Array& activePatterns,
                                              const std::optional<array::Array>& indices) const
{
    const auto selected = _resolveIndexValues(indices);
    const auto rows = activePatterns.broadcastTo({ selected.size(), 1 }).flatten().get<std::vector<double>>();
    std::vector<std::string> lights;
    std::vector<std::string> visibility;
    for (size_t i = 0; i < selected.size(); ++i)
    {
        const auto& patterns = m_patternPaths[static_cast<size_t>(selected[i])];
        if (!std::isfinite(rows[i]) || std::floor(rows[i]) != rows[i] || rows[i] < -1 ||
            rows[i] >= static_cast<double>(patterns.size()))
        {
            throw std::invalid_argument("Invalid pattern index " + std::to_string(rows[i]) +
                                        " in 'active_patterns' for the camera '" +
                                        m_paths[static_cast<size_t>(selected[i])] +
                                        "': expected -1 or an index below " + std::to_string(patterns.size()));
        }
        for (size_t pattern = 0; pattern < patterns.size(); ++pattern)
        {
            lights.push_back(patterns[pattern]);
            visibility.push_back(static_cast<double>(pattern) == rows[i] ? "inherited" : "invisible");
        }
    }
    if (!lights.empty())
    {
        prims::Prim(getContext(), lights).setAttributeValues("visibility", visibility);
    }
}

array::Array StructuredLightSensor::getActivePatterns(const std::optional<array::Array>& indices) const
{
    const auto selected = _resolveIndexValues(indices);
    std::vector<std::string> lights;
    for (const auto index : selected)
    {
        const auto& patterns = m_patternPaths[static_cast<size_t>(index)];
        lights.insert(lights.end(), patterns.begin(), patterns.end());
    }
    const auto visibility =
        lights.empty() ? std::vector<std::string>{} :
                         std::get<std::vector<std::string>>(
                             prims::Prim(getContext(), lights, /*resolvePaths=*/false).getAttributeValues("visibility"));
    std::vector<int32_t> activePatterns;
    activePatterns.reserve(selected.size());
    size_t offset = 0;
    for (const auto index : selected)
    {
        const auto count = m_patternPaths[static_cast<size_t>(index)].size();
        int32_t active = -1;
        for (size_t pattern = 0; pattern < count && active < 0; ++pattern)
        {
            if (visibility[offset + pattern] != "invisible")
            {
                active = static_cast<int32_t>(pattern);
            }
        }
        activePatterns.push_back(active);
        offset += count;
    }
    return array::Array(activePatterns).reshape({ -1, 1 });
}

} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
