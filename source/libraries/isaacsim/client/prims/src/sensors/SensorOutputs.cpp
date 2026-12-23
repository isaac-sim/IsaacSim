// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "SensorOutputs.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/render/RenderVar.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>

#include <algorithm>
#include <cstddef>
#include <initializer_list>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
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
namespace details
{
std::vector<std::string> productPathsFor(const std::vector<std::string>& sensors, const std::vector<std::string>& supplied)
{
    if (!supplied.empty())
    {
        if (supplied.size() != sensors.size())
        {
            throw std::invalid_argument("Expected " + std::to_string(sensors.size()) +
                                        " paths in 'product_paths', one per sensor, got " +
                                        std::to_string(supplied.size()));
        }
        return supplied;
    }
    std::vector<std::string> paths;
    paths.reserve(sensors.size());
    for (const auto& path : sensors)
    {
        paths.push_back(path + "/RenderProduct");
    }
    return paths;
}

std::vector<Output> selectOutputs(Catalog<OutputSpec> available,
                                  Catalog<std::string_view> defaults,
                                  const std::optional<std::vector<std::string>>& requested,
                                  const OutputChannels& channels)
{
    const auto count = requested ? requested->size() : defaults.count;
    if (count == 0)
    {
        throw std::invalid_argument("Sensor outputs must not be empty");
    }
    std::vector<Output> result;
    result.reserve(count);
    for (size_t index = 0; index < count; ++index)
    {
        const std::string_view name = requested ? std::string_view((*requested)[index]) : defaults.data[index];
        if (std::any_of(result.begin(), result.end(), [&](const auto& output) { return output.sourceName == name; }))
        {
            throw std::invalid_argument("Duplicate sensor output: " + std::string(name));
        }
        const auto found = std::find_if(
            available.begin(), available.end(), [&](const auto& output) { return output.sourceName == name; });
        if (found == available.end())
        {
            throw std::invalid_argument("Unsupported output for this sensor modality: " + std::string(name));
        }
        Output output{ std::string(name), std::string(found->dataType), {} };
        const auto selected = channels.find(output.sourceName);
        if (selected != channels.end())
        {
            if (selected->second.empty() || found->channels.empty())
            {
                throw std::invalid_argument("Output does not accept an empty or unsupported channel selection: " +
                                            output.sourceName);
            }
            for (auto channelIt = selected->second.begin(); channelIt != selected->second.end(); ++channelIt)
            {
                const auto& channel = *channelIt;
                if (std::find(found->channels.begin(), found->channels.end(), channel) == found->channels.end())
                {
                    throw std::invalid_argument("Unsupported channel for " + output.sourceName + ": " + channel);
                }
                if (std::find(selected->second.begin(), channelIt, channel) != channelIt)
                {
                    throw std::invalid_argument("Duplicate channel for " + output.sourceName + ": " + channel);
                }
            }
            output.channels = selected->second;
        }
        else
        {
            const auto selectedChannels = found->defaultChannels.empty() ? found->channels : found->defaultChannels;
            output.channels.reserve(selectedChannels.count);
            for (const auto channel : selectedChannels)
            {
                output.channels.emplace_back(channel);
            }
        }
        result.push_back(std::move(output));
    }
    for (const auto& [name, selection] : channels)
    {
        if (std::none_of(result.begin(), result.end(), [&](const auto& output) { return output.sourceName == name; }))
        {
            throw std::invalid_argument("Channel selection requires a selected output: " + name);
        }
    }
    return result;
}

void validateRequiredSchemas(const Prim& sensors, std::initializer_list<std::string_view> schemas)
{
    for (const auto schema : schemas)
    {
        if (!array::all(sensors.hasApi(std::string(schema))).item<bool>())
        {
            throw std::invalid_argument("Missing required sensor schema: " + std::string(schema));
        }
    }
}

prims::render::RenderVar getRenderVars(const std::shared_ptr<interfaces::IContext>& context,
                                       const std::vector<std::vector<std::string>>& orderedPaths,
                                       const std::string& sourceName,
                                       std::initializer_list<RenderVarRequirement> required)
{
    std::vector<std::string> paths;
    size_t count = 0;
    for (const auto& row : orderedPaths)
    {
        count += row.size();
    }
    paths.reserve(count);
    std::unordered_set<std::string_view> seen;
    seen.reserve(count);
    for (const auto& row : orderedPaths)
    {
        for (const auto& path : row)
        {
            if (seen.insert(path).second)
            {
                paths.push_back(path);
            }
        }
    }
    if (paths.empty())
    {
        throw std::invalid_argument("No associated render variables");
    }
    prims::render::RenderVar variables(context, paths);
    if (sourceName.empty() && required.size() == 0)
    {
        return variables;
    }
    const auto sources = variables.getSourceNames();
    if (required.size() != 0)
    {
        const auto types = variables.getDataTypes();
        const auto sourceTypes = variables.getSourceTypes();
        std::unordered_map<std::string_view, size_t> indices;
        indices.reserve(paths.size());
        for (size_t index = 0; index < paths.size(); ++index)
        {
            indices.emplace(paths[index], index);
        }
        for (const auto& row : orderedPaths)
        {
            for (const auto& input : required)
            {
                const auto found =
                    std::find_if(row.begin(), row.end(),
                                 [&](const auto& path) { return sources[indices.at(path)] == input.sourceName; });
                if (found == row.end() || types[indices.at(*found)] != input.dataType ||
                    sourceTypes[indices.at(*found)] != input.sourceType)
                {
                    throw std::invalid_argument("Missing or incorrectly typed required sensor input: " +
                                                std::string(input.sourceName));
                }
            }
        }
    }
    if (sourceName.empty())
    {
        return variables;
    }
    std::vector<std::string> matching;
    matching.reserve(paths.size());
    for (size_t index = 0; index < paths.size(); ++index)
    {
        if (sources[index] == sourceName)
        {
            matching.push_back(paths[index]);
        }
    }
    if (matching.empty())
    {
        throw std::invalid_argument("No associated render variables match: " + sourceName);
    }
    return prims::render::RenderVar(context, matching);
}
} // namespace details
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
