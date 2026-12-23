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

#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/Sensors.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <iterator>
#include <memory>
#include <optional>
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
namespace rendered
{

using sensors::details::Catalog;
using sensors::details::OutputSpec;
using sensors::details::selectOutputs;

namespace
{

template <class T, size_t N, size_t M>
constexpr std::array<T, N + M> concatenate(const T (&first)[N], const T (&second)[M])
{
    std::array<T, N + M> result{};
    for (size_t i = 0; i < N; ++i)
    {
        result[i] = first[i];
    }
    for (size_t i = 0; i < M; ++i)
    {
        result[N + i] = second[i];
    }
    return result;
}

// Catalogs describe the supported authoring contract, not renderer output acquisition.
constexpr OutputSpec g_kCameraOutputs[]{ { "LdrColor", "color4f", {}, {} },
                                         { "HdrColor", "color4f", {}, {} },
                                         { "DepthSD", "float", {}, {} },
                                         { "DistanceToCameraSD", "float", {}, {} },
                                         { "DistanceToImagePlaneSD", "float", {}, {} },
                                         { "NormalSD", "float3", {}, {} },
                                         { "Camera3dPositionSD", "float3", {}, {} },
                                         { "DiffuseAlbedoSD", "color3f", {}, {} } };
constexpr OutputSpec g_kDepthOutputs[]{ { "DepthSensorDistance", "float", {}, {} },
                                        { "DepthSensorImager", "float", {}, {} },
                                        { "DepthSensorPointCloudPosition", "float3", {}, {} },
                                        { "DepthSensorPointCloudColor", "color4f", {}, {} } };
constexpr auto g_kDepthVariables = concatenate(g_kCameraOutputs, g_kDepthOutputs);
constexpr std::string_view g_kCameraDefaults[]{ "LdrColor" };
constexpr std::string_view g_kDepthDefaults[]{ "DepthSensorDistance", "DepthSensorImager",
                                               "DepthSensorPointCloudPosition", "DepthSensorPointCloudColor" };
// Required renderer inputs precede the depth outputs, independently of their prim names.
constexpr std::initializer_list<RenderVarRequirement> g_kDepthInputs{ { "Camera3dPositionSD", "float3" },
                                                                      { "DistanceToImagePlaneSD", "float" },
                                                                      { "LdrColor", "color4f" } };
constexpr std::string_view g_kLidarBaseChannels[]{ "Coordinates", "Counts",    "Intensity",  "TimeOffsetNs",
                                                   "Flags",       "ChannelId", "MaterialId", "EchoId" };
constexpr std::string_view g_kLidarCoreChannels[]{ "EmitterId", "TickId",   "HitNormal",
                                                   "Velocity",  "ObjectId", "TickState" };
constexpr auto g_kLidarChannels = concatenate(g_kLidarBaseChannels, g_kLidarCoreChannels);
constexpr std::string_view g_kLidarDefaults[]{ "Coordinates", "Intensity", "Counts", "Flags", "TimeOffsetNs" };
constexpr OutputSpec g_kLidarCoreOutputs[]{ { "PointCloud", "float3", g_kLidarChannels, g_kLidarDefaults } };
constexpr OutputSpec g_kLidarBaseOutputs[]{ { "PointCloud", "float3", g_kLidarBaseChannels, g_kLidarDefaults } };
constexpr std::string_view g_kLidarWpmChannels[]{ "Coordinates",  "Counts", "Intensity",
                                                  "TimeOffsetNs", "Flags",  "ChannelId",
                                                  "MaterialId",   "EchoId", "FiringPatternIndex" };
constexpr OutputSpec g_kLidarWpmOutputs[]{ { "PointCloud", "float3", g_kLidarWpmChannels, g_kLidarDefaults } };
constexpr std::string_view g_kPointCloudDefaults[]{ "PointCloud" };
constexpr std::string_view g_kRadarDefaults[]{ "Coordinates", "Counts", "Flags", "RCS", "RadialVelocityMs" };
constexpr std::string_view g_kRadarExtraChannels[]{ "TimeOffsetNs" };
constexpr auto g_kRadarChannels = concatenate(g_kRadarDefaults, g_kRadarExtraChannels);
constexpr OutputSpec g_kRadarOutputs[]{ { "PointCloud", "float3", g_kRadarChannels, g_kRadarDefaults } };
constexpr std::string_view g_kAcousticChannels[]{ "TransmitterIds", "ReceiverIds",  "ChannelIds",
                                                  "Amplitudes",     "TimeOffsetNs", "Flags" };
constexpr OutputSpec g_kAcousticOutputs[]{ { "SignalWays", "float", g_kAcousticChannels, {} } };
constexpr std::string_view g_kAcousticDefaults[]{ "SignalWays" };

} // namespace

std::vector<details::Output> details::cameraOutputs(const std::optional<std::vector<std::string>>& outputs,
                                                    const OutputChannels& outputChannels)
{
    return selectOutputs(g_kCameraOutputs, g_kCameraDefaults, outputs, outputChannels);
}

LidarSensor::LidarSensor(std::shared_ptr<interfaces::IContext> context,
                         const interfaces::Paths& paths,
                         const std::vector<std::string>& productPaths)
    : RenderedSensor(std::move(context), paths, "OmniLidar", productPaths)
{
}

LidarSensor LidarSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                const interfaces::Paths& paths,
                                const std::vector<std::string>& productPaths,
                                const std::string& modelSchema,
                                const std::optional<std::vector<std::string>>& outputs,
                                const OutputChannels& outputChannels,
                                const std::optional<std::string>& provider,
                                std::optional<uint32_t> host,
                                std::optional<bool> enabled,
                                std::optional<interfaces::RationalRate> frameRate)
{
    Catalog<OutputSpec> available = g_kLidarBaseOutputs;
    if (modelSchema == "OmniSensorGenericLidarCoreAPI")
    {
        available = g_kLidarCoreOutputs;
    }
    else if (modelSchema == "OmniSensorGenericLidarWpmAPI")
    {
        available = g_kLidarWpmOutputs;
    }
    const auto selected = selectOutputs(available, g_kPointCloudDefaults, outputs, outputChannels);
    return details::defineSensor<LidarSensor>(
        context, paths, "OmniLidar", modelSchema, productPaths, selected, provider, host, enabled, frameRate);
}

RadarSensor::RadarSensor(std::shared_ptr<interfaces::IContext> context,
                         const interfaces::Paths& paths,
                         const std::vector<std::string>& productPaths)
    : RenderedSensor(std::move(context), paths, "OmniRadar", productPaths)
{
}

RadarSensor RadarSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                const interfaces::Paths& paths,
                                const std::vector<std::string>& productPaths,
                                const std::string& modelSchema,
                                const std::optional<std::vector<std::string>>& outputs,
                                const OutputChannels& outputChannels,
                                const std::optional<std::string>& provider,
                                std::optional<uint32_t> host,
                                std::optional<bool> enabled,
                                std::optional<interfaces::RationalRate> frameRate)
{
    const auto selected = selectOutputs(g_kRadarOutputs, g_kPointCloudDefaults, outputs, outputChannels);
    return details::defineSensor<RadarSensor>(
        context, paths, "OmniRadar", modelSchema, productPaths, selected, provider, host, enabled, frameRate);
}

AcousticSensor::AcousticSensor(std::shared_ptr<interfaces::IContext> context,
                               const interfaces::Paths& paths,
                               const std::vector<std::string>& productPaths)
    : RenderedSensor(std::move(context), paths, "OmniAcoustic", productPaths)
{
}

AcousticSensor AcousticSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                      const interfaces::Paths& paths,
                                      const std::vector<std::string>& productPaths,
                                      const std::string& modelSchema,
                                      const std::optional<std::vector<std::string>>& outputs,
                                      const OutputChannels& outputChannels,
                                      const std::optional<std::string>& provider,
                                      std::optional<uint32_t> host,
                                      std::optional<bool> enabled,
                                      std::optional<interfaces::RationalRate> frameRate)
{
    const auto selected = selectOutputs(g_kAcousticOutputs, g_kAcousticDefaults, outputs, outputChannels);
    // AcousticSensor requires the complete channel set, but permits a different channel order.
    if (selected.front().channels.size() != std::size(g_kAcousticChannels))
    {
        throw std::invalid_argument("SignalWays requires its complete channel set of " +
                                    std::to_string(std::size(g_kAcousticChannels)) + " channels, got " +
                                    std::to_string(selected.front().channels.size()));
    }
    return details::defineSensor<AcousticSensor>(
        context, paths, "OmniAcoustic", modelSchema, productPaths, selected, provider, host, enabled, frameRate);
}

CameraSensor::CameraSensor(std::shared_ptr<interfaces::IContext> context,
                           const interfaces::Paths& paths,
                           const std::vector<std::string>& productPaths)
    : RenderedSensor(std::move(context), paths, "Camera", productPaths)
{
}

CameraSensor CameraSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                  const interfaces::Paths& paths,
                                  const std::vector<std::string>& productPaths,
                                  const std::string& modelSchema,
                                  const std::optional<std::vector<std::string>>& outputs,
                                  const OutputChannels& outputChannels,
                                  const std::optional<std::string>& provider,
                                  std::optional<uint32_t> host,
                                  std::optional<bool> enabled,
                                  std::optional<interfaces::RationalRate> frameRate)
{
    return details::defineSensor<CameraSensor>(context, paths, "Camera", modelSchema, productPaths,
                                               details::cameraOutputs(outputs, outputChannels), provider, host, enabled,
                                               frameRate);
}

DepthCameraSensor::DepthCameraSensor(std::shared_ptr<interfaces::IContext> context,
                                     const interfaces::Paths& paths,
                                     const std::vector<std::string>& productPaths)
    : RenderedSensor(
          std::move(context), paths, "Camera", productPaths, { "OmniSensorGenericDepthSensorSingleViewAPI" }, g_kDepthInputs)
{
}

DepthCameraSensor DepthCameraSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths,
                                            const std::vector<std::string>& productPaths,
                                            const std::string& modelSchema,
                                            const std::optional<std::vector<std::string>>& outputs,
                                            const OutputChannels& outputChannels,
                                            const std::optional<std::string>& provider,
                                            std::optional<uint32_t> host,
                                            std::optional<bool> enabled,
                                            std::optional<interfaces::RationalRate> frameRate)
{
    auto selected = selectOutputs(g_kDepthVariables, g_kDepthDefaults, outputs, outputChannels);
    // Required inputs appear once, before the requested outputs, in the renderer's dependency order.
    std::vector<details::Output> variables;
    variables.reserve(std::size(g_kDepthInputs) + selected.size());
    for (const auto& input : g_kDepthInputs)
    {
        variables.push_back({ std::string(input.sourceName), std::string(input.dataType), {} });
    }
    for (auto& output : selected)
    {
        if (std::none_of(variables.begin(), variables.end(),
                         [&](const auto& input) { return input.sourceName == output.sourceName; }))
        {
            variables.push_back(std::move(output));
        }
    }
    return details::defineSensor<DepthCameraSensor>(
        context, paths, "Camera", modelSchema, productPaths, variables, provider, host, enabled, frameRate);
}

} // namespace rendered
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
