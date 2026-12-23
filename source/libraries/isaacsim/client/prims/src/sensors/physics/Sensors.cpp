// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "../SensorAuthoring.hpp"
#include "../SensorOutputs.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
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
namespace physics
{

namespace
{

// Attribute access requires owning strings; initialize them once, not on each call.
const std::array<std::string, 3> g_kFilterAttributes{ "linearAccelerationFilterWidth", "angularVelocityFilterWidth",
                                                      "orientationFilterWidth" };

array::Array finiteRows(const array::Array& values, int64_t count, int64_t width, const std::string& argumentName)
{
    auto rows = values.broadcastTo({ count, width });
    for (const auto value : rows.flatten().get<std::vector<double>>())
    {
        if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
        {
            throw std::invalid_argument("Invalid value " + std::to_string(value) + " in '" + argumentName +
                                        "': expected finite values representable as 32-bit floats");
        }
    }
    return rows;
}

void validateRanges(const std::vector<float>& values, const std::string& argumentName)
{
    for (size_t i = 0; i < values.size(); i += 2)
    {
        if (values[i] < 0 || values[i + 1] < values[i])
        {
            throw std::invalid_argument("Invalid minimum/maximum pair (" + std::to_string(values[i]) + ", " +
                                        std::to_string(values[i + 1]) + ") in '" + argumentName +
                                        "': pairs must be ordered and nonnegative");
        }
    }
}

std::vector<sensors::details::Output> selectPhysicsOutputs(const std::string& modelSchema,
                                                           const std::optional<std::vector<std::string>>& outputs,
                                                           const OutputChannels& channels)
{
    using sensors::details::OutputSpec;
    using sensors::details::selectOutputs;
    static constexpr std::string_view s_kContactChannels[]{ ContactSensor::s_kPositionChannel,
                                                            ContactSensor::s_kNormalChannel,
                                                            ContactSensor::s_kImpulseChannel };
    static constexpr OutputSpec s_kContactOutputs[]{ { ContactSensor::s_kForceMagnitude, "float", {}, {} },
                                                     { ContactSensor::s_kInContact, "bool", {}, {} },
                                                     { ContactSensor::s_kContacts, "float3", s_kContactChannels, {} } };
    static constexpr std::string_view s_kContactDefaults[]{ ContactSensor::s_kForceMagnitude,
                                                            ContactSensor::s_kInContact };
    static constexpr OutputSpec s_kImuOutputs[]{ { ImuSensor::s_kSpecificForce, "float3", {}, {} },
                                                 { ImuSensor::s_kAngularVelocity, "float3", {}, {} },
                                                 { ImuSensor::s_kOrientation, "float4", {}, {} },
                                                 { ImuSensor::s_kCoordinateAcceleration, "float3", {}, {} } };
    static constexpr std::string_view s_kImuDefaults[]{ ImuSensor::s_kSpecificForce, ImuSensor::s_kAngularVelocity,
                                                        ImuSensor::s_kOrientation };
    static constexpr OutputSpec s_kJointStateOutputs[]{ { JointStateSensor::s_kPositions, "float", {}, {} },
                                                        { JointStateSensor::s_kVelocities, "float", {}, {} },
                                                        { JointStateSensor::s_kEfforts, "float", {}, {} } };
    static constexpr std::string_view s_kJointStateDefaults[]{ JointStateSensor::s_kPositions,
                                                               JointStateSensor::s_kVelocities,
                                                               JointStateSensor::s_kEfforts };
    static constexpr std::string_view s_kRayChannels[]{ "Coordinates", "Distance",    "HitNormal",    "Flags",
                                                        "ObjectId",    "OriginWorld", "EndPointWorld" };
    static constexpr std::string_view s_kRayDefaultChannels[]{ "Coordinates", "Distance", "Flags", "HitNormal" };
    static constexpr OutputSpec s_kRayOutputs[]{ { "PointCloud", "float3", s_kRayChannels, s_kRayDefaultChannels } };
    static constexpr std::string_view s_kRayDefaults[]{ "PointCloud" };
    if (modelSchema == "IsaacContactSensorAPI")
    {
        return selectOutputs(s_kContactOutputs, s_kContactDefaults, outputs, channels);
    }
    if (modelSchema == "IsaacImuSensorAPI")
    {
        return selectOutputs(s_kImuOutputs, s_kImuDefaults, outputs, channels);
    }
    if (modelSchema == "IsaacJointStateSensorAPI")
    {
        return selectOutputs(s_kJointStateOutputs, s_kJointStateDefaults, outputs, channels);
    }
    return selectOutputs(s_kRayOutputs, s_kRayDefaults, outputs, channels);
}

/** @brief Select the outputs of a physics model, then author and wrap a sensor batch. */
template <class T>
T definePhysicsSensor(const std::shared_ptr<interfaces::IContext>& context,
                      const interfaces::Paths& paths,
                      const std::string& modelSchema,
                      const std::vector<std::string>& productPaths,
                      const std::optional<std::vector<std::string>>& outputs,
                      const OutputChannels& outputChannels,
                      const std::optional<std::string>& provider,
                      std::optional<uint32_t> host,
                      std::optional<bool> enabled,
                      std::optional<interfaces::RationalRate> frameRate)
{
    const auto selected = selectPhysicsOutputs(modelSchema, outputs, outputChannels);
    return details::defineSensor<T>(
        context, paths, modelSchema, productPaths, selected, provider, host, enabled, frameRate);
}

} // namespace

ContactSensor::ContactSensor(std::shared_ptr<interfaces::IContext> context,
                             const interfaces::Paths& paths,
                             const std::vector<std::string>& productPaths)
    : PhysicsSensor(std::move(context), paths, "IsaacContactSensorAPI", productPaths)
{
}

ContactSensor ContactSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                    const interfaces::Paths& paths,
                                    const std::vector<std::string>& productPaths,
                                    const std::optional<std::vector<std::string>>& outputs,
                                    const OutputChannels& outputChannels,
                                    const std::optional<std::string>& provider,
                                    std::optional<uint32_t> host,
                                    std::optional<bool> enabled,
                                    std::optional<interfaces::RationalRate> frameRate)
{
    return definePhysicsSensor<ContactSensor>(context, paths, "IsaacContactSensorAPI", productPaths, outputs,
                                              outputChannels, provider, host, enabled, frameRate);
}

void ContactSensor::setThresholds(const array::Array& thresholds, const std::optional<array::Array>& indices) const
{
    const auto rows =
        finiteRows(thresholds, _resolveIndexedSize(indices), 2, "thresholds").toDtype(array::Dtype::Float32());
    validateRanges(rows.flatten().get<std::vector<float>>(), "thresholds");
    createAttribute("threshold", "float2", indices);
    setAttributeValues("threshold", rows, indices);
}

array::Array ContactSensor::getThresholds(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("threshold", indices));
}

void ContactSensor::setRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    const auto rows = finiteRows(radii, _resolveIndexedSize(indices), 1, "radii").toDtype(array::Dtype::Float32());
    for (const auto value : rows.flatten().get<std::vector<float>>())
    {
        if (value < 0 && value != -1)
        {
            throw std::invalid_argument("Invalid contact radius " + std::to_string(value) +
                                        " in 'radii': expected a nonnegative value or -1");
        }
    }
    createAttribute("radius", "float", indices);
    setAttributeValues("radius", rows, indices);
}

array::Array ContactSensor::getRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(getAttributeValues("radius", indices));
}

ImuSensor::ImuSensor(std::shared_ptr<interfaces::IContext> context,
                     const interfaces::Paths& paths,
                     const std::vector<std::string>& productPaths)
    : PhysicsSensor(std::move(context), paths, "IsaacImuSensorAPI", productPaths)
{
}

ImuSensor ImuSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                            const interfaces::Paths& paths,
                            const std::vector<std::string>& productPaths,
                            const std::optional<std::vector<std::string>>& outputs,
                            const OutputChannels& outputChannels,
                            const std::optional<std::string>& provider,
                            std::optional<uint32_t> host,
                            std::optional<bool> enabled,
                            std::optional<interfaces::RationalRate> frameRate)
{
    return definePhysicsSensor<ImuSensor>(
        context, paths, "IsaacImuSensorAPI", productPaths, outputs, outputChannels, provider, host, enabled, frameRate);
}

void ImuSensor::setFilterWidths(const array::Array& filterWidths, const std::optional<array::Array>& indices) const
{
    const auto rows = finiteRows(filterWidths, _resolveIndexedSize(indices), 3, "filter_widths");
    for (const auto value : rows.flatten().get<std::vector<double>>())
    {
        if (value < 1 || value > std::numeric_limits<int32_t>::max() || std::floor(value) != value)
        {
            throw std::invalid_argument("Invalid filter width " + std::to_string(value) +
                                        " in 'filter_widths': expected positive 32-bit integer measurement counts");
        }
    }
    const auto widths = rows.toDtype(array::Dtype::Int32());
    for (size_t column = 0; column < g_kFilterAttributes.size(); ++column)
    {
        const auto position = static_cast<int64_t>(column);
        createAttribute(g_kFilterAttributes[column], "int", indices);
        setAttributeValues(
            g_kFilterAttributes[column], widths.at({ array::slice(), array::slice(position, position + 1) }), indices);
    }
}

array::Array ImuSensor::getFilterWidths(const std::optional<array::Array>& indices) const
{
    auto result = array::empty({ _resolveIndexedSize(indices), 3 }, array::Dtype::Int32());
    for (size_t column = 0; column < g_kFilterAttributes.size(); ++column)
    {
        result.set({ array::slice(), static_cast<int64_t>(column) },
                   std::get<array::Array>(getAttributeValues(g_kFilterAttributes[column], indices)).flatten());
    }
    return result;
}

JointStateSensor::JointStateSensor(std::shared_ptr<interfaces::IContext> context,
                                   const interfaces::Paths& paths,
                                   const std::vector<std::string>& productPaths)
    : PhysicsSensor(std::move(context), paths, "IsaacJointStateSensorAPI", productPaths)
{
}

JointStateSensor JointStateSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                          const interfaces::Paths& paths,
                                          const std::vector<std::string>& productPaths,
                                          const std::optional<std::vector<std::string>>& outputs,
                                          const OutputChannels& outputChannels,
                                          const std::optional<std::string>& provider,
                                          std::optional<uint32_t> host,
                                          std::optional<bool> enabled,
                                          std::optional<interfaces::RationalRate> frameRate)
{
    return definePhysicsSensor<JointStateSensor>(context, paths, "IsaacJointStateSensorAPI", productPaths, outputs,
                                                 outputChannels, provider, host, enabled, frameRate);
}

RaycastSensor::RaycastSensor(std::shared_ptr<interfaces::IContext> context,
                             const interfaces::Paths& paths,
                             const std::vector<std::string>& productPaths)
    : PhysicsSensor(std::move(context), paths, "IsaacRaycastSensorAPI", productPaths)
{
}

RaycastSensor RaycastSensor::define(const std::shared_ptr<interfaces::IContext>& context,
                                    const interfaces::Paths& paths,
                                    const std::vector<std::string>& productPaths,
                                    const std::optional<std::vector<std::string>>& outputs,
                                    const OutputChannels& outputChannels,
                                    const std::optional<std::string>& provider,
                                    std::optional<uint32_t> host,
                                    std::optional<bool> enabled,
                                    std::optional<interfaces::RationalRate> frameRate)
{
    return definePhysicsSensor<RaycastSensor>(context, paths, "IsaacRaycastSensorAPI", productPaths, outputs,
                                              outputChannels, provider, host, enabled, frameRate);
}

void RaycastSensor::setRays(const array::Array& origins,
                            const array::Array& directions,
                            const std::optional<array::Array>& timeOffsets,
                            const std::optional<array::Array>& indices) const
{
    if (origins.ndim() != 2 || origins.shape()[1] != 3 || origins.shape()[0] <= 0 ||
        origins.shape()[0] > std::numeric_limits<uint32_t>::max() || directions.ndim() != 2 ||
        directions.shape()[0] != origins.shape()[0] || directions.shape()[1] != 3)
    {
        throw std::invalid_argument("Expected 'origins' and 'directions' with matching nonempty (R, 3) shapes, got " +
                                    origins.shape().toString() + " and " + directions.shape().toString());
    }
    const auto count = origins.shape()[0];
    const auto originRows = finiteRows(origins, count, 3, "origins").toDtype(array::Dtype::Float32());
    const auto directionRows = finiteRows(directions, count, 3, "directions").toDtype(array::Dtype::Float32());
    const auto vectors = directionRows.flatten().get<std::vector<float>>();
    for (size_t i = 0; i < vectors.size(); i += 3)
    {
        if (vectors[i] == 0 && vectors[i + 1] == 0 && vectors[i + 2] == 0)
        {
            throw std::invalid_argument("Invalid ray " + std::to_string(i / 3) +
                                        " in 'directions': directions must be nonzero");
        }
    }
    auto offsets = array::Array(std::vector<float>{});
    if (timeOffsets)
    {
        if (timeOffsets->ndim() != 1 || (timeOffsets->size() != 0 && timeOffsets->size() != static_cast<size_t>(count)))
        {
            throw std::invalid_argument("Expected 'time_offsets' to be empty or of shape (" + std::to_string(count) +
                                        ",), got " + timeOffsets->shape().toString());
        }
        offsets = finiteRows(*timeOffsets, 1, static_cast<int64_t>(timeOffsets->size()), "time_offsets")
                      .flatten()
                      .toDtype(array::Dtype::Float32());
    }
    const auto sensorCount = _resolveIndexedSize(indices);
    createAttribute("rayOrigins", "float3[]", indices);
    createAttribute("rayDirections", "float3[]", indices);
    createAttribute("rayTimeOffsets", "float[]", indices);
    createAttribute("numRays", "uint", indices);
    const array::Shape rayShape{ sensorCount, count, 3 };
    setAttributeValues("rayOrigins", originRows.broadcastTo(rayShape), indices);
    setAttributeValues("rayDirections", directionRows.broadcastTo(rayShape), indices);
    setAttributeValues("rayTimeOffsets", offsets.broadcastTo({ sensorCount, offsets.size() }), indices);
    setAttributeValues("numRays", array::Array(std::vector<uint32_t>{ static_cast<uint32_t>(count) }), indices);
}

void RaycastSensor::setRanges(const array::Array& ranges, const std::optional<array::Array>& indices) const
{
    const auto rows = finiteRows(ranges, _resolveIndexedSize(indices), 2, "ranges").toDtype(array::Dtype::Float32());
    validateRanges(rows.flatten().get<std::vector<float>>(), "ranges");
    createAttribute("minRange", "float", indices);
    createAttribute("maxRange", "float", indices);
    setAttributeValues("minRange", rows.at({ array::slice(), array::slice(0, 1) }), indices);
    setAttributeValues("maxRange", rows.at({ array::slice(), array::slice(1, 2) }), indices);
}

array::Array RaycastSensor::getRanges(const std::optional<array::Array>& indices) const
{
    auto result = array::empty({ _resolveIndexedSize(indices), 2 }, array::Dtype::Float32());
    result.set({ array::slice(), 0 }, std::get<array::Array>(getAttributeValues("minRange", indices)).flatten());
    result.set({ array::slice(), 1 }, std::get<array::Array>(getAttributeValues("maxRange", indices)).flatten());
    return result;
}

void RaycastSensor::setOutputFrames(const std::variant<std::string, std::vector<std::string>>& outputFrames,
                                    const std::optional<array::Array>& indices) const
{
    const auto frames = _resolveStringList(outputFrames, indices, "output_frames");
    for (const auto& frame : frames)
    {
        if (frame != "SENSOR" && frame != "WORLD")
        {
            throw std::invalid_argument("Invalid frame '" + frame + "' in 'output_frames': expected SENSOR or WORLD");
        }
    }
    createAttribute("outputFrameOfReference", "token", indices);
    setAttributeValues("outputFrameOfReference", frames, indices);
}

std::vector<std::string> RaycastSensor::getOutputFrames(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(getAttributeValues("outputFrameOfReference", indices));
}

} // namespace physics
} // namespace sensors
} // namespace prims
} // namespace client
} // namespace isaacsim
