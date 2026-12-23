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

#include "details/Arguments.hpp"

#include <isaacsim/client/prims/Camera.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Index.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/details/TransformMath.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace prims
{

namespace
{

// USD stores focal lengths and apertures in tenths of a scene unit; the public API works in scene
// units, so values are multiplied by 10 when writing to USD and divided by 10 when reading back.
constexpr double g_kApertureScale = 10.0;
using isaacsim::common::ovstage::details::g_kPi;

/** @brief Values as a column of one row per element. */
array::Array toColumn(const std::vector<double>& values)
{
    return array::Array(values).reshape({ -1, 1 });
}

} // namespace

Camera::Camera(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Xform(std::move(context), paths, "Camera")
{
}

Camera Camera::define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    Camera cameras(context, _definePrims(context, paths, "Camera"));
    cameras.resetXformOpProperties();
    return cameras;
}

void Camera::setFocalLengths(const array::Array& focalLengths, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("focalLength", focalLengths * g_kApertureScale, indices);
}

array::Array Camera::getFocalLengths(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("focalLength", indices)) / g_kApertureScale;
}

void Camera::setFieldsOfView(const array::Array& fieldsOfView, const std::optional<array::Array>& indices) const
{
    // An empty selection writes nothing, whatever the values, as for the other setters.
    if (_resolveIndexedSize(indices) == 0)
    {
        return;
    }
    // The aperture and the focal length share a unit, so the scale to USD units cancels in the ratio and the
    // focal length is written back in USD units directly.
    const auto apertures =
        std::get<array::Array>(this->getAttributeValues("horizontalAperture", indices)).flatten().get<std::vector<double>>();
    auto angles = fieldsOfView.flatten().get<std::vector<double>>();
    if (angles.size() == 1)
    {
        angles.assign(apertures.size(), angles.front());
    }
    else if (angles.size() != apertures.size())
    {
        throw std::invalid_argument("Expected one value or one per selected camera (" + std::to_string(apertures.size()) +
                                    ") for 'fields_of_view', got " + std::to_string(angles.size()));
    }
    std::vector<double> focalLengths(apertures.size());
    for (size_t row = 0; row < apertures.size(); ++row)
    {
        if (!(angles[row] > 0.0 && angles[row] < 180.0))
        {
            throw std::invalid_argument("Expected 'fields_of_view' greater than 0 and less than 180 degrees, got " +
                                        std::to_string(angles[row]));
        }
        if (!(apertures[row] > 0.0))
        {
            throw std::invalid_argument("The horizontal aperture of every selected camera must be positive, got " +
                                        std::to_string(apertures[row] / g_kApertureScale) + " for '" +
                                        _resolveIndexedPaths(indices)[row] + "'");
        }
        focalLengths[row] = apertures[row] / (2.0 * std::tan(angles[row] * g_kPi / 360.0));
    }
    this->setAttributeValues("focalLength", toColumn(focalLengths), indices);
}

array::Array Camera::getFieldsOfView(const std::optional<array::Array>& indices) const
{
    const auto apertures =
        std::get<array::Array>(this->getAttributeValues("horizontalAperture", indices)).flatten().get<std::vector<double>>();
    const auto focalLengths =
        std::get<array::Array>(this->getAttributeValues("focalLength", indices)).flatten().get<std::vector<double>>();
    std::vector<double> angles(apertures.size());
    for (size_t row = 0; row < apertures.size(); ++row)
    {
        angles[row] = 360.0 / g_kPi * std::atan(apertures[row] / (2.0 * focalLengths[row]));
    }
    return toColumn(angles);
}

void Camera::setFocusDistances(const array::Array& focusDistances, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("focusDistance", focusDistances, indices);
}

array::Array Camera::getFocusDistances(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("focusDistance", indices));
}

void Camera::setStereoRoles(const std::variant<std::string, std::vector<std::string>>& roles,
                            const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("stereoRole", _toInputValue(roles), indices);
}

std::vector<std::string> Camera::getStereoRoles(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("stereoRole", indices));
}

void Camera::setFStops(const array::Array& fstops, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("fStop", fstops, indices);
}

array::Array Camera::getFStops(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("fStop", indices));
}

void Camera::setApertures(const std::optional<array::Array>& horizontalApertures,
                          const std::optional<array::Array>& verticalApertures,
                          const std::optional<array::Array>& indices) const
{
    details::requireAny({ horizontalApertures.has_value(), verticalApertures.has_value() },
                        "'horizontal_apertures' and 'vertical_apertures'");
    if (horizontalApertures.has_value())
    {
        this->setAttributeValues("horizontalAperture", *horizontalApertures * g_kApertureScale, indices);
    }
    if (verticalApertures.has_value())
    {
        this->setAttributeValues("verticalAperture", *verticalApertures * g_kApertureScale, indices);
    }
}

std::tuple<array::Array, array::Array> Camera::getApertures(const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("horizontalAperture", indices)) / g_kApertureScale,
             std::get<array::Array>(this->getAttributeValues("verticalAperture", indices)) / g_kApertureScale };
}

void Camera::setApertureOffsets(const std::optional<array::Array>& horizontalOffsets,
                                const std::optional<array::Array>& verticalOffsets,
                                const std::optional<array::Array>& indices) const
{
    details::requireAny(
        { horizontalOffsets.has_value(), verticalOffsets.has_value() }, "'horizontal_offsets' and 'vertical_offsets'");
    if (horizontalOffsets.has_value())
    {
        this->setAttributeValues("horizontalApertureOffset", *horizontalOffsets * g_kApertureScale, indices);
    }
    if (verticalOffsets.has_value())
    {
        this->setAttributeValues("verticalApertureOffset", *verticalOffsets * g_kApertureScale, indices);
    }
}

std::tuple<array::Array, array::Array> Camera::getApertureOffsets(const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("horizontalApertureOffset", indices)) / g_kApertureScale,
             std::get<array::Array>(this->getAttributeValues("verticalApertureOffset", indices)) / g_kApertureScale };
}

void Camera::setProjections(const std::variant<std::string, std::vector<std::string>>& projections,
                            const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("projection", _toInputValue(projections), indices);
}

std::vector<std::string> Camera::getProjections(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("projection", indices));
}

void Camera::setClippingRanges(const std::optional<array::Array>& nearDistances,
                               const std::optional<array::Array>& farDistances,
                               const std::optional<array::Array>& indices) const
{
    details::requireAny({ nearDistances.has_value(), farDistances.has_value() }, "'near_distances' and 'far_distances'");
    if (_resolveIndexedSize(indices) == 0)
    {
        return;
    }
    // The clipping range holds (near, far) per prim, so the current ranges are read and the given columns replaced.
    array::Array ranges = std::get<array::Array>(this->getAttributeValues("clippingRange", indices)).copy();
    if (nearDistances.has_value())
    {
        ranges.set({ array::slice(), array::slice(0, 1) }, *nearDistances);
    }
    if (farDistances.has_value())
    {
        ranges.set({ array::slice(), array::slice(1, 2) }, *farDistances);
    }
    this->setAttributeValues("clippingRange", ranges, indices);
}

std::tuple<array::Array, array::Array> Camera::getClippingRanges(const std::optional<array::Array>& indices) const
{
    const auto ranges =
        std::get<array::Array>(this->getAttributeValues("clippingRange", indices)).toDtype(array::Dtype::Float64());
    return { ranges.at({ array::slice(), array::slice(0, 1) }).contiguous(),
             ranges.at({ array::slice(), array::slice(1, 2) }).contiguous() };
}

void Camera::setShutterTimes(const std::optional<array::Array>& openTimes,
                             const std::optional<array::Array>& closeTimes,
                             const std::optional<array::Array>& indices) const
{
    details::requireAny({ openTimes.has_value(), closeTimes.has_value() }, "'open_times' and 'close_times'");
    if (openTimes.has_value())
    {
        this->setAttributeValues("shutter:open", *openTimes, indices);
    }
    if (closeTimes.has_value())
    {
        this->setAttributeValues("shutter:close", *closeTimes, indices);
    }
}

std::tuple<array::Array, array::Array> Camera::getShutterTimes(const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("shutter:open", indices)),
             std::get<array::Array>(this->getAttributeValues("shutter:close", indices)) };
}

void Camera::enforceSquarePixels(const array::Array& resolutions,
                                 const std::variant<std::string, std::vector<std::string>>& modes,
                                 const std::optional<array::Array>& indices) const
{
    const int64_t count = _resolveIndexedSize(indices);
    // Validate every mode before changing any aperture.
    const std::vector<std::string> modeValues = _resolveStringList(modes, indices, "modes");
    for (const std::string& mode : modeValues)
    {
        if (mode != "horizontal" && mode != "vertical")
        {
            throw std::invalid_argument("Invalid mode '" + mode + "' in 'modes'. Expected 'horizontal' or 'vertical'");
        }
    }
    if (count == 0)
    {
        return;
    }
    // Resolutions are (width, height) pairs, as render products take them.
    const auto rows = resolutions.toDtype(array::Dtype::Float64()).broadcastTo({ count, 2 });
    const auto aspectRatios =
        (rows.at({ array::slice(), 0 }) / rows.at({ array::slice(), 1 })).get<std::vector<double>>();
    auto [horizontalApertures, verticalApertures] = this->getApertures(indices);
    auto horizontal = horizontalApertures.flatten().get<std::vector<double>>();
    auto vertical = verticalApertures.flatten().get<std::vector<double>>();
    for (size_t row = 0; row < modeValues.size(); ++row)
    {
        // "horizontal" keeps the horizontal aperture and fits the vertical one, "vertical" does the reverse.
        if (modeValues[row] == "horizontal")
        {
            vertical[row] = horizontal[row] / aspectRatios[row];
        }
        else
        {
            horizontal[row] = vertical[row] * aspectRatios[row];
        }
    }
    // The columns are sized to the selected prims and written back through the same indices.
    this->setApertures(toColumn(horizontal), toColumn(vertical), indices);
}

array::Array Camera::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Camera");
}

} // namespace prims
} // namespace client
} // namespace isaacsim
