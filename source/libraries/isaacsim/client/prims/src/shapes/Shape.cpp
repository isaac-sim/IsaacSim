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

#include "../details/GeometryWrites.hpp"
#include "ShapeExtents.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/shapes/Shape.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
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
namespace shapes
{

Shape::Shape(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, const std::string& typeName)
    : Xform(std::move(context), paths, typeName)
{
}

void Shape::setDisplayColors(const ColorType& colors, const std::optional<array::Array>& indices) const
{
    this->_setDisplayColors(colors, indices);
}

std::vector<std::string> Shape::_getAxes(const std::optional<array::Array>& indices) const
{
    return std::get<std::vector<std::string>>(this->getAttributeValues("axis", indices));
}

array::Array Shape::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Gprim");
}

namespace details
{

namespace
{

// Geometry attributes are one value per selected prim or one value broadcast to every selected prim.
template <typename Value>
void expandRows(std::vector<Value>& values, std::size_t count, const std::string& attribute)
{
    if (values.size() == 1)
    {
        values.resize(count, values.front());
    }
    else if (values.size() != count)
    {
        throw std::invalid_argument("Expected one value or " + std::to_string(count) + " values for '" + attribute +
                                    "', got " + std::to_string(values.size()));
    }
}

void appendExtents(std::vector<float>& extents, const std::array<float, 3>& halfExtent)
{
    extents.insert(
        extents.end(), { -halfExtent[0], -halfExtent[1], -halfExtent[2], halfExtent[0], halfExtent[1], halfExtent[2] });
}

std::array<float, 3> planeHalfExtents(float halfWidth, float halfLength, const std::string& axis)
{
    if (axis == "X")
    {
        return { 0.0f, halfLength, halfWidth };
    }
    if (axis == "Y")
    {
        return { halfWidth, 0.0f, halfLength };
    }
    return { halfWidth, halfLength, 0.0f };
}

} // namespace

void writeExtents(const Shape& shape,
                  interfaces::IData& data,
                  ExtentGeometry geometry,
                  const std::optional<array::Array>& indices,
                  const std::optional<GeometryEdit>& edit)
{
    const std::size_t rows = indices ? indices->size() : shape.size();
    if (rows == 0)
    {
        return;
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "Shape.writeExtents");

    const auto numeric = [&](const std::string& attribute)
    {
        const auto value = edit && edit->attribute == attribute ?
                               std::get<array::Array>(edit->values) :
                               std::get<array::Array>(shape.getAttributeValues(attribute, indices));
        auto values = value.flatten().get<std::vector<double>>();
        expandRows(values, rows, attribute);
        return values;
    };

    std::vector<float> extents;
    extents.reserve(6 * rows);
    if (geometry == ExtentGeometry::eCube || geometry == ExtentGeometry::eSphere)
    {
        const bool cube = geometry == ExtentGeometry::eCube;
        const double scale = cube ? 0.5 : 1.0;
        for (const double value : numeric(cube ? "size" : "radius"))
        {
            const float halfWidth = static_cast<float>(value * scale);
            appendExtents(extents, { halfWidth, halfWidth, halfWidth });
        }
    }
    else
    {
        auto axes = edit && edit->attribute == "axis" ?
                        std::get<std::vector<std::string>>(edit->values) :
                        std::get<std::vector<std::string>>(shape.getAttributeValues("axis", indices));
        expandRows(axes, rows, "axis");
        const bool plane = geometry == ExtentGeometry::ePlane;
        const auto widths = numeric(plane ? "width" : "radius");
        const auto lengths = numeric(plane ? "length" : "height");
        for (std::size_t row = 0; row < rows; ++row)
        {
            if (plane)
            {
                appendExtents(extents, planeHalfExtents(static_cast<float>(widths[row] / 2.0),
                                                        static_cast<float>(lengths[row] / 2.0), axes[row]));
            }
            else
            {
                const auto radius = static_cast<float>(widths[row]);
                std::array<float, 3> halfExtent{ radius, radius, radius };
                const std::size_t axis = axes[row] == "X" ? 0 : (axes[row] == "Y" ? 1 : 2);
                const double cap = geometry == ExtentGeometry::eCapsule ? widths[row] : 0.0;
                halfExtent[axis] = static_cast<float>(lengths[row] / 2.0 + cap);
                appendExtents(extents, halfExtent);
            }
        }
    }

    auto bounds = array::Array(extents).reshape({ rows, 2, 3 });
    if (edit)
    {
        const auto values = std::visit([](const auto& value) { return interfaces::Values(value); }, edit->values);
        prims::details::writeGeometry(
            data, { { edit->paths, edit->attribute, values }, { edit->paths, "extent", interfaces::Values(bounds) } },
            [&]
            {
                shape.setAttributeValues(edit->attribute, edit->values, indices);
                shape.setAttributeValues("extent", bounds, indices);
            });
        return;
    }
    shape.setAttributeValues("extent", bounds, indices);
}

} // namespace details
} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
