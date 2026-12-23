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

#include "../details/Arguments.hpp"
#include "ShapeExtents.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/shapes/Cone.hpp>
#include <isaacsim/client/prims/shapes/Shape.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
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

using details::ExtentGeometry;
using details::GeometryEdit;

Cone::Cone(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Shape(std::move(context), paths, /*typeName=*/"Cone")
{
}

Cone Cone::define(const std::shared_ptr<interfaces::IContext>& context,
                  const interfaces::Paths& paths,
                  const std::optional<array::Array>& radii,
                  const std::optional<array::Array>& heights,
                  const std::optional<std::variant<std::string, std::vector<std::string>>>& axes,
                  const std::optional<ColorType>& colors)
{
    Cone cones(context, _definePrims(context, paths, "Cone"));
    cones.resetXformOpProperties();
    if (colors.has_value())
    {
        cones.setDisplayColors(*colors);
    }
    if (radii.has_value())
    {
        cones.setRadii(*radii);
    }
    if (heights.has_value())
    {
        cones.setHeights(*heights);
    }
    if (axes.has_value())
    {
        cones.setAxes(*axes);
    }
    return cones;
}

void Cone::setRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eConeOrCylinder, indices,
                          GeometryEdit{ "radius", radii, _resolveIndexedQuery(indices) });
}

array::Array Cone::getRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("radius", indices));
}

void Cone::setHeights(const array::Array& heights, const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eConeOrCylinder, indices,
                          GeometryEdit{ "height", heights, _resolveIndexedQuery(indices) });
}

array::Array Cone::getHeights(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("height", indices));
}

void Cone::setAxes(const std::variant<std::string, std::vector<std::string>>& axes,
                   const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eConeOrCylinder, indices,
                          GeometryEdit{ "axis", prims::details::normalizeAxes(axes), _resolveIndexedQuery(indices) });
}

std::vector<std::string> Cone::getAxes(const std::optional<array::Array>& indices) const
{
    return this->_getAxes(indices);
}

void Cone::updateExtents(const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eConeOrCylinder, indices);
}

array::Array Cone::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Cone");
}

} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
