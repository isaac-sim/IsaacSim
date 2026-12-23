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
#include <isaacsim/client/prims/shapes/Plane.hpp>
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

Plane::Plane(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Shape(std::move(context), paths, /*typeName=*/"Plane")
{
}

Plane Plane::define(const std::shared_ptr<interfaces::IContext>& context,
                    const interfaces::Paths& paths,
                    const std::optional<array::Array>& widths,
                    const std::optional<array::Array>& lengths,
                    const std::optional<std::variant<std::string, std::vector<std::string>>>& axes,
                    const std::optional<ColorType>& colors)
{
    Plane planes(context, _definePrims(context, paths, "Plane"));
    planes.resetXformOpProperties();
    if (colors.has_value())
    {
        planes.setDisplayColors(*colors);
    }
    if (widths.has_value())
    {
        planes.setWidths(*widths);
    }
    if (lengths.has_value())
    {
        planes.setLengths(*lengths);
    }
    if (axes.has_value())
    {
        planes.setAxes(*axes);
    }
    return planes;
}

void Plane::setWidths(const array::Array& widths, const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::ePlane, indices,
                          GeometryEdit{ "width", widths, _resolveIndexedQuery(indices) });
}

array::Array Plane::getWidths(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("width", indices));
}

void Plane::setLengths(const array::Array& lengths, const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::ePlane, indices,
                          GeometryEdit{ "length", lengths, _resolveIndexedQuery(indices) });
}

array::Array Plane::getLengths(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("length", indices));
}

void Plane::setAxes(const std::variant<std::string, std::vector<std::string>>& axes,
                    const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::ePlane, indices,
                          GeometryEdit{ "axis", prims::details::normalizeAxes(axes), _resolveIndexedQuery(indices) });
}

std::vector<std::string> Plane::getAxes(const std::optional<array::Array>& indices) const
{
    return this->_getAxes(indices);
}

void Plane::updateExtents(const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::ePlane, indices);
}

array::Array Plane::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Plane");
}

} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
