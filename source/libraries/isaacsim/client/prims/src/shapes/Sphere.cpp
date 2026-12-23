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

#include "ShapeExtents.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/shapes/Shape.hpp>
#include <isaacsim/client/prims/shapes/Sphere.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <utility>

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

Sphere::Sphere(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Shape(std::move(context), paths, /*typeName=*/"Sphere")
{
}

Sphere Sphere::define(const std::shared_ptr<interfaces::IContext>& context,
                      const interfaces::Paths& paths,
                      const std::optional<array::Array>& radii,
                      const std::optional<ColorType>& colors)
{
    Sphere spheres(context, _definePrims(context, paths, "Sphere"));
    spheres.resetXformOpProperties();
    if (colors.has_value())
    {
        spheres.setDisplayColors(*colors);
    }
    if (radii.has_value())
    {
        spheres.setRadii(*radii);
    }
    return spheres;
}

void Sphere::setRadii(const array::Array& radii, const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eSphere, indices,
                          GeometryEdit{ "radius", radii, _resolveIndexedQuery(indices) });
}

array::Array Sphere::getRadii(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("radius", indices));
}

void Sphere::updateExtents(const std::optional<array::Array>& indices) const
{
    details::writeExtents(*this, *m_dataInterface, ExtentGeometry::eSphere, indices);
}

array::Array Sphere::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    return Prim(context, paths).isA("Sphere");
}

} // namespace shapes
} // namespace prims
} // namespace client
} // namespace isaacsim
