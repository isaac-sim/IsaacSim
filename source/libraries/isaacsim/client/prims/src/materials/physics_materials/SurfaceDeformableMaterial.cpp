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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/SurfaceDeformableMaterial.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <tuple>
#include <utility>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace materials
{
namespace physics_materials
{

SurfaceDeformableMaterial::SurfaceDeformableMaterial(std::shared_ptr<interfaces::IContext> context,
                                                     const interfaces::Paths& paths)
    : DeformableMaterial(std::move(context), paths, /*surface=*/true)
{
}

SurfaceDeformableMaterial SurfaceDeformableMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                                            const interfaces::Paths& paths,
                                                            const std::optional<array::Array>& staticFrictions,
                                                            const std::optional<array::Array>& dynamicFrictions,
                                                            const std::optional<array::Array>& youngsModuli,
                                                            const std::optional<array::Array>& poissonsRatios,
                                                            const std::optional<array::Array>& densities)
{
    SurfaceDeformableMaterial materials(context, _defineDeformableMaterials(context, paths, /*surface=*/true));
    materials._initialize(staticFrictions, dynamicFrictions, youngsModuli, poissonsRatios, densities);
    return materials;
}

void SurfaceDeformableMaterial::setSurfaceThicknesses(const array::Array& thicknesses,
                                                      const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("omniphysics:surfaceThickness", thicknesses, indices);
}

array::Array SurfaceDeformableMaterial::getSurfaceThicknesses(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("omniphysics:surfaceThickness", indices));
}

void SurfaceDeformableMaterial::setSurfaceStiffnesses(const std::optional<array::Array>& stretchStiffnesses,
                                                      const std::optional<array::Array>& shearStiffnesses,
                                                      const std::optional<array::Array>& bendStiffnesses,
                                                      const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { stretchStiffnesses.has_value(), shearStiffnesses.has_value(), bendStiffnesses.has_value() },
        "'stretch_stiffnesses', 'shear_stiffnesses' and 'bend_stiffnesses'");
    if (stretchStiffnesses.has_value())
    {
        this->setAttributeValues("omniphysics:surfaceStretchStiffness", *stretchStiffnesses, indices);
    }
    if (shearStiffnesses.has_value())
    {
        this->setAttributeValues("omniphysics:surfaceShearStiffness", *shearStiffnesses, indices);
    }
    if (bendStiffnesses.has_value())
    {
        this->setAttributeValues("omniphysics:surfaceBendStiffness", *bendStiffnesses, indices);
    }
}

std::tuple<array::Array, array::Array, array::Array> SurfaceDeformableMaterial::getSurfaceStiffnesses(
    const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("omniphysics:surfaceStretchStiffness", indices)),
             std::get<array::Array>(this->getAttributeValues("omniphysics:surfaceShearStiffness", indices)),
             std::get<array::Array>(this->getAttributeValues("omniphysics:surfaceBendStiffness", indices)) };
}

array::Array SurfaceDeformableMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                                  const interfaces::Paths& paths)
{
    return _areOfType(Prim(context, paths), /*surface=*/true);
}

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
