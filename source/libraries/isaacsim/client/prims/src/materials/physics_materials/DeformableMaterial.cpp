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
#include "../MaterialUtils.hpp"

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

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

DeformableMaterial::DeformableMaterial(std::shared_ptr<interfaces::IContext> context,
                                       const interfaces::Paths& paths,
                                       bool surface)
    : PhysicsMaterial(std::move(context), paths)
{
    details::requireTypes(m_paths, _areOfType(*this, surface).flatten().get<std::vector<bool>>(),
                          surface ? "surface deformable material" : "volume deformable material");
}

array::Array DeformableMaterial::_areOfType(const Prim& prims, std::optional<bool> surface)
{
    const array::Array result = prims.isA("Material") && prims.hasApi("OmniPhysicsDeformableMaterialAPI");
    if (!surface.has_value())
    {
        return result;
    }
    const array::Array areSurface = prims.hasApi("OmniPhysicsSurfaceDeformableMaterialAPI");
    return result && (*surface ? areSurface : !areSurface);
}

std::vector<std::string> DeformableMaterial::_defineDeformableMaterials(
    const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths, bool surface)
{
    std::vector<std::string> definedPaths = _definePrims(context, paths, "Material");
    details::removeOnFailure(
        context, definedPaths, [&]() { _authorDeformableMaterials(context, definedPaths, surface); });
    return definedPaths;
}

void DeformableMaterial::_authorDeformableMaterials(const std::shared_ptr<interfaces::IContext>& context,
                                                    const std::vector<std::string>& definedPaths,
                                                    bool surface)
{
    const Prim materials(context, definedPaths, /*resolvePaths=*/false);
    materials.applyApi("OmniPhysicsDeformableMaterialAPI");
    if (surface)
    {
        materials.applyApi("OmniPhysicsSurfaceDeformableMaterialAPI");
    }
    // Author the same defaults as the physics parser, since the schema fallback values differ from them.
    const auto [metersPerUnit, kilogramsPerUnit] = stage::Stage(context).getUnits();
    materials.setAttributeValues("omniphysics:density", array::Array(-1.0f));
    materials.setAttributeValues("omniphysics:staticFriction", array::Array(0.5f));
    materials.setAttributeValues("omniphysics:dynamicFriction", array::Array(0.25f));
    materials.setAttributeValues(
        "omniphysics:youngsModulus", array::Array(static_cast<float>(5.0e5f * metersPerUnit / kilogramsPerUnit)));
    materials.setAttributeValues("omniphysics:poissonsRatio", array::Array(0.45f));
    if (surface)
    {
        materials.setAttributeValues(
            "omniphysics:surfaceThickness", array::Array(static_cast<float>(0.001f / metersPerUnit)));
        materials.setAttributeValues("omniphysics:surfaceStretchStiffness", array::Array(0.0f));
        materials.setAttributeValues("omniphysics:surfaceShearStiffness", array::Array(0.0f));
        materials.setAttributeValues("omniphysics:surfaceBendStiffness", array::Array(0.0f));
    }
}

void DeformableMaterial::_initialize(const std::optional<array::Array>& staticFrictions,
                                     const std::optional<array::Array>& dynamicFrictions,
                                     const std::optional<array::Array>& youngsModuli,
                                     const std::optional<array::Array>& poissonsRatios,
                                     const std::optional<array::Array>& densities) const
{
    details::removeOnFailure(m_context, m_paths,
                             [&]()
                             {
                                 if (staticFrictions.has_value() || dynamicFrictions.has_value())
                                 {
                                     this->setFrictionCoefficients(staticFrictions, dynamicFrictions);
                                 }
                                 if (youngsModuli.has_value())
                                 {
                                     this->setYoungsModuli(*youngsModuli);
                                 }
                                 if (poissonsRatios.has_value())
                                 {
                                     this->setPoissonsRatios(*poissonsRatios);
                                 }
                                 if (densities.has_value())
                                 {
                                     this->setDensities(*densities);
                                 }
                             });
}

void DeformableMaterial::setFrictionCoefficients(const std::optional<array::Array>& staticFrictions,
                                                 const std::optional<array::Array>& dynamicFrictions,
                                                 const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { staticFrictions.has_value(), dynamicFrictions.has_value() }, "'static_frictions' and 'dynamic_frictions'");
    if (staticFrictions.has_value())
    {
        this->setAttributeValues("omniphysics:staticFriction", *staticFrictions, indices);
    }
    if (dynamicFrictions.has_value())
    {
        this->setAttributeValues("omniphysics:dynamicFriction", *dynamicFrictions, indices);
    }
}

std::tuple<array::Array, array::Array> DeformableMaterial::getFrictionCoefficients(
    const std::optional<array::Array>& indices) const
{
    return { std::get<array::Array>(this->getAttributeValues("omniphysics:staticFriction", indices)),
             std::get<array::Array>(this->getAttributeValues("omniphysics:dynamicFriction", indices)) };
}

void DeformableMaterial::setYoungsModuli(const array::Array& youngsModuli, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("omniphysics:youngsModulus", youngsModuli, indices);
}

array::Array DeformableMaterial::getYoungsModuli(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("omniphysics:youngsModulus", indices));
}

void DeformableMaterial::setPoissonsRatios(const array::Array& poissonsRatios,
                                           const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("omniphysics:poissonsRatio", poissonsRatios, indices);
}

array::Array DeformableMaterial::getPoissonsRatios(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("omniphysics:poissonsRatio", indices));
}

void DeformableMaterial::setDensities(const array::Array& densities, const std::optional<array::Array>& indices) const
{
    this->setAttributeValues("omniphysics:density", densities, indices);
}

array::Array DeformableMaterial::getDensities(const std::optional<array::Array>& indices) const
{
    return std::get<array::Array>(this->getAttributeValues("omniphysics:density", indices));
}

array::Array DeformableMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                           const interfaces::Paths& paths)
{
    return _areOfType(Prim(context, paths), std::nullopt);
}

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
