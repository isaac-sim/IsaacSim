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
#include <isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/RigidBodyMaterial.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <array>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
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
namespace materials
{
namespace physics_materials
{

namespace
{

constexpr std::array<std::string_view, 4> g_kCombineModes{ "average", "max", "min", "multiply" };

void validateCombineModes(const std::vector<std::string>& modes, const std::string& argumentName)
{
    for (const std::string& mode : modes)
    {
        if (std::find(g_kCombineModes.begin(), g_kCombineModes.end(), mode) == g_kCombineModes.end())
        {
            throw std::invalid_argument("Invalid combine mode in '" + argumentName + "': '" + mode +
                                        "'. Supported modes: 'average', 'max', 'min' and 'multiply'");
        }
    }
}

// Applies an API schema to the selected materials that do not have it yet, so that reads do not author it again.
void ensureApi(const RigidBodyMaterial& materials, const std::string& schema, const std::optional<array::Array>& indices)
{
    if (!array::all(materials.hasApi(schema, std::nullopt, indices)).item<bool>())
    {
        materials.applyApi(schema, std::nullopt, indices);
    }
}

} // namespace

RigidBodyMaterial::RigidBodyMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : PhysicsMaterial(std::move(context), paths)
{
}

RigidBodyMaterial RigidBodyMaterial::define(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths,
                                            const std::optional<array::Array>& staticFrictions,
                                            const std::optional<array::Array>& dynamicFrictions,
                                            const std::optional<array::Array>& restitutions,
                                            const std::optional<array::Array>& densities)
{
    RigidBodyMaterial materials(context, _definePrims(context, paths, "Material"));
    details::removeOnFailure(context, materials.paths(),
                             [&]()
                             {
                                 materials.applyApi("PhysicsMaterialAPI");
                                 materials.applyApi("PhysxMaterialAPI");
                                 // Initialize instance from arguments.
                                 if (staticFrictions.has_value() || dynamicFrictions.has_value())
                                 {
                                     materials.setFrictionCoefficients(staticFrictions, dynamicFrictions);
                                 }
                                 if (restitutions.has_value())
                                 {
                                     materials.setRestitutionCoefficients(*restitutions);
                                 }
                                 if (densities.has_value())
                                 {
                                     materials.setDensities(*densities);
                                 }
                             });
    return materials;
}

void RigidBodyMaterial::setFrictionCoefficients(const std::optional<array::Array>& staticFrictions,
                                                const std::optional<array::Array>& dynamicFrictions,
                                                const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { staticFrictions.has_value(), dynamicFrictions.has_value() }, "'static_frictions' and 'dynamic_frictions'");
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    if (staticFrictions.has_value())
    {
        this->setAttributeValues("physics:staticFriction", *staticFrictions, indices);
    }
    if (dynamicFrictions.has_value())
    {
        this->setAttributeValues("physics:dynamicFriction", *dynamicFrictions, indices);
    }
}

std::tuple<array::Array, array::Array> RigidBodyMaterial::getFrictionCoefficients(
    const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    return { std::get<array::Array>(this->getAttributeValues("physics:staticFriction", indices)),
             std::get<array::Array>(this->getAttributeValues("physics:dynamicFriction", indices)) };
}

void RigidBodyMaterial::setRestitutionCoefficients(const array::Array& restitutions,
                                                   const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    this->setAttributeValues("physics:restitution", restitutions, indices);
}

array::Array RigidBodyMaterial::getRestitutionCoefficients(const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    return std::get<array::Array>(this->getAttributeValues("physics:restitution", indices));
}

void RigidBodyMaterial::setDensities(const array::Array& densities, const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    this->setAttributeValues("physics:density", densities, indices);
}

array::Array RigidBodyMaterial::getDensities(const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysicsMaterialAPI", indices);
    return std::get<array::Array>(this->getAttributeValues("physics:density", indices));
}

void RigidBodyMaterial::setCombineModes(
    const std::optional<std::variant<std::string, std::vector<std::string>>>& frictions,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& restitutions,
    const std::optional<std::variant<std::string, std::vector<std::string>>>& dampings,
    const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ frictions.has_value(), restitutions.has_value(), dampings.has_value() },
                               "'frictions', 'restitutions' and 'dampings'");
    // Validate the modes and their counts before modifying any prim.
    std::vector<std::pair<std::string, std::vector<std::string>>> attributes;
    for (const auto& [attribute, argumentName, modes] :
         { std::make_tuple("physxMaterial:frictionCombineMode", "frictions", &frictions),
           std::make_tuple("physxMaterial:restitutionCombineMode", "restitutions", &restitutions),
           std::make_tuple("physxMaterial:dampingCombineMode", "dampings", &dampings) })
    {
        if (modes->has_value())
        {
            std::vector<std::string> values = _resolveStringList(**modes, indices, argumentName);
            validateCombineModes(values, argumentName);
            attributes.emplace_back(attribute, std::move(values));
        }
    }
    ensureApi(*this, "PhysxMaterialAPI", indices);
    for (const auto& [attribute, values] : attributes)
    {
        this->setAttributeValues(attribute, values, indices);
    }
}

std::tuple<std::vector<std::string>, std::vector<std::string>, std::vector<std::string>> RigidBodyMaterial::getCombineModes(
    const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysxMaterialAPI", indices);
    return { std::get<std::vector<std::string>>(this->getAttributeValues("physxMaterial:frictionCombineMode", indices)),
             std::get<std::vector<std::string>>(this->getAttributeValues("physxMaterial:restitutionCombineMode", indices)),
             std::get<std::vector<std::string>>(this->getAttributeValues("physxMaterial:dampingCombineMode", indices)) };
}

void RigidBodyMaterial::setEnabledCompliantContacts(const array::Array& enabled,
                                                    const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysxMaterialAPI", indices);
    this->setAttributeValues("physxMaterial:compliantContactAccelerationSpring", enabled, indices);
}

array::Array RigidBodyMaterial::getEnabledCompliantContacts(const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysxMaterialAPI", indices);
    return std::get<array::Array>(this->getAttributeValues("physxMaterial:compliantContactAccelerationSpring", indices));
}

void RigidBodyMaterial::setCompliantContactGains(const std::optional<array::Array>& stiffnesses,
                                                 const std::optional<array::Array>& dampings,
                                                 const std::optional<array::Array>& indices) const
{
    prims::details::requireAny({ stiffnesses.has_value(), dampings.has_value() }, "'stiffnesses' and 'dampings'");
    ensureApi(*this, "PhysxMaterialAPI", indices);
    if (stiffnesses.has_value())
    {
        this->setAttributeValues("physxMaterial:compliantContactStiffness", *stiffnesses, indices);
    }
    if (dampings.has_value())
    {
        this->setAttributeValues("physxMaterial:compliantContactDamping", *dampings, indices);
    }
}

std::tuple<array::Array, array::Array> RigidBodyMaterial::getCompliantContactGains(
    const std::optional<array::Array>& indices) const
{
    ensureApi(*this, "PhysxMaterialAPI", indices);
    return { std::get<array::Array>(this->getAttributeValues("physxMaterial:compliantContactStiffness", indices)),
             std::get<array::Array>(this->getAttributeValues("physxMaterial:compliantContactDamping", indices)) };
}

array::Array RigidBodyMaterial::areOfType(const std::shared_ptr<interfaces::IContext>& context,
                                          const interfaces::Paths& paths)
{
    const Prim prims(context, paths);
    return prims.isA("Material") && (prims.hasApi("PhysicsMaterialAPI") || prims.hasApi("PhysxMaterialAPI"));
}

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
