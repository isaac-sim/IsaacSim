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

#include <isaacsim/client/prims/Prim.hpp>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/physics/ColliderBody.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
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
namespace physics
{

namespace
{

/** @brief Name of the torsional patch radius attribute selected by the @c minimum flag. */
std::string torsionalPatchRadiusAttribute(bool minimum)
{
    return minimum ? "physxCollision:minTorsionalPatchRadius" : "physxCollision:torsionalPatchRadius";
}

} // namespace

ColliderBody::ColliderBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : isaacsim::client::prims::Xform(std::move(context), paths, std::nullopt)
{
}

ColliderBody ColliderBody::apply(const std::shared_ptr<interfaces::IContext>& context,
                                 const interfaces::Paths& paths,
                                 const std::optional<std::variant<std::string, std::vector<std::string>>>& approximations)
{
    ColliderBody colliderBodies(context, paths);
    colliderBodies.applyCollisionApis();
    if (approximations.has_value())
    {
        colliderBodies.setCollisionApproximations(*approximations);
    }
    return colliderBodies;
}

void ColliderBody::applyCollisionApis(const std::optional<array::Array>& indices) const
{
    this->applyApi("PhysicsCollisionAPI", std::nullopt, indices);
    this->applyApi("PhysicsMeshCollisionAPI", std::nullopt, indices);
    this->applyApi("PhysxCollisionAPI", std::nullopt, indices);
}

void ColliderBody::removeCollisionApis(const std::optional<array::Array>& indices) const
{
    this->removeApi("PhysicsCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysicsMeshCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxConvexHullCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxConvexDecompositionCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxTriangleMeshSimplificationCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxTriangleMeshCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxSphereFillCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxSDFMeshCollisionAPI", std::nullopt, indices);
    this->removeApi("PhysxCookedDataAPI", "convexHull", indices);
    this->removeApi("PhysxCookedDataAPI", "convexDecomposition", indices);
    this->removeApi("PhysxCookedDataAPI", "triangleMesh", indices);
}

void ColliderBody::setOffsets(const std::optional<array::Array>& contactOffsets,
                              const std::optional<array::Array>& restOffsets,
                              const std::optional<array::Array>& indices) const
{
    prims::details::requireAny(
        { contactOffsets.has_value(), restOffsets.has_value() }, "'contact_offsets' and 'rest_offsets'");
    this->applyApi("PhysxCollisionAPI", std::nullopt, indices);
    if (contactOffsets.has_value())
    {
        this->setAttributeValues("physxCollision:contactOffset", *contactOffsets, indices);
    }
    if (restOffsets.has_value())
    {
        this->setAttributeValues("physxCollision:restOffset", *restOffsets, indices);
    }
}

std::tuple<array::Array, array::Array> ColliderBody::getOffsets(const std::optional<array::Array>& indices) const
{
    this->applyApi("PhysxCollisionAPI", std::nullopt, indices);
    return {
        std::get<array::Array>(this->getAttributeValues("physxCollision:contactOffset", indices)),
        std::get<array::Array>(this->getAttributeValues("physxCollision:restOffset", indices)),
    };
}

void ColliderBody::setTorsionalPatchRadii(const array::Array& radii,
                                          const std::optional<array::Array>& indices,
                                          bool minimum) const
{
    this->applyApi("PhysxCollisionAPI", std::nullopt, indices);
    this->setAttributeValues(torsionalPatchRadiusAttribute(minimum), radii, indices);
}

array::Array ColliderBody::getTorsionalPatchRadii(const std::optional<array::Array>& indices, bool minimum) const
{
    this->applyApi("PhysxCollisionAPI", std::nullopt, indices);
    return std::get<array::Array>(this->getAttributeValues(torsionalPatchRadiusAttribute(minimum), indices));
}

void ColliderBody::setCollisionApproximations(const std::variant<std::string, std::vector<std::string>>& approximations,
                                              const std::optional<array::Array>& indices) const
{
    this->applyApi("PhysicsMeshCollisionAPI", std::nullopt, indices);
    this->setAttributeValues("physics:approximation", _toInputValue(approximations), indices);
}

std::vector<std::string> ColliderBody::getCollisionApproximations(const std::optional<array::Array>& indices) const
{
    this->applyApi("PhysicsMeshCollisionAPI", std::nullopt, indices);
    return std::get<std::vector<std::string>>(this->getAttributeValues("physics:approximation", indices));
}

void ColliderBody::setEnabledCollisions(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    const int64_t batchSize = _resolveIndexedSize(indices);
    const std::vector<int64_t> resolvedIndices = _resolveIndexValues(indices);
    const std::vector<bool> enabledValues = enabled.flatten().broadcastTo({ batchSize }).get<std::vector<bool>>();
    for (size_t i = 0; i < resolvedIndices.size(); ++i)
    {
        const Prim prim(m_context, m_paths[static_cast<size_t>(resolvedIndices[i])], /*resolvePaths=*/false);
        const bool value = enabledValues[i];
        if (value)
        {
            prim.applyApi("PhysicsCollisionAPI");
            prim.applyApi("PhysicsMeshCollisionAPI");
            prim.applyApi("PhysxCollisionAPI");
        }
        else if (!prim.hasApi("PhysicsCollisionAPI").item<bool>())
        {
            continue;
        }
        prim.setAttributeValues("physics:collisionEnabled", array::Array(std::vector<bool>{ value }));
    }
}

array::Array ColliderBody::getEnabledCollisions(const std::optional<array::Array>& indices) const
{
    const std::vector<int64_t> resolvedIndices = _resolveIndexValues(indices);
    std::vector<bool> result(resolvedIndices.size(), false);
    for (size_t i = 0; i < resolvedIndices.size(); ++i)
    {
        const Prim prim(m_context, m_paths[static_cast<size_t>(resolvedIndices[i])], /*resolvePaths=*/false);
        if (prim.hasApi("PhysicsCollisionAPI").item<bool>())
        {
            result[i] = std::get<array::Array>(prim.getAttributeValues("physics:collisionEnabled")).item<bool>();
        }
    }
    return array::Array(result).reshape({ -1, 1 });
}

array::Array ColliderBody::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    // A collider body is a transformable prim carrying the Collision API.
    const isaacsim::client::prims::Prim prims(context, paths);
    return prims.isA("Xformable") && prims.hasApi("PhysicsCollisionAPI");
}

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
