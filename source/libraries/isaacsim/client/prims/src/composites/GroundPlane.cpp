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
#include <isaacsim/client/prims/composites/GroundPlane.hpp>
#include <isaacsim/client/prims/meshes/Mesh.hpp>
#include <isaacsim/client/prims/physics/ColliderBody.hpp>
#include <isaacsim/client/prims/shapes/Plane.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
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
namespace composites
{

namespace
{

std::tuple<std::string, std::string> findCompositePaths(const std::shared_ptr<interfaces::IContext>& context,
                                                        const std::string& path,
                                                        const std::vector<std::string>& children)
{
    if (children.size() != 2 && children.size() != 3)
    {
        throw std::runtime_error("Ground plane (at path '" + path +
                                 "') must have 2 or 3 child prims: plane, mesh and visual material (optional). Got " +
                                 std::to_string(children.size()) + " child prims");
    }
    std::string planePath;
    std::string meshPath;
    const std::vector<std::string> typeNames = Prim(context, children, /*resolvePaths=*/false).getTypeName();
    for (size_t i = 0; i < children.size(); ++i)
    {
        if (typeNames[i] == "Plane")
        {
            planePath = children[i];
        }
        else if (typeNames[i] == "Mesh")
        {
            meshPath = children[i];
        }
    }
    if (planePath.empty())
    {
        throw std::runtime_error("No Plane child prim found for ground plane prim at path '" + path + "'");
    }
    if (meshPath.empty())
    {
        throw std::runtime_error("No Mesh child prim found for ground plane prim at path '" + path + "'");
    }
    return { planePath, meshPath };
}

/** @brief Orientation (xyzw) that turns the +Z normal of the rendered plane mesh onto a normalized axis. */
std::array<float, 4> toAxisOrientation(const std::string& axis)
{
    // sqrt(2) / 2, the sine and cosine of a 45 degree half-angle.
    constexpr float halfTurnComponent = 0.70710678f;
    if (axis == "X")
    {
        // Rotate +90 degrees about Y, which maps +Z onto +X.
        return { 0.0f, halfTurnComponent, 0.0f, halfTurnComponent };
    }
    if (axis == "Y")
    {
        // Rotate -90 degrees about X, which maps +Z onto +Y.
        return { -halfTurnComponent, 0.0f, 0.0f, halfTurnComponent };
    }
    return { 0.0f, 0.0f, 0.0f, 1.0f };
}

std::vector<float> resolveSizes(const std::optional<array::Array>& sizes, size_t count)
{
    const array::Array values = sizes.has_value() ? *sizes : array::Array(100.0f);
    return values.flatten().broadcastTo({ count }).get<std::vector<float>>();
}

std::tuple<std::vector<float>, std::vector<float>> computeMeshTransforms(const std::vector<std::string>& axes,
                                                                         const std::vector<float>& sizes)
{
    std::vector<float> orientations;
    std::vector<float> scales;
    orientations.reserve(axes.size() * 4);
    scales.reserve(axes.size() * 3);
    for (size_t i = 0; i < axes.size(); ++i)
    {
        const std::array<float, 4> orientation = toAxisOrientation(axes[i]);
        orientations.insert(orientations.end(), orientation.begin(), orientation.end());
        scales.insert(scales.end(), 3, sizes[i]);
    }
    return { orientations, scales };
}

} // namespace

GroundPlane::GroundPlane(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths)
    : Xform(std::move(context), paths, "Xformable")
{
    std::vector<std::string> planePaths;
    std::vector<std::string> meshPaths;
    const std::vector<std::vector<std::string>> children = this->getChildren();
    for (size_t i = 0; i < m_paths.size(); ++i)
    {
        auto [planePath, meshPath] = findCompositePaths(m_context, m_paths[i], children[i]);
        planePaths.push_back(std::move(planePath));
        meshPaths.push_back(std::move(meshPath));
    }
    m_planes.emplace(m_context, planePaths);
    m_meshes.emplace(m_context, meshPaths);
    m_colliders.emplace(m_context, planePaths);
}

GroundPlane GroundPlane::define(const std::shared_ptr<interfaces::IContext>& context,
                                const interfaces::Paths& paths,
                                const std::optional<array::Array>& sizes,
                                const std::optional<std::variant<std::string, std::vector<std::string>>>& axes,
                                const std::optional<ColorType>& colors)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.client.prims");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "GroundPlane.define");

    // Normalize the axes before defining any prim, so that an invalid axis leaves the stage untouched.
    const std::vector<std::string> axisValues =
        details::normalizeAxes(axes.has_value() ? *axes : stage::Stage(context).getUpAxis());
    const std::size_t pathCount = details::toStringList(paths).size();
    if (axisValues.size() != 1 && axisValues.size() != pathCount)
    {
        throw std::invalid_argument("Expected one axis or one per path (" + std::to_string(pathCount) +
                                    ") for 'axes', got " + std::to_string(axisValues.size()));
    }
    const std::vector<std::string> definedPaths = _definePrims(context, paths, "Xform");
    std::vector<std::string> planePaths;
    std::vector<std::string> meshPaths;
    for (const std::string& path : definedPaths)
    {
        planePaths.push_back(path + "/Plane");
        meshPaths.push_back(path + "/Mesh");
    }

    const ColorType resolvedColors = colors.has_value() ? *colors : "gray";
    const std::vector<float> resolvedSizes = resolveSizes(sizes, definedPaths.size());
    const array::Array sizeValues = array::Array(resolvedSizes).reshape({ -1, 1 });

    const shapes::Plane planes = shapes::Plane::define(context, planePaths, /*widths=*/sizeValues,
                                                       /*lengths=*/sizeValues, /*axes=*/axisValues,
                                                       /*colors=*/resolvedColors);
    // The Plane child drives collision only; it is not renderable by Hydra, so it is authored as a guide.
    planes.setAttributeValues("purpose", std::string("guide"));
    planes.applyApi("PhysicsCollisionAPI");

    const meshes::Mesh meshes =
        meshes::Mesh::define(context, meshPaths, /*primitives=*/std::string("Plane"), /*colors=*/resolvedColors);
    auto [meshOrientations, meshScales] = computeMeshTransforms(planes.getAxes(), resolvedSizes);
    meshes.setLocalPoses(
        /*translations=*/std::nullopt, /*orientations=*/array::Array(meshOrientations).reshape({ -1, 4 }));
    meshes.setLocalScales(array::Array(meshScales).reshape({ -1, 3 }));

    GroundPlane groundPlanes(context, definedPaths);
    groundPlanes.resetXformOpProperties();
    return groundPlanes;
}

const shapes::Plane& GroundPlane::planes() const
{
    return *m_planes;
}

const meshes::Mesh& GroundPlane::meshes() const
{
    return *m_meshes;
}

void GroundPlane::setOffsets(const std::optional<array::Array>& contactOffsets,
                             const std::optional<array::Array>& restOffsets,
                             const std::optional<array::Array>& indices) const
{
    m_colliders->setOffsets(contactOffsets, restOffsets, indices);
}

std::tuple<array::Array, array::Array> GroundPlane::getOffsets(const std::optional<array::Array>& indices) const
{
    return m_colliders->getOffsets(indices);
}

void GroundPlane::setTorsionalPatchRadii(const array::Array& radii,
                                         const std::optional<array::Array>& indices,
                                         bool minimum) const
{
    m_colliders->setTorsionalPatchRadii(radii, indices, minimum);
}

array::Array GroundPlane::getTorsionalPatchRadii(const std::optional<array::Array>& indices, bool minimum) const
{
    return m_colliders->getTorsionalPatchRadii(indices, minimum);
}

void GroundPlane::setEnabledCollisions(const array::Array& enabled, const std::optional<array::Array>& indices) const
{
    m_colliders->setEnabledCollisions(enabled, indices);
}

array::Array GroundPlane::getEnabledCollisions(const std::optional<array::Array>& indices) const
{
    return m_colliders->getEnabledCollisions(indices);
}

array::Array GroundPlane::areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths)
{
    const Prim wrapped(context, paths);
    const std::vector<bool> areXformable = wrapped.isA("Xformable").flatten().get<std::vector<bool>>();
    const std::vector<std::vector<std::string>> children = wrapped.getChildren();
    std::vector<bool> result(children.size());
    for (std::size_t i = 0; i < children.size(); ++i)
    {
        // Same composite structure the constructor requires: a Plane child for collision, a Mesh child
        // for rendering, and an optional visual material.
        if (!areXformable[i] || (children[i].size() != 2 && children[i].size() != 3))
        {
            result[i] = false;
            continue;
        }
        const std::vector<std::string> typeNames = Prim(context, children[i], /*resolvePaths=*/false).getTypeName();
        result[i] = std::find(typeNames.begin(), typeNames.end(), "Plane") != typeNames.end() &&
                    std::find(typeNames.begin(), typeNames.end(), "Mesh") != typeNames.end();
    }
    return array::Array(result).reshape({ -1, 1 });
}

} // namespace composites
} // namespace prims
} // namespace client
} // namespace isaacsim
