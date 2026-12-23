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

#pragma once

#include <isaacsim/client/prims/Export.h>
#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/meshes/Mesh.hpp>
#include <isaacsim/client/prims/physics/ColliderBody.hpp>
#include <isaacsim/client/prims/shapes/Plane.hpp>

#include <optional>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace composites
{

/**
 * @class GroundPlane
 * @brief High-level wrapper over one or more ground plane prims.
 * @details
 * A ground plane is a composite prim made of an @c Xform root, two required children, and an optional
 * visual material:
 *
 * @code{.txt}
 * Xform           // GroundPlane instance
 *   |-- Plane     // - for collision and physics
 *   |-- Mesh      // - for rendering, since Plane is unsupported by Hydra rendering
 *   |-- Material  // - visual material bound to the Mesh (optional)
 * @endcode
 *
 * The constructor wraps existing ground plane prims. Their children are matched by USD type rather than by
 * name, so ground planes authored by other tools are wrapped as well. The @c define method creates new ground
 * plane prims and wraps them. The collision methods act on the @c Plane children, as physics::ColliderBody does.
 */
class ISAACSIM_CLIENT_PRIMS_API GroundPlane : public Xform
{
public:
    /**
     * @brief Construct a GroundPlane wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings to existing ground plane prims. May include
     *                  regular expressions that are expanded against the context.
     * @throws std::runtime_error if a path does not correspond to an existing USD Xformable prim, if a wrapped
     *         prim does not have 2 or 3 children, or if it is missing either its @c Plane child or its @c Mesh
     *         child.
     */
    GroundPlane(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~GroundPlane() override = default;

    /**
     * @brief Define new ground plane prims and wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths  Single path string or list of path strings to non-existing prims.
     * @param[in] sizes  Sizes (full extent, in stage units) of the ground planes, shape @c (N, 1).
     *                   Broadcast rules apply. Defaults to @c 100.0.
     * @param[in] axes   Normal axis per ground plane (@c "X", @c "Y", or @c "Z", in either case). A single string is
     *                   applied to all prims; a list assigns one value per prim. Defaults to the stage up-axis.
     * @param[in] colors Display colors as normalized RGB triples (shape @c (N, 3)) or as case-insensitive
     *                   color token strings. Broadcast rules apply. Defaults to @c (0.5, 0.5, 0.5).
     * @return Wrapper over the defined ground planes.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws std::invalid_argument if an axis is neither @c "X", @c "Y" nor @c "Z". Nothing is defined.
     */
    static GroundPlane define(const std::shared_ptr<interfaces::IContext>& context,
                              const interfaces::Paths& paths,
                              const std::optional<array::Array>& sizes = std::nullopt,
                              const std::optional<std::variant<std::string, std::vector<std::string>>>& axes = std::nullopt,
                              const std::optional<ColorType>& colors = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A ground plane has no USD schema of its own, so its composite structure is tested instead:
     *          a prim matches when it is @c Xformable and has 2 or 3 children including a @c Plane child
     *          (collision) and a @c Mesh child (rendering), the optional third child being the visual
     *          material. This mirrors what the constructor accepts when wrapping existing prims.
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Get the wrapper over the USD Plane prims that provide collision for the ground planes.
     * @return Reference to the Plane wrapper, whose prims are ordered as the wrapped ground planes.
     */
    const shapes::Plane& planes() const;

    /**
     * @brief Get the wrapper over the USD Mesh prims that provide rendering for the ground planes.
     * @return Reference to the Mesh wrapper, whose prims are ordered as the wrapped ground planes.
     */
    const meshes::Mesh& meshes() const;

    /**
     * @brief Set the contact and/or rest offsets of the selected ground planes.
     * @details
     * Two shapes generate contacts when their distance falls below the sum of their contact offsets.
     * The rest offset determines the distance at which two shapes settle into a resting state.
     * At least one of @p contactOffsets or @p restOffsets must be specified.
     *
     * @param[in] contactOffsets Contact offsets in stage length units, shape @c (N, 1).
     *                           If omitted, existing values are preserved.
     * @param[in] restOffsets    Rest offsets in stage length units, shape @c (N, 1).
     *                           If omitted, existing values are preserved.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p contactOffsets and @p restOffsets are omitted.
     *
     * @note Writes the @c Plane children and applies the @c PhysxCollisionAPI schema to those that lack it.
     * @warning The values are written without validation. A contact offset should be positive and greater than the
     *          rest offset of the same prim.
     */
    void setOffsets(const std::optional<array::Array>& contactOffsets = std::nullopt,
                    const std::optional<array::Array>& restOffsets = std::nullopt,
                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the contact and rest offsets of the selected ground planes.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) contact offsets in stage length units, shape @c (N, 1);
     *         2) rest offsets in stage length units, shape @c (N, 1).
     * @note This getter applies the @c PhysxCollisionAPI schema to the @c Plane children that lack it before
     *       reading, so it authors the schema.
     */
    std::tuple<array::Array, array::Array> getOffsets(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the torsional patch radii of the contact patches of the selected ground planes.
     * @param[in] radii   Patch radii in stage length units, shape @c (N, 1).
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] minimum If @c true, sets the minimum torsional patch radii instead of the standard ones.
     * @note Writes the @c Plane children and applies the @c PhysxCollisionAPI schema to those that lack it.
     */
    void setTorsionalPatchRadii(const array::Array& radii,
                                const std::optional<array::Array>& indices = std::nullopt,
                                bool minimum = false) const;

    /**
     * @brief Get the torsional patch radii of the contact patches of the selected ground planes.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] minimum If @c true, returns the minimum torsional patch radii instead of the standard ones.
     * @return Patch radii in stage length units, shape @c (N, 1).
     * @note This getter applies the @c PhysxCollisionAPI schema to the @c Plane children that lack it before
     *       reading, so it authors the schema.
     */
    array::Array getTorsionalPatchRadii(const std::optional<array::Array>& indices = std::nullopt,
                                        bool minimum = false) const;

    /**
     * @brief Enable or disable collision for the selected ground planes.
     * @details Writes the @c Plane children. For a @c true flag, applies the @c PhysicsCollisionAPI,
     *          @c PhysicsMeshCollisionAPI and @c PhysxCollisionAPI schemas and then authors
     *          @c physics:collisionEnabled. For a @c false flag, @c Plane children without @c PhysicsCollisionAPI
     *          are skipped and left unchanged.
     * @param[in] enabled Boolean flags, shape @c (N, 1), broadcast to the selected ground planes. @c true to enable
     *                    collision, @c false to disable.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledCollisions(const array::Array& enabled,
                              const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the collision-enabled flags of the selected ground planes.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags indicating whether collision is enabled, shape @c (N, 1). Ground planes whose @c Plane
     *         child lacks the @c PhysicsCollisionAPI schema read @c false.
     */
    array::Array getEnabledCollisions(const std::optional<array::Array>& indices = std::nullopt) const;

private:
    /** @brief Wrapper over the Plane children, in the order of the wrapped ground planes. */
    std::optional<shapes::Plane> m_planes;
    /** @brief Wrapper over the Mesh children, in the order of the wrapped ground planes. */
    std::optional<meshes::Mesh> m_meshes;
    /** @brief Collider wrapper over the Plane children, which the collision methods forward to. */
    std::optional<physics::ColliderBody> m_colliders;
};

} // namespace composites
} // namespace prims
} // namespace client
} // namespace isaacsim
