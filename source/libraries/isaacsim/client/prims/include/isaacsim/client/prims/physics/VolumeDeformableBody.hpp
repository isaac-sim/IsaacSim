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
#include <isaacsim/client/prims/physics/DeformableBody.hpp>

#include <memory>
#include <optional>
#include <string>
#include <tuple>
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

/**
 * @class VolumeDeformableBody
 * @brief High-level wrapper over one or more USD prims that are volume deformable bodies (soft solids).
 * @details
 * A volume deformable body is simulated by a @c TetMesh with the Deformable Body and Volume Deformable Simulation
 * APIs applied: either the wrapped prim itself, or the simulation mesh of an auto-deformable hierarchy rooted at the
 * wrapped prim. See @c DeformableBody for the shared queries and the role of the context.
 *
 * In addition to the shared queries, volume deformable bodies expose the element indices of their collision mesh
 * and kinematic position targets for their simulation mesh nodes.
 */
class ISAACSIM_CLIENT_PRIMS_API VolumeDeformableBody : public DeformableBody
{
public:
    /**
     * @brief Construct a VolumeDeformableBody wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::invalid_argument if no context has been set.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     */
    VolumeDeformableBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~VolumeDeformableBody() override = default;

    /**
     * @brief Set up existing prims as volume deformable bodies and wrap them.
     * @details A @c TetMesh is set up as its own simulation and collision mesh. An @c Imageable that is not a
     *          @c Gprim, such as an @c Xform, becomes the root of an auto-deformable hierarchy whose hexahedral
     *          simulation mesh and collision mesh the physics engine generates from its first descendant @c Mesh.
     *          Prims that already are volume deformable bodies are left unchanged. All prims are validated before any
     *          is modified.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path string or list of path strings. May include regular
     *                    expressions that are expanded against the context.
     * @return Wrapper over the prims.
     * @throws std::runtime_error if a path does not correspond to an existing prim, if an auto-deformable hierarchy
     *         has no descendant @c Mesh, or if a prim has the Deformable Body API but not this layout.
     * @throws std::invalid_argument if a prim cannot be a volume deformable body, for example a @c Mesh, a prim
     *         nested in or containing another rigid or deformable body, or a prim wrapped more than once.
     */
    static VolumeDeformableBody apply(const std::shared_ptr<interfaces::IContext>& context,
                                      const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it has the @c OmniPhysicsDeformableBodyAPI schema applied and it is a @c TetMesh
     *          with the @c OmniPhysicsVolumeDeformableSimAPI schema, or the root of an auto-deformable hierarchy (with
     *          the @c PhysxAutoDeformableBodyAPI schema). @c apply sets up those schemas, so a @c false flag means
     *          the prim is not a volume deformable body yet, not that it cannot be wrapped.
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
     * @brief Get the element (tetrahedron) indices of the collision mesh of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Node indices of each element, shape @c (N, num_collision_elements_per_body, 4).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested field.
     */
    array::Array getCollisionElementIndices(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the nodal (mesh point) kinematic position targets of the simulation mesh of the selected prims.
     * @details A kinematic node follows its target position; a dynamic node is moved by the solver.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) target positions, shape @c (N, num_nodes_per_body, 3);
     *         2) boolean flags, @c true for kinematic and @c false for dynamic nodes, shape
     *         @c (N, num_nodes_per_body, 1).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested field.
     */
    std::tuple<array::Array, array::Array> getNodalKinematicPositionTargets(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the nodal (mesh point) kinematic position targets of the simulation mesh of the selected prims.
     * @details At least one of @p positions or @p enabled must be provided; the other keeps its current values.
     * @param[in] positions Target positions, shape @c (N, num_nodes_per_body, 3). A smaller shape is broadcast.
     * @param[in] enabled   Boolean flags, @c true for kinematic and @c false for dynamic nodes, shape
     *                      @c (N, num_nodes_per_body, 1). A smaller shape is broadcast.
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p positions and @p enabled are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested field.
     */
    void setNodalKinematicPositionTargets(const std::optional<array::Array>& positions = std::nullopt,
                                          const std::optional<array::Array>& enabled = std::nullopt,
                                          const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
