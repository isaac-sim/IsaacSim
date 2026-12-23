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
#include <string>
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
 * @class SurfaceDeformableBody
 * @brief High-level wrapper over one or more USD prims that are surface deformable bodies (cloth, shells).
 * @details
 * A surface deformable body is simulated by a triangle @c Mesh with the Deformable Body and Surface Deformable
 * Simulation APIs applied: either the wrapped prim itself, or the simulation mesh of an auto-deformable hierarchy
 * rooted at the wrapped prim. See @c DeformableBody for the shared queries and the role of the context.
 */
class ISAACSIM_CLIENT_PRIMS_API SurfaceDeformableBody : public DeformableBody
{
public:
    /**
     * @brief Construct a SurfaceDeformableBody wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::invalid_argument if no context has been set.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     */
    SurfaceDeformableBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~SurfaceDeformableBody() override = default;

    /**
     * @brief Set up existing prims as surface deformable bodies and wrap them.
     * @details A triangle @c Mesh is set up as its own simulation mesh. An @c Imageable that is not a @c Gprim, such
     *          as an @c Xform, becomes the root of an auto-deformable hierarchy whose simulation mesh the physics
     *          engine generates from its first descendant @c Mesh. Prims that already are surface deformable bodies
     *          are left unchanged. All prims are validated before any is modified.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path string or list of path strings. May include regular
     *                    expressions that are expanded against the context.
     * @return Wrapper over the prims.
     * @throws std::runtime_error if a path does not correspond to an existing prim, if an auto-deformable hierarchy
     *         has no descendant @c Mesh, or if a prim has the Deformable Body API but not this layout.
     * @throws std::invalid_argument if a prim cannot be a surface deformable body, for example a @c Mesh with
     *         non-triangular faces, a @c TetMesh, a prim nested in or containing another rigid or deformable body,
     *         or a prim wrapped more than once.
     */
    static SurfaceDeformableBody apply(const std::shared_ptr<interfaces::IContext>& context,
                                       const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it has the @c OmniPhysicsDeformableBodyAPI schema applied and it is a @c Mesh with
     *          the @c OmniPhysicsSurfaceDeformableSimAPI schema, or the root of an auto-deformable hierarchy (with the
     *          @c PhysxAutoDeformableBodyAPI schema). @c apply sets up those schemas, so a @c false flag means the
     *          prim is not a surface deformable body yet, not that it cannot be wrapped.
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
