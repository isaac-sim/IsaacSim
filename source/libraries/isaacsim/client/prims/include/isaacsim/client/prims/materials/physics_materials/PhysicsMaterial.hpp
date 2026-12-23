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
#include <isaacsim/client/prims/Prim.hpp>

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
namespace materials
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

namespace physics_materials
{

/**
 * @class PhysicsMaterial
 * @brief Base class for physics material wrappers.
 * @details
 * Extends @c Prim over USD Material prims that carry physics material API schemas.
 * All set/get methods of the subclasses operate in batch over the wrapped prims and accept an optional
 * @p indices parameter to restrict processing to a subset.
 */
class ISAACSIM_CLIENT_PRIMS_API PhysicsMaterial : public isaacsim::client::prims::Prim
{
public:
    ~PhysicsMaterial() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c RigidBodyMaterial::define) instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of all physics materials, this method tests for USD Material prims with a
     *          rigid-body (@c PhysicsMaterialAPI or @c PhysxMaterialAPI) or deformable
     *          (@c OmniPhysicsDeformableMaterialAPI) material API schema applied. Use the subclass-specific
     *          @c areOfType to test for a concrete material type.
     *
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

protected:
    /**
     * @brief Construct a PhysicsMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths   Single path or list of paths to existing USD Material prims.
     * @throws std::runtime_error if a path does not correspond to an existing USD Material prim.
     */
    PhysicsMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
};

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
