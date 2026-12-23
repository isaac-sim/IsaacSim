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

#include <isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp>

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

/**
 * @class VolumeDeformableMaterial
 * @brief Wrapper over one or more USD Material prims used as volume deformable-body physics materials.
 * @details Volume deformable materials carry the @c OmniPhysicsDeformableMaterialAPI schema, without the
 *          @c OmniPhysicsSurfaceDeformableMaterialAPI schema.
 */
class ISAACSIM_CLIENT_PRIMS_API VolumeDeformableMaterial : public DeformableMaterial
{
public:
    /**
     * @brief Construct a VolumeDeformableMaterial wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing volume deformable material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing volume deformable material prim.
     */
    VolumeDeformableMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~VolumeDeformableMaterial() override = default;

    /**
     * @brief Define new volume deformable material prims, optionally configure them, and wrap them.
     * @details Properties that are not given are initialized to the physics defaults.
     * @param[in] context          Simulation context retained by the wrapper.
     * @param[in] paths            Single path or list of paths to non-existing prims.
     * @param[in] staticFrictions  Initial static friction coefficients (shape @c (N,1)). Optional.
     * @param[in] dynamicFrictions Initial dynamic friction coefficients (shape @c (N,1)). Optional.
     * @param[in] youngsModuli     Initial Young's moduli (shape @c (N,1)). Optional.
     * @param[in] poissonsRatios   Initial Poisson's ratios (shape @c (N,1)). Optional.
     * @param[in] densities        Initial densities (shape @c (N,1)). Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static VolumeDeformableMaterial define(const std::shared_ptr<interfaces::IContext>& context,
                                           const interfaces::Paths& paths,
                                           const std::optional<array::Array>& staticFrictions = std::nullopt,
                                           const std::optional<array::Array>& dynamicFrictions = std::nullopt,
                                           const std::optional<array::Array>& youngsModuli = std::nullopt,
                                           const std::optional<array::Array>& poissonsRatios = std::nullopt,
                                           const std::optional<array::Array>& densities = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims with the @c OmniPhysicsDeformableMaterialAPI schema applied and without
     *          the @c OmniPhysicsSurfaceDeformableMaterialAPI schema applied.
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

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
