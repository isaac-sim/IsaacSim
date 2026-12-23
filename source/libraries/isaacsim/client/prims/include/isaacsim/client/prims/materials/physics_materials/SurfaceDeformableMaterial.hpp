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
 * @class SurfaceDeformableMaterial
 * @brief Wrapper over one or more USD Material prims used as surface deformable-body physics materials.
 * @details Surface deformable materials carry the @c OmniPhysicsDeformableMaterialAPI and
 *          @c OmniPhysicsSurfaceDeformableMaterialAPI schemas. In addition to the deformable material properties,
 *          they expose the surface thickness and the stretch, shear and bend stiffnesses.
 */
class ISAACSIM_CLIENT_PRIMS_API SurfaceDeformableMaterial : public DeformableMaterial
{
public:
    /**
     * @brief Construct a SurfaceDeformableMaterial wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing surface deformable material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing surface deformable material prim.
     */
    SurfaceDeformableMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~SurfaceDeformableMaterial() override = default;

    /**
     * @brief Define new surface deformable material prims, optionally configure them, and wrap them.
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
    static SurfaceDeformableMaterial define(const std::shared_ptr<interfaces::IContext>& context,
                                            const interfaces::Paths& paths,
                                            const std::optional<array::Array>& staticFrictions = std::nullopt,
                                            const std::optional<array::Array>& dynamicFrictions = std::nullopt,
                                            const std::optional<array::Array>& youngsModuli = std::nullopt,
                                            const std::optional<array::Array>& poissonsRatios = std::nullopt,
                                            const std::optional<array::Array>& densities = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims with the @c OmniPhysicsDeformableMaterialAPI and
     *          @c OmniPhysicsSurfaceDeformableMaterialAPI schemas applied.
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
     * @brief Set the surface thicknesses (in scene units) of the selected materials.
     * @param[in] thicknesses Surface thicknesses (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setSurfaceThicknesses(const array::Array& thicknesses,
                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the surface thicknesses (in scene units) of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Surface thicknesses (shape @c (N,1)).
     */
    array::Array getSurfaceThicknesses(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the surface stretch, shear and/or bend stiffnesses of the selected materials.
     * @param[in] stretchStiffnesses Surface stretch stiffnesses (shape @c (N,1)). Optional.
     * @param[in] shearStiffnesses   Surface shear stiffnesses (shape @c (N,1)). Optional.
     * @param[in] bendStiffnesses    Surface bend stiffnesses (shape @c (N,1)). Optional.
     * @param[in] indices            Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if no stiffness is given.
     */
    void setSurfaceStiffnesses(const std::optional<array::Array>& stretchStiffnesses = std::nullopt,
                               const std::optional<array::Array>& shearStiffnesses = std::nullopt,
                               const std::optional<array::Array>& bendStiffnesses = std::nullopt,
                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the surface stretch, shear and bend stiffnesses of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A tuple of (stretchStiffnesses, shearStiffnesses, bendStiffnesses), each of shape @c (N,1).
     */
    std::tuple<array::Array, array::Array, array::Array> getSurfaceStiffnesses(
        const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
