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

#include <isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp>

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
 * @class DeformableMaterial
 * @brief Base class for deformable-body physics material wrappers.
 * @details
 * Exposes the @c OmniPhysicsDeformableMaterialAPI properties (friction, Young's modulus, Poisson's ratio and
 * density) shared by the surface and volume deformable materials.
 */
class ISAACSIM_CLIENT_PRIMS_API DeformableMaterial : public PhysicsMaterial
{
public:
    ~DeformableMaterial() override = default;

    /** @brief Abstract base: define prims through a concrete subclass (e.g. @c VolumeDeformableMaterial::define)
     * instead. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details As the base class of the deformable materials, this method tests for USD Material prims with the
     *          @c OmniPhysicsDeformableMaterialAPI schema applied, for both surface and volume deformable materials.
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

    /**
     * @brief Set the static and/or dynamic friction coefficients of the selected materials.
     * @param[in] staticFrictions  Static friction coefficients (shape @c (N,1)). Optional.
     * @param[in] dynamicFrictions Dynamic friction coefficients (shape @c (N,1)). Optional.
     * @param[in] indices          Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if neither @p staticFrictions nor @p dynamicFrictions is given.
     */
    void setFrictionCoefficients(const std::optional<array::Array>& staticFrictions = std::nullopt,
                                 const std::optional<array::Array>& dynamicFrictions = std::nullopt,
                                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the static and dynamic friction coefficients of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A pair of (staticFrictions, dynamicFrictions), each of shape @c (N,1).
     */
    std::tuple<array::Array, array::Array> getFrictionCoefficients(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the Young's moduli (elastic stiffness) of the selected materials.
     * @param[in] youngsModuli Young's moduli (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setYoungsModuli(const array::Array& youngsModuli,
                         const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the Young's moduli (elastic stiffness) of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Young's moduli (shape @c (N,1)).
     */
    array::Array getYoungsModuli(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the Poisson's ratios of the selected materials.
     * @param[in] poissonsRatios Poisson's ratios (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setPoissonsRatios(const array::Array& poissonsRatios,
                           const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the Poisson's ratios of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Poisson's ratios (shape @c (N,1)).
     */
    array::Array getPoissonsRatios(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the densities of the selected materials.
     * @param[in] densities Densities (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setDensities(const array::Array& densities, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the densities of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Densities (shape @c (N,1)).
     */
    array::Array getDensities(const std::optional<array::Array>& indices = std::nullopt) const;

protected:
    /**
     * @brief Construct a DeformableMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context    Simulation context retained by the wrapper.
     * @param[in] paths      Single path or list of paths to existing USD Material prims.
     * @param[in] surface    Whether every wrapped prim must be a surface (@c true) or a volume (@c false)
     *                       deformable material.
     * @throws std::runtime_error if a path does not correspond to an existing deformable material of the expected
     *         kind.
     */
    DeformableMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths, bool surface);

    /**
     * @brief Check whether prims are deformable materials, optionally of one kind.
     * @param[in] prims   The prims to check.
     * @param[in] surface Whether to accept only surface (@c true) or only volume (@c false) deformable materials. If
     *                    omitted, both kinds are accepted.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per prim.
     */
    static array::Array _areOfType(const Prim& prims, std::optional<bool> surface);

    /**
     * @brief Define new USD Material prims with the deformable material API schemas applied and their properties
     *        initialized to the physics defaults.
     * @param[in] context Simulation context of the prims.
     * @param[in] paths   Single path or list of paths to non-existing prims.
     * @param[in] surface Whether to define surface (@c true) or volume (@c false) deformable materials.
     * @return Paths of the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static std::vector<std::string> _defineDeformableMaterials(const std::shared_ptr<interfaces::IContext>& context,
                                                               const interfaces::Paths& paths,
                                                               bool surface);

    /**
     * @brief Apply the deformable material API schemas to newly defined prims and author the physics defaults.
     * @param[in] context      Simulation context of the prims.
     * @param[in] definedPaths Paths of the newly defined prims.
     * @param[in] surface      Whether the prims are surface (@c true) or volume (@c false) deformable materials.
     */
    static void _authorDeformableMaterials(const std::shared_ptr<interfaces::IContext>& context,
                                           const std::vector<std::string>& definedPaths,
                                           bool surface);

    /**
     * @brief Initialize the defined materials from the optional @c define arguments, removing them on failure.
     * @param[in] staticFrictions  Static friction coefficients (shape @c (N,1)). Optional.
     * @param[in] dynamicFrictions Dynamic friction coefficients (shape @c (N,1)). Optional.
     * @param[in] youngsModuli     Young's moduli (shape @c (N,1)). Optional.
     * @param[in] poissonsRatios   Poisson's ratios (shape @c (N,1)). Optional.
     * @param[in] densities        Densities (shape @c (N,1)). Optional.
     */
    void _initialize(const std::optional<array::Array>& staticFrictions,
                     const std::optional<array::Array>& dynamicFrictions,
                     const std::optional<array::Array>& youngsModuli,
                     const std::optional<array::Array>& poissonsRatios,
                     const std::optional<array::Array>& densities) const;
};

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
