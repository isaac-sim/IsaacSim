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
 * @class RigidBodyMaterial
 * @brief Wrapper over one or more USD Material prims used as rigid-body physics materials.
 * @details
 * Exposes the @c PhysicsMaterialAPI (friction, restitution, density) and @c PhysxMaterialAPI (combine modes and
 * compliant contacts) properties. Each method applies the API schema that holds its properties, if not applied yet,
 * so a plain USD Material prim can be wrapped and configured.
 */
class ISAACSIM_CLIENT_PRIMS_API RigidBodyMaterial : public PhysicsMaterial
{
public:
    /**
     * @brief Construct a RigidBodyMaterial wrapper over existing USD Material prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Material prims.
     *                  May include regular expressions.
     * @throws std::runtime_error if a path does not correspond to an existing USD Material prim.
     */
    RigidBodyMaterial(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~RigidBodyMaterial() override = default;

    /**
     * @brief Define new USD Material prims with the rigid-body material API schemas applied, optionally configure
     *        them, and wrap them.
     * @param[in] context          Simulation context retained by the wrapper.
     * @param[in] paths            Single path or list of paths to non-existing prims.
     * @param[in] staticFrictions  Initial static friction coefficients (shape @c (N,1)). Optional.
     * @param[in] dynamicFrictions Initial dynamic friction coefficients (shape @c (N,1)). Optional.
     * @param[in] restitutions     Initial restitution coefficients (shape @c (N,1)). Optional.
     * @param[in] densities        Initial densities (shape @c (N,1)). Optional.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     */
    static RigidBodyMaterial define(const std::shared_ptr<interfaces::IContext>& context,
                                    const interfaces::Paths& paths,
                                    const std::optional<array::Array>& staticFrictions = std::nullopt,
                                    const std::optional<array::Array>& dynamicFrictions = std::nullopt,
                                    const std::optional<array::Array>& restitutions = std::nullopt,
                                    const std::optional<array::Array>& densities = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details Tests for USD Material prims with the @c PhysicsMaterialAPI or @c PhysxMaterialAPI schema applied.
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
     * @brief Set the restitution coefficients of the selected materials.
     * @param[in] restitutions Restitution coefficients (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setRestitutionCoefficients(const array::Array& restitutions,
                                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the restitution coefficients of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Restitution coefficients (shape @c (N,1)).
     */
    array::Array getRestitutionCoefficients(const std::optional<array::Array>& indices = std::nullopt) const;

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

    /**
     * @brief Set how two material properties are combined to yield a coefficient for a collision.
     * @details Supported modes are @c "average", @c "max", @c "min" and @c "multiply".
     * @param[in] frictions    Friction combine modes (shape @c (N,)). Optional.
     * @param[in] restitutions Restitution combine modes (shape @c (N,)). Optional.
     * @param[in] dampings     Damping combine modes (shape @c (N,)), relevant for compliant contacts only. Optional.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @details Every mode list is validated before the API schema is applied or any value is written.
     * @throws std::invalid_argument if no combine mode is given, a combine mode is not supported, or a list of modes
     *         holds neither one mode nor one mode per selected prim.
     */
    void setCombineModes(
        const std::optional<std::variant<std::string, std::vector<std::string>>>& frictions = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& restitutions = std::nullopt,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& dampings = std::nullopt,
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get how two material properties are combined to yield a coefficient for a collision.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A tuple of (frictions, restitutions, dampings) combine modes, each with one mode per selected prim.
     */
    std::tuple<std::vector<std::string>, std::vector<std::string>, std::vector<std::string>> getCombineModes(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable the compliant (spring-damper) contact effects of the selected materials.
     * @note The spring stiffnesses (see @c setCompliantContactGains) must be greater than 0 before enabling
     *       compliant contact effects.
     * @param[in] enabled Boolean flags (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledCompliantContacts(const array::Array& enabled,
                                     const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the enabled state of the compliant contact effects of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags (shape @c (N,1)).
     */
    array::Array getEnabledCompliantContacts(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the compliant contact spring stiffnesses and/or damping coefficients of the selected materials.
     * @param[in] stiffnesses Spring stiffnesses (shape @c (N,1)). Optional.
     * @param[in] dampings    Damping coefficients (shape @c (N,1)). Optional.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if neither @p stiffnesses nor @p dampings is given.
     */
    void setCompliantContactGains(const std::optional<array::Array>& stiffnesses = std::nullopt,
                                  const std::optional<array::Array>& dampings = std::nullopt,
                                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the compliant contact spring stiffnesses and damping coefficients of the selected materials.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A pair of (stiffnesses, dampings), each of shape @c (N,1).
     */
    std::tuple<array::Array, array::Array> getCompliantContactGains(
        const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics_materials
} // namespace materials
} // namespace prims
} // namespace client
} // namespace isaacsim
