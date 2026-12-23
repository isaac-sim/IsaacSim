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

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;

/**
 * @class ColliderBody
 * @brief High-level wrapper over one or more USD prims with the Collision API applied.
 * @details
 * Extends @c Xform with a unified interface for querying and modifying collision properties
 * such as contact offsets, rest offsets, torsional patch radii, and collision mesh approximations.
 *
 * Paths may contain regular expressions; the constructor resolves them against the context.
 * All methods that accept an @p indices parameter operate only on the prims at those positions;
 * when @p indices is omitted, all wrapped prims are processed.
 */
class ISAACSIM_CLIENT_PRIMS_API ColliderBody : public isaacsim::client::prims::Xform
{
public:
    /**
     * @brief Construct a ColliderBody wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     */
    ColliderBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~ColliderBody() override = default;

    /** @brief Physics wrappers set up existing prims with @c apply instead; define prims through @c
     * isaacsim::client::prims. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Apply the collision schemas to existing prims, optionally set their approximations, and wrap them.
     * @details Applies the schemas that @ref applyCollisionApis lists.
     * @param[in] context        Simulation context retained by the wrapper.
     * @param[in] paths          Single path string or list of path strings. May include regular
     *                           expressions that are expanded against the context.
     * @param[in] approximations Collision mesh approximation type(s) (e.g., @c "convexHull",
     *                           @c "boundingCube"). A single string is applied to all prims; a list assigns
     *                           one value per prim. If omitted, existing values are preserved.
     * @return Wrapper over the prims.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     * @throws interfaces::StatusError if the context cannot apply the schemas or write the approximations, including
     *         when @p approximations is a list (an empty one included) whose length is neither 1 nor the number of
     *         prims. The collision schemas are already applied when the approximations write fails.
     */
    static ColliderBody apply(
        const std::shared_ptr<interfaces::IContext>& context,
        const interfaces::Paths& paths,
        const std::optional<std::variant<std::string, std::vector<std::string>>>& approximations = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it is @c Xformable and has the @c PhysicsCollisionAPI schema applied.
     *          @c apply applies that schema, so a @c false flag means the prim is not a collider body yet,
     *          not that it cannot be wrapped.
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
     * @brief Apply the @c PhysicsCollisionAPI, @c PhysicsMeshCollisionAPI and @c PhysxCollisionAPI schemas to the
     *        selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void applyCollisionApis(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Remove the collision schemas from the selected prims.
     * @details Removes @c PhysicsCollisionAPI, @c PhysicsMeshCollisionAPI, @c PhysxCollisionAPI, the PhysX
     *          approximation schemas (@c PhysxConvexHullCollisionAPI, @c PhysxConvexDecompositionCollisionAPI,
     *          @c PhysxTriangleMeshSimplificationCollisionAPI, @c PhysxTriangleMeshCollisionAPI,
     *          @c PhysxSphereFillCollisionAPI, @c PhysxSDFMeshCollisionAPI), and the @c convexHull,
     *          @c convexDecomposition and @c triangleMesh instances of @c PhysxCookedDataAPI.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void removeCollisionApis(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the contact and/or rest offsets of the selected prims.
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
     * @note Applies the @c PhysxCollisionAPI schema to the selected prims that lack it.
     * @warning The values are written without validation. A contact offset should be positive and greater than the
     *          rest offset of the same prim.
     */
    void setOffsets(const std::optional<array::Array>& contactOffsets = std::nullopt,
                    const std::optional<array::Array>& restOffsets = std::nullopt,
                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the contact and rest offsets of the selected prims.
     * @details
     * Two shapes generate contacts when their distance falls below the sum of their contact offsets.
     * The rest offset determines the distance at which two shapes settle into a resting state.
     *
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) contact offsets in stage length units, shape @c (N, 1);
     *         2) rest offsets in stage length units, shape @c (N, 1).
     * @note This getter applies the @c PhysxCollisionAPI schema to the selected prims that lack it before reading,
     *       so it authors the schema.
     */
    std::tuple<array::Array, array::Array> getOffsets(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the torsional patch radii of the contact patches.
     * @details
     * Torsional patch radii are used to compute torsional friction on contact patches.
     * The @p minimum flag selects between the standard patch radius and the minimum patch radius
     * attributes on the PhysX collision API.
     *
     * @param[in] radii   Patch radii in stage length units, shape @c (N, 1).
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] minimum If @c true, sets the minimum torsional patch radii instead of the standard ones.
     * @note Applies the @c PhysxCollisionAPI schema to the selected prims that lack it.
     */
    void setTorsionalPatchRadii(const array::Array& radii,
                                const std::optional<array::Array>& indices = std::nullopt,
                                bool minimum = false) const;

    /**
     * @brief Get the torsional patch radii of the contact patches.
     * @details
     * Torsional patch radii are used to compute torsional friction on contact patches.
     *
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] minimum If @c true, returns the minimum torsional patch radii instead of the standard ones.
     * @return Patch radii in stage length units, shape @c (N, 1).
     * @note This getter applies the @c PhysxCollisionAPI schema to the selected prims that lack it before reading,
     *       so it authors the schema.
     */
    array::Array getTorsionalPatchRadii(const std::optional<array::Array>& indices = std::nullopt,
                                        bool minimum = false) const;

    /**
     * @brief Set the collision mesh approximation of the selected prims.
     * @details
     * The approximation determines the collision geometry representation used by the physics solver.
     * Common values include @c "none", @c "convexHull", @c "convexDecomposition",
     * @c "meshSimplification", @c "boundingSphere", and @c "boundingCube".
     *
     * @param[in] approximations A single approximation string applied to all selected prims, or
     *                           a list of strings assigning one value per prim.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws interfaces::StatusError if @p approximations is a list (an empty one included) whose length is neither
     *         1 nor the number of selected prims. The schema below is already applied when this is thrown.
     * @note Applies the @c PhysicsMeshCollisionAPI schema to the selected prims that lack it.
     */
    void setCollisionApproximations(const std::variant<std::string, std::vector<std::string>>& approximations,
                                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the collision mesh approximation of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Ordered list of approximation type strings, one per selected prim.
     * @note This getter applies the @c PhysicsMeshCollisionAPI schema to the selected prims that lack it before
     *       reading, so it authors the schema.
     */
    std::vector<std::string> getCollisionApproximations(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable collision for the selected prims.
     * @details For a @c true flag, applies the @c PhysicsCollisionAPI, @c PhysicsMeshCollisionAPI and
     *          @c PhysxCollisionAPI schemas, which turns a prim without them into a collider, and then authors
     *          @c physics:collisionEnabled. For a @c false flag, prims without @c PhysicsCollisionAPI are skipped
     *          and left unchanged.
     * @param[in] enabled Boolean flags, shape @c (N, 1), broadcast to the selected prims. @c true to enable
     *                    collision, @c false to disable.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledCollisions(const array::Array& enabled,
                              const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the collision-enabled flags of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags indicating whether collision is enabled, shape @c (N, 1). Prims without the
     *         @c PhysicsCollisionAPI schema read @c false.
     */
    array::Array getEnabledCollisions(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
