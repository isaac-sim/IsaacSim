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
 * @class RigidBody
 * @brief High-level wrapper over one or more USD prims with the Rigid Body API applied.
 * @details
 * Extends @c Xform with a unified interface for querying and modifying rigid body physical
 * properties such as mass, density, inertia, linear and angular velocity, gravity, and sleep behavior.
 *
 * Each operation requests its attributes from the context. The context supplies simulated or authored values
 * and reports an error when a requested quantity is unavailable. Mass properties use the context fields
 * @c rigid-body:masses, @c rigid-body:inv-masses and @c rigid-body:densities. A USD context resolves
 * these through @c PhysicsMassAPI. Velocity uses @c physics:velocity and @c physics:angularVelocity.
 *
 * Paths may contain regular expressions; the constructor resolves them against the context.
 * All methods that accept an @p indices parameter operate only on the prims at those positions;
 * when @p indices is omitted, all wrapped prims are processed.
 */
class ISAACSIM_CLIENT_PRIMS_API RigidBody : public isaacsim::client::prims::Xform
{
public:
    /**
     * @brief Construct a RigidBody wrapper over existing prims, without modifying them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     */
    RigidBody(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~RigidBody() override = default;

    /** @brief Physics wrappers set up existing prims with @c apply instead; define prims through @c
     * isaacsim::client::prims. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Apply the @c PhysicsMassAPI, @c PhysicsRigidBodyAPI and @c PhysxRigidBodyAPI schemas to existing
     *        prims, optionally initialize their masses and densities, and wrap them.
     * @param[in] context   Simulation context retained by the wrapper.
     * @param[in] paths     Single path string or list of path strings. May include regular
     *                      expressions that are expanded against the context.
     * @param[in] masses    Initial masses in kg, shape @c (N, 1). If omitted, existing values are preserved.
     * @param[in] densities Initial densities in kg/m³, shape @c (N, 1). If omitted, existing values are
     *                      preserved.
     * @return Wrapper over the prims.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not correspond to an existing prim.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot apply the schemas or write the values.
     */
    static RigidBody apply(const std::shared_ptr<interfaces::IContext>& context,
                           const interfaces::Paths& paths,
                           const std::optional<array::Array>& masses = std::nullopt,
                           const std::optional<array::Array>& densities = std::nullopt);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it is @c Xformable and has the @c PhysicsRigidBodyAPI schema applied.
     *          @c apply applies that schema, so a @c false flag means the prim is not a rigid body yet, not
     *          that it cannot be wrapped.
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
     * @brief Apply the @c PhysicsMassAPI, @c PhysicsRigidBodyAPI and @c PhysxRigidBodyAPI schemas to the selected
     *        prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void applyPhysicsApis(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Remove the @c PhysicsRigidBodyAPI and @c PhysxRigidBodyAPI schemas from the selected prims.
     * @details @c PhysicsMassAPI stays applied, so mass and density opinions are kept.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void removePhysicsApis(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Return the number of collision shapes of each wrapped rigid body.
     * @return Count of collision shapes.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    size_t numShapes() const;

    /**
     * @brief Get the world-frame poses (positions and orientations) of the selected prims.
     * @details The context supplies one world-space transform per selected prim.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of the returned quaternions: @c "xyzw" or @c "wxyz".
     * @return A pair of (positions, orientations). Positions have shape @c (N,3);
     *         orientations are quaternions in @p rotationFormat order with shape @c (N,4).
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
     */
    std::tuple<array::Array, array::Array> getWorldPoses(const std::optional<array::Array>& indices = std::nullopt,
                                                         const std::string& rotationFormat = "xyzw") const override;

    /**
     * @brief Set the world-frame poses (positions and/or orientations) of the selected prims.
     * @details At least one of @p positions or @p orientations must be provided. This method teleports the prims.
     *          The context stores the world-space transforms of the selected prims.
     * @param[in] positions      World-frame positions (shape @c (N,3)). Optional.
     * @param[in] orientations   Orientations as quaternions in @p rotationFormat order (shape @c (N,4)). Optional.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] rotationFormat Component order of @p orientations: @c "xyzw" or @c "wxyz".
     * @throws std::invalid_argument if both @p positions and @p orientations are undefined, or if
     *         @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
     */
    void setWorldPoses(const std::optional<array::Array>& positions = std::nullopt,
                       const std::optional<array::Array>& orientations = std::nullopt,
                       const std::optional<array::Array>& indices = std::nullopt,
                       const std::string& rotationFormat = "xyzw") const override;

    /**
     * @brief Set the linear and/or angular velocities of the selected prims.
     * @details
     * At least one of @p linearVelocities or @p angularVelocities must be specified.
     *
     * @param[in] linearVelocities  Linear velocities in stage length units per second, shape @c (N, 3). If omitted,
     *                              unchanged.
     * @param[in] angularVelocities Angular velocities in rad/s, shape @c (N, 3). If omitted, unchanged.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p linearVelocities and @p angularVelocities are omitted.
     */
    void setVelocities(const std::optional<array::Array>& linearVelocities = std::nullopt,
                       const std::optional<array::Array>& angularVelocities = std::nullopt,
                       const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the linear and angular velocities of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) linear velocities in stage length units per second, shape @c (N, 3);
     *         2) angular velocities in rad/s, shape @c (N, 3).
     */
    std::tuple<array::Array, array::Array> getVelocities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the linear and angular accelerations of the selected rigid bodies.
     * @details These are the engine's reported accelerations of the last step, in the world frame. They include the
     *          acceleration due to gravity: a body in free fall reports gravity, not zero. Not every engine reports
     *          them. ovphysx does; Newton does only with the MuJoCo-Warp solver.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) linear accelerations in m/s^2, shape @c (N, 3);
     *         2) angular accelerations in rad/s^2, shape @c (N, 3).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    std::tuple<array::Array, array::Array> getAccelerations(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the masses of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] inverse If @c true, returns inverse masses (1/mass) instead of masses.
     * @return Masses in kg or inverse masses in 1/kg, shape @c (N, 1).
     * @note A USD context reports 0 (1e8 as an inverse) for a prim without an authored mass and leaves its schemas
     * unchanged.
     */
    array::Array getMasses(const std::optional<array::Array>& indices = std::nullopt, bool inverse = false) const;

    /**
     * @brief Set the masses of the selected prims.
     * @param[in] masses  Masses in kg, shape @c (N, 1).
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @note An authoring USD context applies @c PhysicsMassAPI to prims that lack it.
     */
    void setMasses(const array::Array& masses, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Apply world-frame forces at the centers of mass of the selected prims for the next simulation step.
     * @details Forces written before one step add up, except on PhysX Direct GPU scenes, where the last write for each
     * prim wins. During a run, through a local or remote context, a later write for the same prims, in the same order,
     * with values of the same dtype, replaces the pending one, unless a write that enables or disables a body's
     * simulation was filed in between.
     * @param[in] forces  Forces, shape @c (N, 3).
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    void applyForces(const array::Array& forces, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Apply world-frame forces and torques at world-frame positions of the selected prims for the next
     *        simulation step.
     * @details At least one of @p forces or @p torques must be provided. Undefined components are zero. Forces
     *          written before one step add up, except on PhysX Direct GPU scenes, where the last write for each prim
     *          wins. During a run, through a local or remote context, a later write for the same prims, in the same
     *          order, with values of the same dtype, replaces the pending one, unless a write that enables or disables
     *          a body's simulation was filed in between.
     * @param[in] forces    Forces, shape @c (N, 3). Optional.
     * @param[in] torques   Torques, shape @c (N, 3). Optional.
     * @param[in] positions Application positions, shape @c (N, 3). If omitted, the forces are applied at the origin.
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p forces and @p torques are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    void applyForcesAndTorquesAtPositions(const std::optional<array::Array>& forces = std::nullopt,
                                          const std::optional<array::Array>& torques = std::nullopt,
                                          const std::optional<array::Array>& positions = std::nullopt,
                                          const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the inertia tensors of the selected prims, expressed in their center-of-mass frames.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] inverse If @c true, returns inverse inertia tensors instead of inertia tensors.
     * @return Flattened row-major 3x3 inertia tensors, shape @c (N, 9).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    array::Array getInertias(const std::optional<array::Array>& indices = std::nullopt, bool inverse = false) const;

    /**
     * @brief Set the inertia tensors of the selected prims, expressed in their center-of-mass frames.
     * @param[in] inertias Flattened row-major 3x3 inertia tensors, shape @c (N, 9).
     * @param[in] indices  Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    void setInertias(const array::Array& inertias, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the centers of mass of the selected prims, expressed in their local frames.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A pair of (positions, orientations). Positions have shape @c (N, 3); orientations are quaternions
     *         @c xyzw with shape @c (N, 4).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    std::tuple<array::Array, array::Array> getComs(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the centers of mass of the selected prims, expressed in their local frames.
     * @details At least one of @p positions or @p orientations must be provided.
     * @param[in] positions    Center-of-mass positions, shape @c (N, 3). Optional.
     * @param[in] orientations Center-of-mass orientations as quaternions @c xyzw, shape @c (N, 4). Optional.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p positions and @p orientations are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot serve the requested attribute.
     */
    void setComs(const std::optional<array::Array>& positions = std::nullopt,
                 const std::optional<array::Array>& orientations = std::nullopt,
                 const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the densities of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Densities in kg/m³, shape @c (N, 1).
     * @note A USD context reports 0 for a prim without an authored density and leaves its schemas unchanged.
     */
    array::Array getDensities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the densities of the selected prims.
     * @param[in] densities Densities in kg/m³, shape @c (N, 1).
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     * @note An authoring USD context applies @c PhysicsMassAPI to prims that lack it.
     * @note No physics engine serves densities: an engine reads the stage's density when it creates the body.
     *       Before the simulation starts, while it is paused, or from inside a participant, this writes the stage and
     *       leaves the simulated mass unchanged. While it runs, a local context refuses the call from outside a
     *       participant. Use setMasses() to change the simulated mass.
     * @throws isaacsim::common::interfaces::StatusError if the context refuses the write, such as a local context
     *         outside a participant while the simulation runs.
     */
    void setDensities(const array::Array& densities, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the sleep thresholds of the selected prims.
     * @details
     * A rigid body is put to sleep by the solver when its kinetic energy per unit mass
     * falls below this threshold.
     *
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Sleep thresholds, shape @c (N, 1).
     */
    array::Array getSleepThresholds(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the sleep thresholds of the selected prims.
     * @details
     * A rigid body is put to sleep by the solver when its kinetic energy per unit mass
     * falls below this threshold.
     *
     * @param[in] thresholds Sleep thresholds, shape @c (N, 1).
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setSleepThresholds(const array::Array& thresholds,
                            const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable rigid body dynamics for the selected prims.
     * @details
     * Disabling a rigid body freezes it in place; it still participates in collision detection
     * but is not moved by the physics solver.
     *
     * @param[in] enabled Boolean flags, shape @c (N, 1). @c true to enable, @c false to disable.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledRigidBodies(const array::Array& enabled,
                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the rigid body dynamics enabled flags of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags indicating whether rigid body dynamics are enabled, shape @c (N, 1).
     */
    array::Array getEnabledRigidBodies(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable gravity for the selected prims.
     * @param[in] enabled Boolean flags, shape @c (N, 1). @c true to enable gravity, @c false to disable.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledGravities(const array::Array& enabled, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the gravity-enabled flags of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags indicating whether gravity is enabled, shape @c (N, 1).
     */
    array::Array getEnabledGravities(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
