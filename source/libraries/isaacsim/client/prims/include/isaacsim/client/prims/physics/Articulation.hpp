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

#include <string_view>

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
 * @class Articulation
 * @brief High-level wrapper over one or more USD prims with the Articulation Root API applied.
 * @details
 * Extends @c Xform with a unified interface for querying and modifying articulation structure
 * (links, joints, and degrees of freedom), their physical properties, and their simulated state.
 *
 * Articulation methods request named fields from the supplied context. USD stages expose authored joint and link
 * properties in namespace order. Physics contexts expose simulated state in the order supplied by the simulation.
 * Field availability is determined independently for each operation.
 *
 * Paths may contain regular expressions; the constructor resolves them against the context
 * and, over a USD context, locates the articulation root as the prim itself or its first breadth-first descendant
 * that carries the Articulation Root API. Ancestors are not searched, so a path below the root throws.
 * All methods that accept an @p indices parameter operate only on the prims at those positions;
 * when @p indices is omitted, all wrapped prims are processed. Methods that additionally accept
 * a @p dofIndices, @p linkIndices or @p tendonIndices parameter follow the same convention for the corresponding
 * sub-entity dimension. An index outside its dimension throws @c std::out_of_range; negative indices count from the
 * end.
 *
 * @note Metadata accessors read the topology supplied by the current context.
 */
class ISAACSIM_CLIENT_PRIMS_API Articulation : public isaacsim::client::prims::Xform
{
public:
    /**
     * @brief Construct an Articulation wrapper for one or more USD prim paths.
     * @details
     * The constructor requests an articulation root for each wrapped prim from the context.
     *
     * @param[in] context             Simulation context retained by the wrapper.
     * @param[in] paths               Single path string or list of path strings. May include regular
     *                                expressions that are expanded against the context.
     *
     * The constructor only reads the context; it does not modify the wrapped prims.
     *
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not resolve to an existing prim or the context returns a different
     *         number of articulation roots than wrapped prims.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the articulation roots.
     */
    Articulation(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~Articulation() override = default;

    /** @brief Physics wrappers set up existing prims with @c apply instead; define prims through @c
     * isaacsim::client::prims. */
    static void define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths) = delete;

    /**
     * @brief Apply the articulation physics setup to existing prims and wrap them.
     * @details Counterpart of the @c apply method of the other physics wrappers. No schema is applied yet, so it
     *          is equivalent to the constructor.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Wrapper over the prims.
     * @throws std::invalid_argument if @p context is null.
     * @throws std::runtime_error if a path does not resolve to an existing prim or the context returns a different
     *         number of articulation roots than wrapped prims.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the articulation roots.
     */
    static Articulation apply(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Check whether the prims at the given paths are of the type handled by this class.
     * @details A prim matches when it is @c Xformable and it or one of its direct children has the
     *          @c PhysicsArticulationRootAPI schema applied. Testing the prim itself is not enough, since paths
     *          pointing at a wrapper above the root are accepted as well. Unlike the constructor, which searches
     *          all descendants, the search stops at the direct children, so a root deeper below the prim yields
     *          @c false even though the constructor accepts the path.
     *          The paths are resolved against the context before being checked.
     *          Since this method is static, the returned array is always allocated on the CPU.
     * @param[in] context Simulation context the prims are checked in.
     * @param[in] paths Single path string or list of path strings. May include regular
     *                  expressions that are expanded against the context.
     * @return Boolean flags (dtype bool, shape @c (N,1)), one per resolved prim.
     * @throws std::runtime_error if the given paths do not correspond to existing prims.
     */
    static array::Array areOfType(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    // -- Articulation metadata --

    /**
     * @brief Return the USD paths of the articulation root prims for each wrapped articulation.
     * @return List of absolute root prim paths, one per wrapped articulation.
     */
    std::vector<std::string> rootPaths() const;

    /**
     * @brief Return the total number of degrees of freedom (DOFs) in the articulations.
     * @return DOF count shared by all wrapped articulations.
     */
    size_t numDofs() const;

    /**
     * @brief Return the names of all degrees of freedom (DOFs) in the articulations.
     * @return List of DOF name strings.
     */
    std::vector<std::string> dofNames() const;

    /**
     * @brief Return the USD paths of all degrees of freedom (DOFs) for each wrapped articulation.
     * @return List of DOF path lists, one inner list per wrapped articulation.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply DOF paths.
     */
    std::vector<std::vector<std::string>> dofPaths() const;

    /**
     * @brief Return the type identifiers of all degrees of freedom (DOFs) in the articulations.
     * @return List of DOF type strings (e.g., @c "rotation", @c "translation").
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply DOF types.
     */
    std::vector<std::string> dofTypes() const;

    /**
     * @brief Return the total number of joints in the articulations.
     * @return Joint count shared by all wrapped articulations.
     */
    size_t numJoints() const;

    /**
     * @brief Return the names of all joints in the articulations.
     * @return List of joint name strings.
     */
    std::vector<std::string> jointNames() const;

    /**
     * @brief Return the USD paths of all joints for each wrapped articulation.
     * @return List of joint path lists, one inner list per wrapped articulation.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply joint paths.
     */
    std::vector<std::vector<std::string>> jointPaths() const;

    /**
     * @brief Return the type identifiers of all joints in the articulations.
     * @return List of joint type strings (e.g., @c "revolute", @c "prismatic").
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply joint types.
     */
    std::vector<std::string> jointTypes() const;

    /**
     * @brief Return the total number of links in the articulations.
     * @return Link count shared by all wrapped articulations.
     */
    size_t numLinks() const;

    /**
     * @brief Return the names of all links in the articulations.
     * @return List of link name strings.
     */
    std::vector<std::string> linkNames() const;

    /**
     * @brief Return the USD paths of all links for each wrapped articulation.
     * @return List of link path lists, one inner list per wrapped articulation.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply link paths.
     */
    std::vector<std::vector<std::string>> linkPaths() const;

    /**
     * @brief Return the number of collision shapes per wrapped articulation.
     * @return Count of collision shapes.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    size_t numShapes() const;

    /**
     * @brief Return the number of fixed tendons per wrapped articulation.
     * @return Count of fixed tendons.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    size_t numFixedTendons() const;

    /**
     * @brief Return the shape of the Jacobian matrix of a single articulation.
     * @details The shape depends on the number of links, the number of DOFs, and whether the
     *          articulation base is fixed:
     *          - Fixed base: @c (L-1, 6, D)
     *          - Floating base: @c (L, 6, D+6)
     *
     *          Each link contributes 6 rows representing its linear and angular motion along the
     *          three coordinate axes. For floating bases, the 6 extra columns correspond to the
     *          linear and angular degrees of freedom of the free root link.
     * @return Jacobian matrix shape as (rows, 6, columns).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<size_t, size_t, size_t> jacobianMatrixShape() const;

    /**
     * @brief Return the shape of the generalized mass matrix of a single articulation.
     * @details The shape depends on the number of DOFs and whether the articulation base is fixed:
     *          - Fixed base: @c (D, D)
     *          - Floating base: @c (D+6, D+6)
     * @return Mass matrix shape as (rows, columns).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<size_t, size_t> massMatrixShape() const;

    /**
     * @brief Return the zero-based indices of one or more DOFs by name.
     * @param[in] names Single DOF name or list of DOF names to look up.
     * @return Indices (dtype int32, shape @c (K,)) of the given DOF names, in input order. A name that occurs
     *         more than once among the DOFs resolves to its first occurrence.
     * @throws std::invalid_argument if a name is not a DOF name of the articulations.
     */
    array::Array getDofIndices(const std::variant<std::string, std::vector<std::string>>& names) const;

    /**
     * @brief Return the zero-based indices of one or more joints by name.
     * @param[in] names Single joint name or list of joint names to look up.
     * @return Indices (dtype int32, shape @c (K,)) of the given joint names, in input order. A name that occurs
     *         more than once among the joints resolves to its first occurrence.
     * @throws std::invalid_argument if a name is not a joint name of the articulations.
     */
    array::Array getJointIndices(const std::variant<std::string, std::vector<std::string>>& names) const;

    /**
     * @brief Return the zero-based indices of one or more links by name.
     * @param[in] names Single link name or list of link names to look up.
     * @return Indices (dtype int32, shape @c (K,)) of the given link names, in input order. A name that occurs
     *         more than once among the links resolves to its first occurrence.
     * @throws std::invalid_argument if a name is not a link name of the articulations.
     */
    array::Array getLinkIndices(const std::variant<std::string, std::vector<std::string>>& names) const;

    // -- DOF-related methods --

    /**
     * @brief Get the lower and upper position limits of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Two-element tuple: 1) lower limits, shape @c (N, D); 2) upper limits, shape @c (N, D).
     *         Angular DOF limits are in radians; prismatic DOF limits are in stage length units.
     */
    std::tuple<array::Array, array::Array> getDofLimits(const std::optional<array::Array>& indices = std::nullopt,
                                                        const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the lower and/or upper position limits of the selected DOFs.
     * @details
     * Angular DOF limits must be provided in radians; prismatic DOF limits in stage length units.
     * At least one of @p lowerLimits or @p upperLimits must be specified.
     * While PhysX simulates the articulation, it cannot bound a free axis, nor take non-finite or crossed limits on a
     * limited axis or a spherical joint's limits beyond pi: such a write fails with an INVALID_ARGUMENT status and
     * writes nothing. During a run, outside a participant, the write is a command that physics applies before its next
     * step: the call returns, and the refusal is counted as failed in the run's command statistics; the run logs the
     * first such failure of each attribute and status code.
     *
     * @param[in] lowerLimits Lower position limits, shape @c (N, D). If omitted, lower limits are unchanged.
     * @param[in] upperLimits Upper position limits, shape @c (N, D). If omitted, upper limits are unchanged.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices  Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws std::invalid_argument if both @p lowerLimits and @p upperLimits are omitted.
     */
    void setDofLimits(const std::optional<array::Array>& lowerLimits = std::nullopt,
                      const std::optional<array::Array>& upperLimits = std::nullopt,
                      const std::optional<array::Array>& indices = std::nullopt,
                      const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the friction properties of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Three-element tuple: 1) static friction efforts, shape @c (N, D);
     *         2) dynamic friction efforts, shape @c (N, D);
     *         3) viscous friction coefficients, shape @c (N, D).
     * @note Over a USD context, unconfigured axis friction values read as zero. This getter does not edit the stage.
     */
    std::tuple<array::Array, array::Array, array::Array> getDofFrictionProperties(
        const std::optional<array::Array>& indices = std::nullopt,
        const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the friction properties of the selected DOFs.
     * @details
     * At least one of the friction parameters must be specified. Unspecified values are left unchanged.
     * Over a USD context, this setter applies the @c PhysxJointAxisAPI schema (one instance per drive axis) to the
     * selected DOF joints that lack it and authors only the friction attributes that are given.
     *
     * @param[in] staticFrictions    Static friction efforts, shape @c (N, D). If omitted, unchanged.
     * @param[in] dynamicFrictions   Dynamic friction efforts, shape @c (N, D). If omitted, unchanged.
     * @param[in] viscousFrictions   Viscous friction coefficients, shape @c (N, D). If omitted, unchanged.
     * @param[in] indices            Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices         Indices of DOFs to process. If omitted, all DOFs are processed.
     *
     * @warning Static friction efforts must be greater than or equal to the corresponding dynamic
     *          friction efforts.
     * @throws std::invalid_argument if all of @p staticFrictions, @p dynamicFrictions and @p viscousFrictions are
     *         omitted.
     */
    void setDofFrictionProperties(const std::optional<array::Array>& staticFrictions = std::nullopt,
                                  const std::optional<array::Array>& dynamicFrictions = std::nullopt,
                                  const std::optional<array::Array>& viscousFrictions = std::nullopt,
                                  const std::optional<array::Array>& indices = std::nullopt,
                                  const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the drive model properties of the selected DOFs.
     * @details
     * These properties define the actuator performance envelope used by PhysX.
     *
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Three-element tuple: 1) speed-effort gradients, shape @c (N, D);
     *         2) maximum actuator velocities, shape @c (N, D);
     *         3) velocity-dependent resistances, shape @c (N, D).
     *         Over a USD context, DOFs without the @c PhysxDrivePerformanceEnvelopeAPI schema read as zero.
     */
    std::tuple<array::Array, array::Array, array::Array> getDofDriveModelProperties(
        const std::optional<array::Array>& indices = std::nullopt,
        const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the drive model properties of the selected DOFs.
     * @details
     * These properties define the actuator performance envelope used by PhysX.
     * At least one parameter must be specified; unspecified values are left unchanged.
     *
     * @param[in] speedEffortGradients        Speed-effort gradients, shape @c (N, D). If omitted, unchanged.
     * @param[in] maximumActuatorVelocities   Maximum actuator velocities, shape @c (N, D). If omitted, unchanged.
     * @param[in] velocityDependentResistances Velocity-dependent resistances, shape @c (N, D). If omitted, unchanged.
     * @param[in] indices                     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices                  Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws std::invalid_argument if all of @p speedEffortGradients, @p maximumActuatorVelocities and
     *         @p velocityDependentResistances are omitted.
     */
    void setDofDriveModelProperties(const std::optional<array::Array>& speedEffortGradients = std::nullopt,
                                    const std::optional<array::Array>& maximumActuatorVelocities = std::nullopt,
                                    const std::optional<array::Array>& velocityDependentResistances = std::nullopt,
                                    const std::optional<array::Array>& indices = std::nullopt,
                                    const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the armatures of the selected DOFs.
     * @details
     * Armatures are additional inertia-like terms added to each DOF to improve solver stability.
     *
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Armatures, shape @c (N, D).
     */
    array::Array getDofArmatures(const std::optional<array::Array>& indices = std::nullopt,
                                 const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the armatures of the selected DOFs.
     * @details
     * Armatures are additional inertia-like terms added to each DOF to improve solver stability.
     *
     * @param[in] armatures  Armatures, shape @c (N, D).
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     */
    void setDofArmatures(const array::Array& armatures,
                         const std::optional<array::Array>& indices = std::nullopt,
                         const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the drive types of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return List of drive type string lists, one inner list per wrapped prim, one entry per DOF.
     */
    std::vector<std::vector<std::string>> getDofDriveTypes(const std::optional<array::Array>& indices = std::nullopt,
                                                           const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the drive types of the selected DOFs.
     * @param[in] types      A single drive type string applied to all DOFs, or a per-prim per-DOF list.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context exposes drive types as read-only, as it does
     *         once a physics engine serves the articulation. Set drive types before the simulation starts.
     */
    void setDofDriveTypes(const std::variant<std::string, std::vector<std::vector<std::string>>>& types,
                          const std::optional<array::Array>& indices = std::nullopt,
                          const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the maximum velocity limits of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Maximum velocities, shape @c (N, D). Angular DOFs in rad/s, prismatic DOFs in stage length units per
     *         second.
     */
    array::Array getDofMaxVelocities(const std::optional<array::Array>& indices = std::nullopt,
                                     const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the maximum velocity limits of the selected DOFs.
     * @param[in] maxVelocities Maximum velocities, shape @c (N, D). Angular DOFs in rad/s, prismatic DOFs in stage
     *                          length units per second.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices    Indices of DOFs to process. If omitted, all DOFs are processed.
     */
    void setDofMaxVelocities(const array::Array& maxVelocities,
                             const std::optional<array::Array>& indices = std::nullopt,
                             const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the maximum effort limits of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Maximum efforts, shape @c (N, D). Angular DOFs in N·m, prismatic DOFs in N.
     */
    array::Array getDofMaxEfforts(const std::optional<array::Array>& indices = std::nullopt,
                                  const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the maximum effort limits of the selected DOFs.
     * @param[in] maxEfforts Maximum efforts, shape @c (N, D). Angular DOFs in N·m, prismatic DOFs in N.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     */
    void setDofMaxEfforts(const array::Array& maxEfforts,
                          const std::optional<array::Array>& indices = std::nullopt,
                          const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the drive gains (stiffness and damping) of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Two-element tuple: 1) stiffnesses, shape @c (N, D); 2) dampings, shape @c (N, D).
     */
    std::tuple<array::Array, array::Array> getDofGains(const std::optional<array::Array>& indices = std::nullopt,
                                                       const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the drive gains (stiffness and/or damping) of the selected DOFs.
     * @details
     * At least one of @p stiffnesses or @p dampings must be specified.
     *
     * @param[in] stiffnesses        Stiffness values, shape @c (N, D). If omitted, stiffnesses are unchanged.
     * @param[in] dampings           Damping values, shape @c (N, D). If omitted, dampings are unchanged.
     * @param[in] indices            Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices         Indices of DOFs to process. If omitted, all DOFs are processed.
     * @param[in] updateDefaultGains Whether to record the written gains as the gains that @ref switchDofControlMode
     *                               restores.
     * @throws std::invalid_argument if both @p stiffnesses and @p dampings are omitted.
     * @note When @p updateDefaultGains is @c true and no gains are recorded yet, the gains of all wrapped articulations
     *       and DOFs are first read through @ref getDofGains with no selection, before the write. Then each column the
     *       context accepts records the commanded values of the elements it writes, as soon as it is accepted, even
     *       if the other column is then refused. Nothing is read back after the write, so the record holds the
     *       commanded values, not the engine's (they differ when the engine clamps or converts a value), and a write
     *       physics applies at its next step is recorded at once. Elements this call does not write keep their
     *       earlier record: a change made by another object, another writer or a call with @p updateDefaultGains set
     *       to @c false is not picked up.
     */
    void setDofGains(const std::optional<array::Array>& stiffnesses = std::nullopt,
                     const std::optional<array::Array>& dampings = std::nullopt,
                     const std::optional<array::Array>& indices = std::nullopt,
                     const std::optional<array::Array>& dofIndices = std::nullopt,
                     bool updateDefaultGains = true);

    /**
     * @brief Switch the drive control mode of the selected DOFs.
     * @details
     * Sets the drive gains of the selected DOFs from the recorded gains:
     * - @c "position": recorded stiffnesses and recorded dampings.
     * - @c "velocity": zero stiffnesses and recorded dampings.
     * - @c "effort": zero stiffnesses and zero dampings.
     *
     * The recorded gains are those that @ref setDofGains calls with @p updateDefaultGains set to @c true recorded,
     * each for the elements it wrote; if none are recorded yet, the first mode switch reads and records the current
     * gains. Switching does not change the recorded gains.
     *
     * @param[in] mode       Control mode to activate: @c "position", @c "velocity" or @c "effort".
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws std::invalid_argument if @p mode is not one of the supported modes.
     * @note The first call (when no gains are recorded yet) reads the gains through @ref getDofGains with no
     *       selection.
     */
    void switchDofControlMode(const std::string& mode,
                              const std::optional<array::Array>& indices = std::nullopt,
                              const std::optional<array::Array>& dofIndices = std::nullopt);

    // -- DOF targets --

    /**
     * @brief Get the current position targets of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Position targets, shape @c (N, D). Angular DOFs in radians, prismatic DOFs in stage length units.
     */
    array::Array getDofPositionTargets(const std::optional<array::Array>& indices = std::nullopt,
                                       const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the desired position targets of the selected DOFs.
     * @details
     * Sets the drive target positions; the simulation may take several steps to reach them
     * depending on the DOFs' stiffness and damping values.
     *
     * @param[in] positions  Position targets, shape @c (N, D). Angular DOFs in radians,
     *                       prismatic DOFs in stage length units.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     */
    void setDofPositionTargets(const array::Array& positions,
                               const std::optional<array::Array>& indices = std::nullopt,
                               const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the current velocity targets of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Velocity targets, shape @c (N, D). Angular DOFs in rad/s, prismatic DOFs in stage length units per
     *         second.
     */
    array::Array getDofVelocityTargets(const std::optional<array::Array>& indices = std::nullopt,
                                       const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the desired velocity targets of the selected DOFs.
     * @details
     * Sets the drive target velocities; the simulation may take several steps to reach them
     * depending on the DOFs' damping values.
     *
     * @param[in] velocities Velocity targets, shape @c (N, D). Angular DOFs in rad/s,
     *                       prismatic DOFs in stage length units per second.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     */
    void setDofVelocityTargets(const array::Array& velocities,
                               const std::optional<array::Array>& indices = std::nullopt,
                               const std::optional<array::Array>& dofIndices = std::nullopt) const;

    // -- DOF state --

    /**
     * @brief Get the positions of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Positions, shape @c (N, D). Angular DOFs in radians, prismatic DOFs in stage length units.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofPositions(const std::optional<array::Array>& indices = std::nullopt,
                                 const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the positions of the selected DOFs, teleporting them.
     * @param[in] positions  Positions, shape @c (N, D). Angular DOFs in radians, prismatic DOFs in stage length
     *                       units.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setDofPositions(const array::Array& positions,
                         const std::optional<array::Array>& indices = std::nullopt,
                         const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the velocities of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Velocities, shape @c (N, D). Angular DOFs in rad/s, prismatic DOFs in stage length units per second.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofVelocities(const std::optional<array::Array>& indices = std::nullopt,
                                  const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the velocities of the selected DOFs.
     * @param[in] velocities Velocities, shape @c (N, D). Angular DOFs in rad/s, prismatic DOFs in stage length
     *                       units per second.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setDofVelocities(const array::Array& velocities,
                          const std::optional<array::Array>& indices = std::nullopt,
                          const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the actuation efforts of the selected DOFs.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Actuation efforts, shape @c (N, D). Angular DOFs in N·m, prismatic DOFs in N.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofEfforts(const std::optional<array::Array>& indices = std::nullopt,
                               const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Set the actuation efforts of the selected DOFs.
     * @param[in] efforts    Actuation efforts, shape @c (N, D). Angular DOFs in N·m, prismatic DOFs in N.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setDofEfforts(const array::Array& efforts,
                       const std::optional<array::Array>& indices = std::nullopt,
                       const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the projected joint forces of the selected DOFs.
     * @details These are the incoming joint forces of the links projected onto the motion direction,
     *          that is, the active component of the force.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of DOFs to process. If omitted, all DOFs are processed.
     * @return Projected joint forces, shape @c (N, D).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofProjectedJointForces(const std::optional<array::Array>& indices = std::nullopt,
                                            const std::optional<array::Array>& dofIndices = std::nullopt) const;

    // -- Root state --

    /**
     * @brief Get the world-frame poses (positions and orientations) of the selected prims.
     * @details Reads the world poses supplied by the context for the selected articulations.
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
     *          The context updates the supplied components of the world poses for the selected articulations.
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
     * @brief Get the world-frame velocities of the root links of the selected articulations.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return A pair of (linear velocities, angular velocities), both with shape @c (N, 3), in stage length units
     *         per second and rad/s respectively.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<array::Array, array::Array> getVelocities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the world-frame velocities of the root links of the selected articulations.
     * @details At least one of @p linearVelocities or @p angularVelocities must be provided.
     * @param[in] linearVelocities  Linear velocities in stage length units per second, shape @c (N, 3). Optional.
     * @param[in] angularVelocities Angular velocities in rad/s, shape @c (N, 3). Optional.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p linearVelocities and @p angularVelocities are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setVelocities(const std::optional<array::Array>& linearVelocities = std::nullopt,
                       const std::optional<array::Array>& angularVelocities = std::nullopt,
                       const std::optional<array::Array>& indices = std::nullopt) const;

    // -- Link-related methods --

    /**
     * @brief Get the world-frame poses of the selected links.
     * @param[in] indices        Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices    Indices of links to process. If omitted, all links are processed.
     * @param[in] rotationFormat Component order of the returned quaternions: @c "xyzw" or @c "wxyz".
     * @return A pair of (positions, orientations). Positions have shape @c (N, L, 3); orientations are quaternions
     *         in @p rotationFormat order with shape @c (N, L, 4).
     * @throws std::invalid_argument if @p rotationFormat is neither @c "xyzw" nor @c "wxyz".
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<array::Array, array::Array> getLinkWorldPoses(const std::optional<array::Array>& indices = std::nullopt,
                                                             const std::optional<array::Array>& linkIndices = std::nullopt,
                                                             const std::string& rotationFormat = "xyzw") const;

    /**
     * @brief Get the incoming joint forces and torques of the selected links.
     * @details In a kinematic tree each link has a single incoming joint. This method reports the
     *          total 6D force/torque transmitted through that joint under external loads.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @return A pair of (forces, torques), both with shape @c (N, L, 3).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<array::Array, array::Array> getLinkIncomingJointForces(
        const std::optional<array::Array>& indices = std::nullopt,
        const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Get the centers of mass of the selected links, expressed in their local frames.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @return A pair of (positions, orientations). Positions have shape @c (N, L, 3); orientations are quaternions
     *         @c xyzw with shape @c (N, L, 4).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<array::Array, array::Array> getLinkComs(const std::optional<array::Array>& indices = std::nullopt,
                                                       const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Set the centers of mass of the selected links, expressed in their local frames.
     * @details At least one of @p positions or @p orientations must be provided.
     * @param[in] positions    Center-of-mass positions, shape @c (N, L, 3). Optional.
     * @param[in] orientations Center-of-mass orientations as quaternions @c xyzw, shape @c (N, L, 4). Optional.
     * @param[in] indices      Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices  Indices of links to process. If omitted, all links are processed.
     * @throws std::invalid_argument if both @p positions and @p orientations are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setLinkComs(const std::optional<array::Array>& positions = std::nullopt,
                     const std::optional<array::Array>& orientations = std::nullopt,
                     const std::optional<array::Array>& indices = std::nullopt,
                     const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Get the inertia tensors of the selected links, expressed in their center-of-mass frames.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @param[in] inverse     If @c true, returns inverse inertia tensors instead of inertia tensors.
     * @return Flattened row-major 3x3 inertia tensors, shape @c (N, L, 9).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getLinkInertias(const std::optional<array::Array>& indices = std::nullopt,
                                 const std::optional<array::Array>& linkIndices = std::nullopt,
                                 bool inverse = false) const;

    /**
     * @brief Set the inertia tensors of the selected links, expressed in their center-of-mass frames.
     * @param[in] inertias    Flattened row-major 3x3 inertia tensors, shape @c (N, L, 9).
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setLinkInertias(const array::Array& inertias,
                         const std::optional<array::Array>& indices = std::nullopt,
                         const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Get the masses of the selected links.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @param[in] inverse     If @c true, returns inverse masses (1/mass) instead of masses.
     * @return Masses in kg or inverse masses in 1/kg, shape @c (N, L).
     * @note Reading link masses leaves the USD stage unchanged.
     */
    array::Array getLinkMasses(const std::optional<array::Array>& indices = std::nullopt,
                               const std::optional<array::Array>& linkIndices = std::nullopt,
                               bool inverse = false) const;

    /**
     * @brief Set the masses of the selected links.
     * @param[in] masses      Masses in kg, shape @c (N, L).
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     */
    void setLinkMasses(const array::Array& masses,
                       const std::optional<array::Array>& indices = std::nullopt,
                       const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Get the gravity-enabled flags of the selected links.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     * @return Boolean flags indicating whether gravity is enabled, shape @c (N, L).
     */
    array::Array getLinkEnabledGravities(const std::optional<array::Array>& indices = std::nullopt,
                                         const std::optional<array::Array>& linkIndices = std::nullopt) const;

    /**
     * @brief Enable or disable gravity on the selected links.
     * @param[in] enabled     Boolean flags, shape @c (N, L). @c true to enable gravity, @c false to disable.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] linkIndices Indices of links to process. If omitted, all links are processed.
     */
    void setLinkEnabledGravities(const array::Array& enabled,
                                 const std::optional<array::Array>& indices = std::nullopt,
                                 const std::optional<array::Array>& linkIndices = std::nullopt) const;

    // -- Dynamics --

    /**
     * @brief Get the Jacobian matrices of the selected articulations.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Jacobian matrices, with the leading dimension @c N followed by the per-articulation
     *         Jacobian matrix shape.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     * @see jacobianMatrixShape
     */
    array::Array getJacobianMatrices(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the generalized mass matrices of the selected articulations.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Mass matrices, with the leading dimension @c N followed by the per-articulation
     *         mass matrix shape.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     * @see massMatrixShape
     */
    array::Array getMassMatrices(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the Coriolis and centrifugal compensation forces of the selected articulations.
     * @details These are the DOF forces required to counteract the Coriolis and centrifugal forces
     *          for the current articulation state.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of generalized coordinates to process. If omitted, all are processed.
     * @return Compensation forces. Shape is @c (N, D) for a fixed articulation base, and @c (N, D+6) for a
     *         floating base, where the extra components are the forces acting on the root link.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofCoriolisAndCentrifugalCompensationForces(
        const std::optional<array::Array>& indices = std::nullopt,
        const std::optional<array::Array>& dofIndices = std::nullopt) const;

    /**
     * @brief Get the gravity compensation forces of the selected articulations.
     * @details These are the DOF forces required to counteract gravity for the current articulation pose.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] dofIndices Indices of generalized coordinates to process. If omitted, all are processed.
     * @return Compensation forces. Shape is @c (N, D) for a fixed articulation base, and @c (N, D+6) for a
     *         floating base, where the extra components are the forces acting on the root link.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getDofGravityCompensationForces(const std::optional<array::Array>& indices = std::nullopt,
                                                 const std::optional<array::Array>& dofIndices = std::nullopt) const;

    // -- Fixed tendons --

    /**
     * @brief Get the stiffnesses of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return Stiffnesses, shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getFixedTendonStiffnesses(const std::optional<array::Array>& indices = std::nullopt,
                                           const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Get the dampings of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return Dampings, shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getFixedTendonDampings(const std::optional<array::Array>& indices = std::nullopt,
                                        const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Get the limit stiffnesses of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return Limit stiffnesses, shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getFixedTendonLimitStiffnesses(const std::optional<array::Array>& indices = std::nullopt,
                                                const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Get the length limits of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return A pair of (lower limits, upper limits), both with shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    std::tuple<array::Array, array::Array> getFixedTendonLimits(
        const std::optional<array::Array>& indices = std::nullopt,
        const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Get the rest lengths of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return Rest lengths, shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getFixedTendonRestLengths(const std::optional<array::Array>& indices = std::nullopt,
                                           const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Get the length offsets of the selected fixed tendons.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices Indices of tendons to process. If omitted, all tendons are processed.
     * @return Offsets, shape @c (N, T).
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    array::Array getFixedTendonOffsets(const std::optional<array::Array>& indices = std::nullopt,
                                       const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    /**
     * @brief Set the properties of the selected fixed tendons.
     * @details At least one of the tendon properties must be provided; undefined ones are unchanged.
     * @param[in] stiffnesses      Stiffnesses, shape @c (N, T). Optional.
     * @param[in] dampings         Dampings, shape @c (N, T). Optional.
     * @param[in] limitStiffnesses Limit stiffnesses, shape @c (N, T). Optional.
     * @param[in] lowerLimits      Lower length limits, shape @c (N, T). Optional.
     * @param[in] upperLimits      Upper length limits, shape @c (N, T). Optional.
     * @param[in] restLengths      Rest lengths, shape @c (N, T). Optional.
     * @param[in] offsets          Length offsets, shape @c (N, T). Optional.
     * @param[in] indices          Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] tendonIndices    Indices of tendons to process. If omitted, all tendons are processed.
     * @throws std::invalid_argument if all tendon properties are undefined.
     * @throws isaacsim::common::interfaces::StatusError if the context cannot supply the requested field.
     */
    void setFixedTendonProperties(const std::optional<array::Array>& stiffnesses = std::nullopt,
                                  const std::optional<array::Array>& dampings = std::nullopt,
                                  const std::optional<array::Array>& limitStiffnesses = std::nullopt,
                                  const std::optional<array::Array>& lowerLimits = std::nullopt,
                                  const std::optional<array::Array>& upperLimits = std::nullopt,
                                  const std::optional<array::Array>& restLengths = std::nullopt,
                                  const std::optional<array::Array>& offsets = std::nullopt,
                                  const std::optional<array::Array>& indices = std::nullopt,
                                  const std::optional<array::Array>& tendonIndices = std::nullopt) const;

    // -- PhysX-specific methods --

    /**
     * @brief Get the PhysX solver iteration counts for the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Two-element tuple: 1) position iteration counts, shape @c (N, 1);
     *         2) velocity iteration counts, shape @c (N, 1).
     */
    std::tuple<array::Array, array::Array> getSolverIterationCounts(
        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the PhysX solver iteration counts for the selected prims.
     * @details
     * Higher iteration counts improve simulation accuracy at the cost of performance.
     * At least one of @p positionCounts or @p velocityCounts must be specified.
     *
     * @param[in] positionCounts  Position solver iteration counts, shape @c (N, 1). If omitted, unchanged.
     * @param[in] velocityCounts  Velocity solver iteration counts, shape @c (N, 1). If omitted, unchanged.
     * @param[in] indices         Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if both @p positionCounts and @p velocityCounts are omitted.
     */
    void setSolverIterationCounts(const std::optional<array::Array>& positionCounts = std::nullopt,
                                  const std::optional<array::Array>& velocityCounts = std::nullopt,
                                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the stabilization thresholds of the selected prims.
     * @details
     * The stabilization threshold controls the energy level below which PhysX applies
     * position-based stabilization to help reduce jitter on resting articulations.
     *
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Stabilization thresholds, shape @c (N, 1).
     */
    array::Array getStabilizationThresholds(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the stabilization thresholds of the selected prims.
     * @details
     * The stabilization threshold controls the energy level below which PhysX applies
     * position-based stabilization to help reduce jitter on resting articulations.
     *
     * @param[in] thresholds Stabilization thresholds, shape @c (N, 1).
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setStabilizationThresholds(const array::Array& thresholds,
                                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the self-collision enabled flags of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Boolean flags indicating whether self-collision is enabled, shape @c (N, 1).
     */
    array::Array getEnabledSelfCollisions(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Enable or disable self-collision for the selected prims.
     * @param[in] enabled Boolean flags, shape @c (N, 1). @c true to enable, @c false to disable.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setEnabledSelfCollisions(const array::Array& enabled,
                                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the sleep thresholds of the selected prims.
     * @details
     * An articulation is put to sleep by the solver when its kinetic energy per unit mass
     * falls below this threshold.
     *
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Sleep thresholds, shape @c (N, 1).
     */
    array::Array getSleepThresholds(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the sleep thresholds of the selected prims.
     * @details
     * An articulation is put to sleep by the solver when its kinetic energy per unit mass
     * falls below this threshold.
     *
     * @param[in] thresholds Sleep thresholds, shape @c (N, 1).
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setSleepThresholds(const array::Array& thresholds,
                            const std::optional<array::Array>& indices = std::nullopt) const;

private:
    /**
     * @brief Read a (N, C, ...) articulation field, selecting the given columns.
     * @param[in] name          Articulation field name, such as @c "dof-stiffnesses".
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] columnIndices Columns (DOFs, links or tendons) to select. If omitted, all columns are returned.
     * @param[in] label         Name of the indexed elements, used in error messages.
     * @return Buffer of shape @c (N, M, ...), where @c M is the number of selected columns.
     * @throws std::out_of_range if a column index is out of range.
     */
    array::Array _readColumns(const std::string& name,
                              const std::optional<array::Array>& indices,
                              const std::optional<array::Array>& columnIndices,
                              const std::string& label) const;
    /**
     * @brief Write the given columns of a (N, C, ...) articulation field, keeping the others.
     * @param[in] name          Articulation field name, such as @c "dof-stiffnesses".
     * @param[in] values        Values to write, broadcast to the selected rows and columns.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] columnIndices Columns (DOFs, links or tendons) to write. If omitted, all columns are written.
     * @param[in] label         Name of the indexed elements, used in error messages.
     * @throws std::invalid_argument if @p values cannot be broadcast to the selection.
     * @throws std::out_of_range if a column index is out of range.
     */
    void _writeColumns(const std::string& name,
                       const array::Array& values,
                       const std::optional<array::Array>& indices,
                       const std::optional<array::Array>& columnIndices,
                       const std::string& label) const;
    /**
     * @brief Overwrite the defined components (axis 2) of the given columns of a (N, C, K) articulation field.
     * @param[in] name          Articulation field name, such as @c "dof-friction-properties".
     * @param[in] components    One optional value array per component. Omitted components keep their values.
     * @param[in] indices       Indices of prims to process. If omitted, all wrapped prims are processed.
     * @param[in] columnIndices Columns (DOFs, links or tendons) to write. If omitted, all columns are written.
     * @param[in] label         Name of the indexed elements, used in error messages.
     * @throws std::invalid_argument if a component cannot be broadcast to the selection.
     * @throws std::out_of_range if a column index is out of range.
     */
    void _writeComponents(const std::string& name,
                          const std::vector<std::optional<array::Array>>& components,
                          const std::optional<array::Array>& indices,
                          const std::optional<array::Array>& columnIndices,
                          const std::string& label) const;

    /** @brief Writes selected columns or components and preserves unselected elements at their source. */
    void _writeSelection(const std::string& name,
                         const std::vector<std::optional<array::Array>>& values,
                         const std::optional<array::Array>& indices,
                         const std::optional<array::Array>& columnIndices,
                         const std::string& label,
                         bool byComponent) const;

    /** @brief Records the gains read through @ref getDofGains with no selection, for each gain not yet recorded. */
    void _recordGainsIfMissing();

    /** @brief Stiffnesses of all articulations and DOFs that @ref switchDofControlMode restores, once recorded. */
    std::optional<array::Array> m_defaultDofStiffnesses;
    /** @brief Dampings of all articulations and DOFs that @ref switchDofControlMode restores, once recorded. */
    std::optional<array::Array> m_defaultDofDampings;
};

} // namespace physics
} // namespace prims
} // namespace client
} // namespace isaacsim
