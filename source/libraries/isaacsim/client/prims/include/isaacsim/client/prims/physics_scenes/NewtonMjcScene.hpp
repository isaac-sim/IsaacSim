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

#include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace physics_scenes
{

/**
 * @class NewtonMjcScene
 * @brief Wrapper over one or more USD Physics Scene prims configured for the Newton MuJoCo solver.
 * @details
 * Extends PhysicsScene with the integrator, solver and medium settings declared by the
 * @c MjcSceneAPI schema, which @c define applies to every defined prim on top of the schemas
 * applied by the base class.
 *
 * The MuJoCo schema spells three solver-agnostic settings its own way: the delta time (@c mjc:option:timestep), the
 * step frequency derived from it, and the maximum solver iterations (@c mjc:option:iterations). The accessors of
 * those settings write both spellings, so the Newton attributes stay in sync, and read the MuJoCo one.
 *
 * @note Applying @c MjcSceneAPI requires the MuJoCo USD schemas to be registered in the running
 *       process before it first queries the USD schema registry. @c define throws if they are not.
 */
class ISAACSIM_CLIENT_PRIMS_API NewtonMjcScene : public PhysicsScene
{
public:
    /**
     * @brief Construct a NewtonMjcScene wrapper over existing prims.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to existing USD Physics Scene prims. May include regular
     *                  expressions that are expanded against the context.
     * @throws std::runtime_error if a path does not correspond to an existing USD Physics Scene prim.
     */
    NewtonMjcScene(std::shared_ptr<interfaces::IContext> context, const interfaces::Paths& paths);
    ~NewtonMjcScene() override = default;

    /**
     * @brief Define new USD Physics Scene prims, apply the @c NewtonSceneAPI and @c MjcSceneAPI schemas to them, and
     *        wrap them.
     * @param[in] context Simulation context retained by the wrapper.
     * @param[in] paths Single path or list of paths to non-existing prims.
     * @return Wrapper over the defined prims.
     * @throws std::runtime_error if a path corresponds to an existing prim or is invalid.
     * @throws interfaces::StatusError if the MuJoCo USD schemas are not registered. The Physics Scene prims are
     *         already defined, with @c NewtonSceneAPI applied, when this is thrown.
     */
    static NewtonMjcScene define(const std::shared_ptr<interfaces::IContext>& context, const interfaces::Paths& paths);

    /**
     * @brief Set the MuJoCo delta times (DT) of the selected prims.
     * @details Calls @ref PhysicsScene::setDeltaTimes, which validates the delta times and writes
     *          @c newton:timeStepsPerSecond, then writes the @c mjc:option:timestep attribute.
     * @param[in] deltaTimes Delta times in seconds (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a delta time is outside the range @c (0.0, 1.0], or is so
     *         small that its step frequency does not fit in a 32-bit integer.
     */
    void setDeltaTimes(const array::Array& deltaTimes, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the MuJoCo delta times (DT) of the selected prims.
     * @details Reports the @c mjc:option:timestep attribute. If any selected prim no longer has the
     *          @c MjcSceneAPI schema applied, @ref PhysicsScene::getDeltaTimes is reported for the whole
     *          selection instead.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Delta times in seconds (dtype float64, shape @c (N,1)).
     */
    array::Array getDeltaTimes(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the MuJoCo step frequencies of the selected prims.
     * @details Calls @ref PhysicsScene::setTimeStepsPerSecond, which validates the frequencies and writes
     *          @c newton:timeStepsPerSecond, then writes the @c mjc:option:timestep attribute as
     *          @c 1/timeStepsPerSecond.
     * @param[in] timeStepsPerSecond Step frequencies in hertz (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices            Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a step frequency is not an integer in the range @c [1, 2147483647].
     */
    void setTimeStepsPerSecond(const array::Array& timeStepsPerSecond,
                               const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the MuJoCo step frequencies of the selected prims.
     * @details Derives the frequency from the @c mjc:option:timestep attribute, rounding @c 1/dt to the nearest
     *          integer. If any selected prim no longer has the @c MjcSceneAPI schema applied,
     *          @ref PhysicsScene::getTimeStepsPerSecond is reported for the whole selection instead.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Step frequencies in hertz (dtype int32, shape @c (N,1)). A delta time that is not positive, or
     *         longer than 2 s (rounding to under 1 Hz), gives @c 0.
     * @warning Due to the rounding of values in the *delta-time* (floating point) --
     *          *time-steps-per-second* (integer) conversion process, the step frequency reported by
     *          this method may not be exactly the one passed to @ref setTimeStepsPerSecond, and the
     *          delta time reported by @ref getDeltaTimes may not be exactly @c 1/timeStepsPerSecond.
     */
    array::Array getTimeStepsPerSecond(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the maximum numbers of constraint solver iterations of the selected prims.
     * @details Calls @ref PhysicsScene::setMaxSolverIterations, which writes @c newton:maxSolverIterations, then
     *          writes the @c mjc:option:iterations attribute. MuJoCo has no solver-default sentinel, so the base
     *          class's @c -1 is rejected.
     * @param[in] iterations Iteration counts (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if an iteration count is negative or not an integer.
     * @note Like the timing accessors, these methods hide rather than override the base ones: calling
     *       @c setMaxSolverIterations through a @c PhysicsScene reference writes only @c newton:maxSolverIterations,
     *       which leaves @c mjc:option:iterations, and so this getter, unchanged.
     */
    void setMaxSolverIterations(const array::Array& iterations,
                                const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the maximum numbers of constraint solver iterations of the selected prims.
     * @details Reports the @c mjc:option:iterations attribute. If any selected prim no longer has the
     *          @c MjcSceneAPI schema applied, @ref PhysicsScene::getMaxSolverIterations is reported for the whole
     *          selection instead.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Iteration counts (dtype int32, shape @c (N,1)).
     */
    array::Array getMaxSolverIterations(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the numerical integrators of the selected prims.
     * @param[in] integrators Integrator token, one of @c "euler", @c "rk4", @c "implicit" or
     *                        @c "implicitfast". A single string is applied to every selected prim.
     * @param[in] indices     Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a token is not a supported integrator.
     */
    void setIntegrators(const std::variant<std::string, std::vector<std::string>>& integrators,
                        const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the numerical integrators of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Integrator tokens, one per selected prim.
     */
    std::vector<std::string> getIntegrators(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the constraint solver algorithms of the selected prims.
     * @param[in] solvers Solver token, one of @c "pgs", @c "cg" or @c "newton". A single string is
     *                    applied to every selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a token is not a supported solver.
     */
    void setSolvers(const std::variant<std::string, std::vector<std::string>>& solvers,
                    const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the constraint solver algorithms of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Solver tokens, one per selected prim.
     */
    std::vector<std::string> getSolvers(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the friction cone types of the selected prims.
     * @param[in] cones   Cone token, either @c "pyramidal" or @c "elliptic". A single string is
     *                    applied to every selected prim.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a token is not a supported friction cone type.
     */
    void setCones(const std::variant<std::string, std::vector<std::string>>& cones,
                  const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the friction cone types of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Cone tokens, one per selected prim.
     */
    std::vector<std::string> getCones(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the constraint Jacobian types of the selected prims.
     * @param[in] jacobians Jacobian token, one of @c "auto", @c "dense" or @c "sparse". A single
     *                      string is applied to every selected prim.
     * @param[in] indices   Indices of prims to process. If omitted, all wrapped prims are processed.
     * @throws std::invalid_argument if a token is not a supported Jacobian type.
     */
    void setJacobians(const std::variant<std::string, std::vector<std::string>>& jacobians,
                      const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the constraint Jacobian types of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Jacobian tokens, one per selected prim.
     */
    std::vector<std::string> getJacobians(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the solver tolerances for early termination of the selected prims.
     * @param[in] tolerances Tolerance thresholds (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices    Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setTolerances(const array::Array& tolerances, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the solver tolerances for early termination of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Tolerance thresholds (shape @c (N,1)).
     */
    array::Array getTolerances(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the impedance ratios of the selected prims.
     * @details The ratio of frictional-to-normal constraint impedance. Takes effect only for
     *          elliptic friction cones.
     * @param[in] impedanceRatios Impedance ratios (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices         Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setImpedanceRatios(const array::Array& impedanceRatios,
                            const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the impedance ratios of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Impedance ratios (shape @c (N,1)).
     */
    array::Array getImpedanceRatios(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the wind velocity vectors of the selected prims.
     * @param[in] winds   Velocity vectors of the medium (shape @c (N,3)). Broadcast rules apply.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setWinds(const array::Array& winds, const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the wind velocity vectors of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Velocity vectors of the medium (shape @c (N,3)).
     */
    array::Array getWinds(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the densities of the medium (such as air) that surrounds the bodies of the selected prims.
     * @param[in] mediumDensities Densities of the medium (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices         Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setMediumDensities(const array::Array& mediumDensities,
                            const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the densities of the medium that surrounds the bodies of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Densities of the medium (shape @c (N,1)).
     */
    array::Array getMediumDensities(const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Set the viscosities of the medium (such as air) that surrounds the bodies of the selected prims.
     * @param[in] mediumViscosities Viscosities of the medium (shape @c (N,1)). Broadcast rules apply.
     * @param[in] indices           Indices of prims to process. If omitted, all wrapped prims are processed.
     */
    void setMediumViscosities(const array::Array& mediumViscosities,
                              const std::optional<array::Array>& indices = std::nullopt) const;

    /**
     * @brief Get the viscosities of the medium that surrounds the bodies of the selected prims.
     * @param[in] indices Indices of prims to process. If omitted, all wrapped prims are processed.
     * @return Viscosities of the medium (shape @c (N,1)).
     */
    array::Array getMediumViscosities(const std::optional<array::Array>& indices = std::nullopt) const;
};

} // namespace physics_scenes
} // namespace prims
} // namespace client
} // namespace isaacsim
