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

/**
 * @file
 * @brief Declares the joint state sample that an articulation reports, and the check that the joint state sensor
 * applies to it.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>

#include <cstddef>
#include <optional>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief The state of the degrees of freedom (DOFs) of one articulation at one sample, as the engine reports it.
 * @details
 * Each member is an Array shaped `(D,)`, where D is the number of DOFs, in articulation order. A revolute DOF is in
 * radians, with efforts in N·m, and a prismatic DOF in meters, with efforts in N, as the engine reports them on a
 * simulation stage, which is in meters and kilograms. A sample has no efforts where the engine does not serve projected
 * joint forces.
 */
struct JointStateSample
{
    common::array::Array positions; ///< Position of each DOF.
    common::array::Array velocities; ///< Velocity of each DOF.
    /// Applied effort of each DOF (projected joint force), in N·m or N, if the engine serves it.
    std::optional<common::array::Array> efforts;

    /**
     * @brief Checks that the sample can be used, as the joint state sensor does.
     * @details Each member is checked with allFinite(), which copies it to the host.
     *
     * @param[in] dofCount Number of DOFs of the articulation.
     * @return True if each member that has a value holds exactly @p dofCount elements and every element is finite.
     */
    bool isUsable(std::size_t dofCount) const
    {
        const auto usable = [&](const common::array::Array& values)
        { return values.size() == dofCount && allFinite(values); };
        return usable(positions) && usable(velocities) && (!efforts || usable(*efforts));
    }
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
