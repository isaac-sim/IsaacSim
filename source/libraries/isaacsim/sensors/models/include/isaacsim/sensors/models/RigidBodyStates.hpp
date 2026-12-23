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
 * @brief Checks and derived quantities on the rigid-body states a measurement model reads.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief Checks that every element of an array is finite.
 *
 * @param[in] values Array to check.
 * @return True if no element is NaN or infinite.
 */
inline bool allFinite(const common::array::Array& values)
{
    const std::vector<double> elements = values.flatten().get<std::vector<double>>();
    return std::all_of(elements.begin(), elements.end(), [](double v) { return std::isfinite(v); });
}

/**
 * @brief Checks that a rigid body state can be used.
 *
 * @param[in] state State to check.
 * @return True if every component is finite and the orientation is a quaternion with four elements and a nonzero
 * length.
 */
inline bool isUsable(const RigidBodyState& state)
{
    if (!allFinite(state.orientation) || !allFinite(state.linearVelocity) || !allFinite(state.angularVelocity) ||
        !allFinite(state.linearAcceleration))
    {
        return false;
    }
    const std::vector<double> q = state.orientation.flatten().get<std::vector<double>>();
    return q.size() == 4 && q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3] > 0.0;
}

/**
 * @brief Computes what an accelerometer measures, in the world frame.
 *
 * @param[in] acceleration World-frame linear acceleration of the body, shaped `(3,)`, in m/s^2. It includes gravity.
 * @param[in] gravity World gravity vector, shaped `(3,)`, in m/s^2. A zero vector means no gravity.
 * @return The acceleration of the body less gravity, shaped `(3,)`, in m/s^2.
 */
inline common::array::Array specificForce(const common::array::Array& acceleration, const common::array::Array& gravity)
{
    return acceleration - gravity;
}

} // namespace models
} // namespace sensors
} // namespace isaacsim
