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
 * @brief Declares RigidBodyState, the state of a rigid body that a measurement model reads.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>

#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief Creates a float64 vector.
 *
 * @param[in] x First component.
 * @param[in] y Second component.
 * @param[in] z Third component.
 * @return An array shaped `(3,)` that holds the components.
 */
inline common::array::Array vec3(double x, double y, double z)
{
    return common::array::Array(std::vector<double>{ x, y, z });
}

/**
 * @brief Creates a float64 quaternion in (x, y, z, w) order.
 *
 * @param[in] x First imaginary component.
 * @param[in] y Second imaginary component.
 * @param[in] z Third imaginary component.
 * @param[in] w Real component.
 * @return An array shaped `(4,)` that holds the components.
 */
inline common::array::Array quat(double x, double y, double z, double w)
{
    return common::array::Array(std::vector<double>{ x, y, z, w });
}

/** @brief The state of a rigid body at one instant, in SI units and the world frame. */
struct RigidBodyState
{
    common::array::Array orientation = quat(0.0, 0.0, 0.0, 1.0); ///< Body-to-world rotation. Need not be normalized.
    common::array::Array linearVelocity = vec3(0.0, 0.0, 0.0); ///< m/s
    common::array::Array angularVelocity = vec3(0.0, 0.0, 0.0); ///< rad/s
    /**
     * Linear acceleration as the physics engine reports it, in m/s^2. It includes gravity: a body in free fall reports
     * the gravity vector, and a body at rest reports zero.
     */
    common::array::Array linearAcceleration = vec3(0.0, 0.0, 0.0);
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
