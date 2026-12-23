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
 * @brief Declares ImuModel, the ideal IMU, and ImuSample, the outputs that an IMU reports for one sample.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/Export.h>
#include <isaacsim/sensors/models/RigidBodyState.hpp>

#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief One IMU sample, with the outputs of the IsaacImuSensor contract.
 * @details
 * Each output is a float64 Array shaped `(3,)`. The orientation is a float64 Array shaped `(4,)`. The vectors are in
 * the sensor frame, which is the frame of the rigid body.
 */
struct ImuSample
{
    common::array::Array specificForce = vec3(0.0, 0.0, 0.0); ///< SpecificForce: a - g, m/s^2.
    common::array::Array coordinateAcceleration = vec3(0.0, 0.0, 0.0); ///< CoordinateAcceleration: a, m/s^2.
    common::array::Array angularVelocity = vec3(0.0, 0.0, 0.0); ///< AngularVelocity, rad/s.
    /// Orientation: the body-to-world unit quaternion, in (x, y, z, w) order as common::math takes it. The default is
    /// the identity.
    common::array::Array orientation = quat(0.0, 0.0, 0.0, 1.0);
};

/**
 * @brief An ideal IMU at the origin of a rigid body, with no noise, bias or latency.
 * @details
 * The model has no state. A sample depends only on one body state.
 */
class ISAACSIM_SENSORS_MODELS_API ImuModel
{
public:
    /**
     * @brief Creates a model for a world with a given gravity.
     * @param[in] gravity World gravity vector in m/s^2, a float64 Array shaped `(3,)`.
     */
    explicit ImuModel(common::array::Array gravity) : m_gravity(std::move(gravity))
    {
    }

    /**
     * @brief Computes the IMU sample for a body state.
     * @details
     * The IMU is at the origin of the body and has the axes of the body. The linear acceleration of the state is the
     * acceleration that the engine reports for the body. The model adds no lever-arm term for a center of mass that
     * is not at the origin.
     *
     * @param[in] state State of the rigid body. All components must be finite. The orientation is a float64 Array
     *                  shaped `(4,)` in (x, y, z, w) order. The model normalizes it, and reads a zero quaternion as
     *                  the identity. The linear acceleration is in m/s^2 and includes gravity.
     * @return The sample. Its orientation is the normalized body-to-world quaternion, in (x, y, z, w) order.
     */
    ImuSample measure(const RigidBodyState& state) const;

private:
    common::array::Array m_gravity;
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
