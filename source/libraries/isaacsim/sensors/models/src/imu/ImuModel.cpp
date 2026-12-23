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

#include "isaacsim/sensors/models/imu/ImuModel.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/math/Rotation.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/RigidBodyStates.hpp>

namespace isaacsim
{
namespace sensors
{
namespace models
{

using common::array::Array;

ImuSample ImuModel::measure(const RigidBodyState& state) const
{
    const Array orientation = common::math::normalizeQuaternion(state.orientation);
    // What an accelerometer measures: the body's acceleration less gravity, in the body frame.
    const Array specificForce = models::specificForce(state.linearAcceleration, m_gravity);
    // The engine's quaternions are (x, y, z, w), the order of common::math, and so is the Orientation output.
    return ImuSample{ common::math::rotateByQuaternionInverse(orientation, specificForce),
                      common::math::rotateByQuaternionInverse(orientation, state.linearAcceleration),
                      common::math::rotateByQuaternionInverse(orientation, state.angularVelocity), orientation };
}

} // namespace models
} // namespace sensors
} // namespace isaacsim
