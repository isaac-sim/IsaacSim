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

#include "isaacsim/sensors/models/imu/NoisyImuModel.hpp"

#include "../Text.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/sensors/models/Noise.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>

#include <array>
#include <stdexcept>
#include <utility>

namespace isaacsim
{
namespace sensors
{
namespace models
{

NoisyImuModel::NoisyImuModel(common::array::Array gravity, const ImuNoise& noise)
    : m_ideal(std::move(gravity)),
      m_linearAccelerationStddev(noise.linearAccelerationStddev),
      m_angularVelocityStddev(noise.angularVelocityStddev),
      m_noise(noise.seed)
{
    if (!isValidStddev(m_linearAccelerationStddev) || !isValidStddev(m_angularVelocityStddev))
    {
        throw std::invalid_argument(
            "IMU noise standard deviations must be finite and not negative, not a linear acceleration deviation of " +
            details::text(m_linearAccelerationStddev) + " and an angular velocity deviation of " +
            details::text(m_angularVelocityStddev));
    }
}

ImuSample NoisyImuModel::measure(const RigidBodyState& state)
{
    ImuSample sample = m_ideal.measure(state);
    // One draw per axis serves both linear outputs, so SpecificForce and CoordinateAcceleration stay consistent.
    std::array<double, 3> linear{};
    for (double& draw : linear)
    {
        draw = m_noise.next(m_linearAccelerationStddev);
    }
    const common::array::Array linearNoise = vec3(linear[0], linear[1], linear[2]);
    sample.specificForce = sample.specificForce + linearNoise;
    sample.coordinateAcceleration = sample.coordinateAcceleration + linearNoise;
    std::array<double, 3> angular{};
    for (double& draw : angular)
    {
        draw = m_noise.next(m_angularVelocityStddev);
    }
    sample.angularVelocity = sample.angularVelocity + vec3(angular[0], angular[1], angular[2]);
    return sample;
}

} // namespace models
} // namespace sensors
} // namespace isaacsim
