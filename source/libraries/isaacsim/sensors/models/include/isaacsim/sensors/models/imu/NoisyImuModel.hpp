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
 * @brief Declares NoisyImuModel, the IMU that adds Gaussian noise to the samples of ImuModel, and ImuNoise, its noise.
 */

#pragma once

#include <isaacsim/sensors/models/Noise.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>

#include <cstdint>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/** @brief Gaussian noise that is added to the readings of an IMU. A standard deviation of zero adds no noise. */
struct ImuNoise
{
    double linearAccelerationStddev = 0.0; ///< m/s^2, on each axis of the specific force and the coordinate
                                           ///< acceleration. Finite and not negative.
    double angularVelocityStddev = 0.0; ///< rad/s, on each axis. Finite and not negative.
    std::uint64_t seed = 0; ///< Seeds the generator; the same seed gives the same noise.
};

/**
 * @brief An IMU that reports the sample of ImuModel with zero-mean Gaussian noise added.
 * @details
 * Noise is added to the linear accelerations and to the angular velocity. One noise draw for each axis is added to
 * both SpecificForce and CoordinateAcceleration. The orientation has no noise. The model has no bias, drift or
 * latency.
 *
 * The state of the model is its random number generator. The generator continues from one sample to the next.
 *
 * The noise is drawn on the CPU, so the model takes gravity and states on the CPU only.
 */
class ISAACSIM_SENSORS_MODELS_API NoisyImuModel
{
public:
    /**
     * @brief Creates a model for a world with a given gravity and noise.
     * @param[in] gravity World gravity vector in m/s^2, a float64 Array shaped `(3,)`.
     * @param[in] noise Standard deviations and seed of the noise.
     * @throws std::invalid_argument if a standard deviation is negative or not finite.
     */
    NoisyImuModel(common::array::Array gravity, const ImuNoise& noise);

    /**
     * @brief Computes the IMU sample for a body state, with noise.
     * @details This function advances the random number generator.
     * @param[in] state State of the rigid body on the CPU, as ImuModel::measure() requires.
     * @return The sample of ImuModel::measure() with noise added.
     * @throws std::invalid_argument if the state or the gravity is not on the CPU.
     */
    ImuSample measure(const RigidBodyState& state);

private:
    ImuModel m_ideal;
    double m_linearAccelerationStddev;
    double m_angularVelocityStddev;
    GaussianNoise m_noise;
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
