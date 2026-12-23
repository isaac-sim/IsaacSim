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
 * @brief Declares ImuFilter, the rolling average of an IMU's outputs.
 */

#pragma once

#include <isaacsim/sensors/models/Export.h>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>

#include <deque>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/**
 * @brief Rolling-average widths of the IsaacImuSensorAPI.
 * @details Each width is the number of latest samples that a group of outputs averages. A width of 1 averages nothing.
 */
struct ImuFilterWidths
{
    int linearAcceleration = 1; ///< linearAccelerationFilterWidth: SpecificForce and CoordinateAcceleration.
    int angularVelocity = 1; ///< angularVelocityFilterWidth: AngularVelocity.
    int orientation = 1; ///< orientationFilterWidth: Orientation.
};

/**
 * @brief Averages the samples of an IMU over windows of its latest samples.
 * @details
 * Each group of outputs has its own window width, as ImuFilterWidths gives. Until a window holds as many samples as its
 * width, the filter averages the samples it has.
 *
 * The orientation is a normalized mean of quaternions. Each quaternion is taken in the same hemisphere as the newest
 * one, so q and -q do not cancel. The mean is accurate for small rotations between samples.
 *
 * The samples that the filter keeps are its state. Call reset() to clear them.
 */
class ISAACSIM_SENSORS_MODELS_API ImuFilter
{
public:
    /**
     * @brief Creates a filter with the given window widths.
     * @param[in] widths Window width of each group of outputs, in samples. Each width must be at least 1.
     * @throws std::invalid_argument if a width is below 1.
     */
    explicit ImuFilter(const ImuFilterWidths& widths);

    /**
     * @brief Adds a sample to the windows and averages each output over its window.
     * @param[in] sample The newest IMU sample.
     * @return A sample that holds the average of each output over its window.
     */
    ImuSample apply(const ImuSample& sample);

    /** @brief Removes every sample that the filter holds. */
    void reset() noexcept;

private:
    ImuFilterWidths m_widths;
    std::deque<ImuSample> m_samples; ///< The newest samples, oldest first; as many as the widest window.
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
