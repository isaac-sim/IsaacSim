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

#include "isaacsim/sensors/models/imu/ImuFilter.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/math/Rotation.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>

#include <algorithm>
#include <cstddef>
#include <deque>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace models
{

namespace
{

// The mean of the latest width samples' vectors, which member selects.
template <class Samples, class Member>
common::array::Array meanOf(const Samples& samples, int width, Member member)
{
    const std::size_t count = std::min(samples.size(), static_cast<std::size_t>(width));
    common::array::Array sum = samples[samples.size() - count].*member;
    for (std::size_t index = samples.size() - count + 1; index < samples.size(); ++index)
    {
        sum = sum + (samples[index].*member);
    }
    return sum / static_cast<double>(count);
}

// The normalized mean of the latest width orientations, each in the hemisphere of the newest, which is the first
// of the batch: the mean keeps the newest's sign, so successive samples do not flip between q and -q.
common::array::Array meanOrientation(const std::deque<ImuSample>& samples, int width)
{
    const std::size_t count = std::min(samples.size(), static_cast<std::size_t>(width));
    std::vector<std::vector<double>> newestFirst;
    for (std::size_t offset = 0; offset < count; ++offset)
    {
        newestFirst.push_back(samples[samples.size() - 1 - offset].orientation.flatten().get<std::vector<double>>());
    }
    return common::math::averageQuaternions(common::array::Array(newestFirst), "xyzw");
}

} // namespace

ImuFilter::ImuFilter(const ImuFilterWidths& widths) : m_widths(widths)
{
    if (widths.linearAcceleration < 1 || widths.angularVelocity < 1 || widths.orientation < 1)
    {
        throw std::invalid_argument(
            "IMU filter widths (linear acceleration, angular velocity, orientation) must be at least 1, not (" +
            std::to_string(widths.linearAcceleration) + ", " + std::to_string(widths.angularVelocity) + ", " +
            std::to_string(widths.orientation) + ")");
    }
}

ImuSample ImuFilter::apply(const ImuSample& sample)
{
    m_samples.push_back(sample);
    const auto widest = static_cast<std::size_t>(
        std::max({ m_widths.linearAcceleration, m_widths.angularVelocity, m_widths.orientation }));
    while (m_samples.size() > widest)
    {
        m_samples.pop_front();
    }
    ImuSample result;
    result.specificForce = meanOf(m_samples, m_widths.linearAcceleration, &ImuSample::specificForce);
    result.coordinateAcceleration = meanOf(m_samples, m_widths.linearAcceleration, &ImuSample::coordinateAcceleration);
    result.angularVelocity = meanOf(m_samples, m_widths.angularVelocity, &ImuSample::angularVelocity);
    result.orientation = meanOrientation(m_samples, m_widths.orientation);
    return result;
}

void ImuFilter::reset() noexcept
{
    m_samples.clear();
}

} // namespace models
} // namespace sensors
} // namespace isaacsim
