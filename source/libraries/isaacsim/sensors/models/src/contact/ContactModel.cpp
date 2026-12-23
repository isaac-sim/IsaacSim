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

#include "isaacsim/sensors/models/contact/ContactModel.hpp"

#include "../Text.hpp"

#include <isaacsim/common/array/Array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace models
{

namespace
{

struct HostRecords
{
    std::vector<double> forces;
    std::vector<double> points;
    std::vector<double> normals;
};

HostRecords hostRecords(const ContactRecords& records)
{
    HostRecords host{ records.forces.flatten().get<std::vector<double>>(),
                      records.points.flatten().get<std::vector<double>>(),
                      records.normals.flatten().get<std::vector<double>>() };
    if (host.points.size() != 3 * host.forces.size() || host.normals.size() != 3 * host.forces.size())
    {
        throw std::invalid_argument("contact records need one force, one point and one normal for each contact, not " +
                                    std::to_string(host.forces.size()) + " forces, " + std::to_string(host.points.size()) +
                                    " point values and " + std::to_string(host.normals.size()) + " normal values");
    }
    return host;
}

ContactReading applyThreshold(double magnitude, const ContactThreshold& threshold)
{
    if (!std::isfinite(magnitude))
    {
        throw std::invalid_argument("the contact force must be finite, not " + details::text(magnitude));
    }
    const double force = std::min(magnitude, threshold.maximum);
    if (!(force > 0.0) || force < threshold.minimum)
    {
        return {};
    }
    return { force, true };
}

ContactRecords selectWithin(const ContactRecords& records, const ContactVector& center, double radius)
{
    const HostRecords host = hostRecords(records);
    std::vector<double> forces;
    std::vector<double> points;
    std::vector<double> normals;
    for (std::size_t row = 0; row < host.forces.size(); ++row)
    {
        const double dx = host.points[3 * row] - center[0];
        const double dy = host.points[3 * row + 1] - center[1];
        const double dz = host.points[3 * row + 2] - center[2];
        if (std::sqrt(dx * dx + dy * dy + dz * dz) < radius)
        {
            forces.push_back(host.forces[row]);
            points.insert(points.end(), host.points.begin() + 3 * row, host.points.begin() + 3 * row + 3);
            normals.insert(normals.end(), host.normals.begin() + 3 * row, host.normals.begin() + 3 * row + 3);
        }
    }
    const auto count = static_cast<int64_t>(forces.size());
    return { common::array::Array(std::move(forces)), common::array::Array(std::move(points)).reshape({ count, 3 }),
             common::array::Array(std::move(normals)).reshape({ count, 3 }) };
}

double netForce(const ContactRecords& records)
{
    const HostRecords host = hostRecords(records);
    ContactVector total{ 0.0, 0.0, 0.0 };
    for (std::size_t row = 0; row < host.forces.size(); ++row)
    {
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            total[axis] += host.forces[row] * host.normals[3 * row + axis];
        }
    }
    return std::sqrt(total[0] * total[0] + total[1] * total[1] + total[2] * total[2]);
}

common::array::Array buildContactsTensor(const ContactRecords& records,
                                         const std::vector<ContactChannel>& channels,
                                         std::chrono::nanoseconds elapsed)
{
    const double seconds = std::chrono::duration<double>(elapsed).count();
    const HostRecords host = hostRecords(records);
    std::vector<double> values;
    values.reserve(host.forces.size() * channels.size() * 3);
    for (std::size_t row = 0; row < host.forces.size(); ++row)
    {
        for (const ContactChannel channel : channels)
        {
            for (std::size_t axis = 0; axis < 3; ++axis)
            {
                switch (channel)
                {
                case ContactChannel::ePosition:
                    values.push_back(host.points[3 * row + axis]);
                    break;
                case ContactChannel::eNormal:
                    values.push_back(host.normals[3 * row + axis]);
                    break;
                case ContactChannel::eImpulse:
                    values.push_back(host.forces[row] * host.normals[3 * row + axis] * seconds);
                    break;
                }
            }
        }
    }
    if (!std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); }))
    {
        throw std::runtime_error("the contact records hold a value that is not finite");
    }
    return common::array::Array(std::move(values)).reshape({ host.forces.size(), channels.size(), 3 });
}

} // namespace

bool isValidThreshold(const ContactThreshold& threshold)
{
    return std::isfinite(threshold.minimum) && std::isfinite(threshold.maximum) && threshold.minimum >= 0.0 &&
           threshold.minimum <= threshold.maximum;
}

ContactModel::ContactModel(ContactThreshold threshold, std::optional<double> radius)
    : m_threshold(threshold), m_radius(radius)
{
    if (!isValidThreshold(threshold))
    {
        throw std::invalid_argument(
            "the contact threshold must be finite, with a minimum of 0 or more that is not "
            "above the maximum, not a minimum of " +
            details::text(threshold.minimum) + " and a maximum of " + details::text(threshold.maximum));
    }
    if (radius && !(std::isfinite(*radius) && *radius > 0.0))
    {
        throw std::invalid_argument("the contact radius must be finite and above 0, not " + details::text(*radius));
    }
}

ContactReading ContactModel::measure(double force) const
{
    return applyThreshold(force, m_threshold);
}

ContactReading ContactModel::measure(const ContactRecords& records) const
{
    return applyThreshold(netForce(records), m_threshold);
}

ContactRecords ContactModel::select(const ContactRecords& records, const ContactVector& sensorPosition) const
{
    return m_radius ? selectWithin(records, sensorPosition, *m_radius) : records;
}

common::array::Array ContactModel::contactsTensor(const ContactRecords& records,
                                                  const std::vector<ContactChannel>& channels,
                                                  std::chrono::nanoseconds elapsed) const
{
    return buildContactsTensor(records, channels, elapsed);
}

} // namespace models
} // namespace sensors
} // namespace isaacsim
