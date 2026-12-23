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
 * @brief Declares the contact records of a body and the readings that a contact sensor computes from them.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/sensors/models/Export.h>

#include <array>
#include <chrono>
#include <optional>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace models
{

/** @brief A vector of three components. */
using ContactVector = std::array<double, 3>;

/**
 * @brief The minimum and the maximum force that a contact sensor reports.
 */
struct ContactThreshold
{
    double minimum = 0.01; ///< Force below which there is no contact.
    double maximum = 100000.0; ///< Force at which the reading is clamped.
};

/**
 * @brief Checks that a threshold can be used.
 *
 * @param[in] threshold Threshold to check.
 * @return True if both values are finite, the minimum is not negative and it is not above the maximum.
 */
ISAACSIM_SENSORS_MODELS_API bool isValidThreshold(const ContactThreshold& threshold);

/** @brief What a contact sensor reports for one step. */
struct ContactReading
{
    double force = 0.0; ///< Force magnitude, clamped to the maximum of the threshold. It is 0 when there is no contact.
    bool inContact = false; ///< True if the force reaches the minimum of the threshold.
};

/**
 * @brief The contact records of one body, float64 Arrays with a row for each of the C records.
 * @details The force of a record times its normal is the force that the other body exerts on the body.
 */
struct ContactRecords
{
    common::array::Array forces; ///< Force magnitude of each record, not negative, shaped `(C,)`.
    common::array::Array points; ///< Point of each contact in the world frame, shaped `(C, 3)`.
    common::array::Array normals; ///< Unit normal of each contact, shaped `(C, 3)`.
};

/** @brief The channels of the contacts tensor, which hold a vector of three for each contact. */
enum class ContactChannel
{
    ePosition, ///< The point of the contact, in the world frame.
    eNormal, ///< The normal of the contact, along the force on the body.
    eImpulse, ///< The record's force along its contact normal, `force * normal`, times the length of the step.
};

/**
 * @brief The contact model: the threshold and the radius of a contact sensor, applied to the contact records of a body.
 * @details The model keeps no state, so one model can serve many sensors. It builds its results on the CPU, whatever
 * the device of the records: select() with a radius and contactsTensor() return float64 Arrays on the CPU.
 */
class ISAACSIM_SENSORS_MODELS_API ContactModel
{
public:
    /**
     * @brief Creates a contact model.
     *
     * @param[in] threshold Minimum and maximum force that the model reports.
     * @param[in] radius Distance from the sensor within which a contact counts, in the units of the engine. No value
     * counts every contact.
     * @throws std::invalid_argument if @p threshold is not valid, or @p radius is not finite and above 0.
     */
    explicit ContactModel(ContactThreshold threshold = {}, std::optional<double> radius = std::nullopt);

    /**
     * @brief Gets the threshold.
     *
     * @return The minimum and the maximum force that the model reports.
     */
    const ContactThreshold& threshold() const
    {
        return m_threshold;
    }

    /**
     * @brief Gets the radius.
     *
     * @return The distance from the sensor within which a contact counts, or no value if every contact counts.
     */
    const std::optional<double>& radius() const
    {
        return m_radius;
    }

    /**
     * @brief Applies the threshold to the length of a net contact force.
     *
     * @param[in] force Length of the force, in the units of the engine.
     * @return The force clamped to the maximum, in contact if it reaches the minimum. Below the minimum, there is no
     * force and no contact. A force of 0 is never a contact.
     * @throws std::invalid_argument if @p force is not finite.
     */
    ContactReading measure(double force) const;

    /**
     * @brief Applies the threshold to the net force of the records.
     *
     * @param[in] records Records to add.
     * @return The reading of the length of the sum of `force * normal`, as measure(double) gives it.
     * @throws std::invalid_argument if the arrays of @p records disagree in size, or the net force is not finite.
     */
    ContactReading measure(const ContactRecords& records) const;

    /**
     * @brief Selects the records that count.
     *
     * @param[in] records Records to select from.
     * @param[in] sensorPosition Position of the sensor prim in the world frame. It is not used without a radius.
     * @return The records whose points are closer than the radius to @p sensorPosition, in order, as float64 Arrays on
     * the CPU, or @p records as given if the model has no radius.
     * @throws std::invalid_argument if the arrays of @p records disagree in size.
     */
    ContactRecords select(const ContactRecords& records, const ContactVector& sensorPosition) const;

    /**
     * @brief Builds the contacts tensor of the records.
     *
     * @param[in] records Records to report.
     * @param[in] channels Channels to report, in order.
     * @param[in] elapsed Length of the step, in integer nanoseconds.
     * @return A float64 Array on the CPU shaped `(N, C, 3)`: a vector for each of the C channels of each of the N
     * records. The impulse is `force * normal * elapsed`, with @p elapsed converted to seconds, so the impulse is in
     * newton-seconds for forces in newtons.
     * @throws std::invalid_argument if the arrays of @p records disagree in size.
     * @throws std::runtime_error if the tensor would hold a value that is not finite.
     */
    common::array::Array contactsTensor(const ContactRecords& records,
                                        const std::vector<ContactChannel>& channels,
                                        std::chrono::nanoseconds elapsed) const;

private:
    ContactThreshold m_threshold;
    std::optional<double> m_radius;
};

} // namespace models
} // namespace sensors
} // namespace isaacsim
