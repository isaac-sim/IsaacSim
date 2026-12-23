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
 * @brief Declares the plug-in interface for the sensors a physics provider serves.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace interfaces
{

/**
 * @brief One named tensor of a sample.
 * @details The provider serves float64 tensors on the CPU. The array carries its own shape, dtype and device.
 */
struct SampleTensor
{
    std::string name; ///< Name consumers map it by.
    common::array::Array values; ///< The tensor's shape and values.
};

/**
 * @brief The outputs of a sensor at one frame.
 * @details Each tensor is one output, named after the tensor, such as "SpecificForce": a RenderVar whose
 * `sourceName` names the tensor publishes it.
 */
struct Sample
{
    std::vector<SampleTensor> tensors; ///< One per output; their names are distinct.
};

/**
 * @brief Interface of one sensor that a physics provider serves.
 * @details The provider calls compute() from its stepping thread, on the sensor itself: what the sensor keeps between
 * steps advances with each call. It calls compute() on every step in which the sensor takes part, whether a sample is
 * due or not, if needsEveryStep() is true. The sensor reads the rigid bodies that it needs through the `RigidBody`
 * objects that it resolved when it was created. A body that the sensor cannot read fails this sensor only. The provider
 * owns the clock, the holds, the step gaps and the results. A step that fails as a whole after its sensors computed
 * makes the provider ask for a reset, which calls reset() on every sensor.
 */
class Sensor
{
public:
    virtual ~Sensor() = default;

    /**
     * @brief Advances the sensor and computes a sample.
     * @details The call reads the rigid bodies of the sensor at the latest engine step.
     *
     * @param[in] elapsed Length of the step, the simulation time since the previous step, in integer nanoseconds. It
     * is not negative, but it can be zero, for a step shorter than half a nanosecond: a sensor must handle a zero
     * length, for example by not dividing by it.
     * @return The sample, or no value if there is no sample yet. There is no sample for the first step after
     * construction or reset().
     * @throws std::exception if a body cannot be read or its state cannot be used. The exact type depends on the
     * sensor.
     */
    virtual std::optional<Sample> compute(common::interfaces::Duration elapsed) = 0;

    /**
     * @brief Tells whether the sensor needs compute() on every step in which it takes part.
     * @details A sensor that keeps history between steps needs every step. A sensor that reads its whole sample from
     * the latest engine state needs compute() only when a sample is due. Its internal state, such as a noise generator,
     * then advances at the sample rate and not at the physics rate.
     *
     * @return True if the sensor needs every step. The default is true.
     */
    virtual bool needsEveryStep() const noexcept
    {
        return true;
    }

    /** @brief Clears the history of the sensor. The next compute() returns no sample. */
    virtual void reset() noexcept = 0;

    /**
     * @brief Creates the sample that stands for an invalid output.
     *
     * @return A sample with every output the sensor declares, with placeholder values. A valid sample that lacks one
     * of them is published with that output invalid.
     */
    virtual Sample invalidSample() const = 0;
};

/** @brief What a sensor model knows about a sensor when it creates the sensor. */
struct SensorSpec
{
    std::string product; ///< Path of the RenderProduct prim of the sensor.
    std::vector<std::string> sources; ///< Paths of the sensor prims of the product, in authored order.
};

/**
 * @brief The sensor model for one applied schema: it creates the sensors of the prims that carry the schema and
 * measures them.
 * @details A sensor library implements one model for each kind of sensor it serves, for example an ideal or a noisy
 * IMU. A provider serves the sensors of the models that it is given, one model for each schema. A model does not change
 * after it is built, so one model can serve many providers.
 */
class SensorModel
{
public:
    virtual ~SensorModel() = default;

    /**
     * @brief Gets the applied schema that the sensors of this model carry.
     *
     * @return The schema name. It is not empty. The reference stays valid and unchanged for the lifetime of the
     * model.
     */
    virtual const std::string& schema() const = 0;

    /**
     * @brief Creates the sensor that a spec describes.
     * @details The call resolves the rigid bodies that the sensor needs. It reads the
     * authored configuration of the sensor from the stage through @p context.
     *
     * @param[in] context Context to read the configuration and the bodies through.
     * @param[in] spec Description of the sensor.
     * @return The new sensor.
     * @throws common::interfaces::StatusError with StatusCode::eInvalidArgument if @p spec cannot be served, for
     * example when it has the wrong number of sources.
     * @throws std::exception if a rigid body cannot be resolved. The exact type depends on the cause.
     */
    virtual std::unique_ptr<Sensor> create(const std::shared_ptr<common::interfaces::IContext>& context,
                                           const SensorSpec& spec) const = 0;
};

/** @brief The sensor models that one provider serves, one for each applied schema. */
using SensorModels = std::vector<std::shared_ptr<const SensorModel>>;

} // namespace interfaces
} // namespace sensors
} // namespace isaacsim
