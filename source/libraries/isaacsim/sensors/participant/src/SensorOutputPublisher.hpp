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
 * @brief Publisher that writes the output of each sensor to the RenderVars of its RenderProduct as output attributes.
 */

#pragma once

#include "OutputStream.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/participant/Export.h>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/usd/ovstage/MergedWrites.hpp>
#include <ovsensors/ovsensors.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
class WorldState;
} // namespace ovstage
} // namespace usd

namespace sensors
{
namespace participant
{

using isaacsim::usd::ovstage::AttributeWrite;
using isaacsim::usd::ovstage::writeMergedAttributes;

/**
 * @brief A RenderVar that a RenderProduct selects, with the AOV that its `sourceName` selects: the unit that a sensor
 * publishes to.
 */
struct OutputVariable
{
    std::string sourceName; ///< The `sourceName` of the RenderVar. It names the AOV that the RenderVar carries.
    std::string path; ///< The prim path of the RenderVar.
};

/** @brief A mapping whose unmap a provider's cleanup failed, and the status of that unmap. */
using KeptMapping = std::pair<ovsensors_map_handle_t, ovsensors_api_status_t>;

/**
 * @brief Where the frame that the stage holds for a sensor's RenderVars stands, for the participant that publishes it.
 *
 * @details
 * Transitions, all of which checkpoint() saves and rollback() restores:
 *
 * | From      | Event                                            | To        | Writes                            |
 * |-----------|--------------------------------------------------|-----------|-----------------------------------|
 * | -         | addSensor()                                      | eNone     | -                                 |
 * | eNone     | resume() finds an earlier frame on a RenderVar   | eStale    | -                                 |
 * | any       | prepare(): a frame, or a failed sensor           | eCurrent  | the frame, or an invalidation     |
 * | any       | invalidate()                                     | eCurrent  | an invalidation                   |
 * | eStale    | hold(): no sample due                            | eCurrent  | an invalidation                   |
 * | eNone     | hold()                                           | eNone     | -                                 |
 * | eCurrent  | hold()                                           | eCurrent  | - (the frame stays current)       |
 * | eCurrent  | markReset(): the sensors were reset              | eStale    | -                                 |
 * | eNone     | markReset()                                      | eNone     | -                                 |
 * | eStale    | markReset()                                      | eStale    | -                                 |
 *
 * The validity of the current frame is per RenderVar (see OutputStream); this state says only whether the frame on
 * the stage belongs to the sensor as it is now.
 */
enum class SensorFrameState
{
    eNone, ///< The stage holds no frame of the sensor: this participant published none, and no earlier one left one.
    eCurrent, ///< The stage holds the frame this participant last published or invalidated since the last reset.
    eStale, ///< The stage holds a frame of an earlier participant, or one from before a reset, which is not current.
};

/**
 * @brief Prepares the frames of the sensors of a participant.
 *
 * @details
 * Each RenderVar that the RenderProduct of a sensor selects requests the output of the sensor's frame that its
 * `sourceName` names. The RenderVar publishes the output's tensor of the same name as a simple output, such as a
 * camera's `LdrColor` or an IMU's `SpecificForce`, or, when the output holds no such tensor, every tensor and parameter
 * of the output as a composite output, such as a lidar's `PointCloud`. A RenderVar whose output a frame lacks has an
 * invalid frame.
 *
 * The publisher writes the current frame of each RenderVar under the output attributes that
 * details/OutputAttributes.hpp names: the common frame attributes under `sensor:frame:`, and the fields of the AOV
 * under `sensor:output:<sourceName>:`. A sensor that has no valid sample, or a frame that fails validation,
 * invalidates the frame: `sensor:frame:valid` becomes false. See OutputStream. Tensors that no RenderVar selects are
 * not published.
 *
 * The publisher only prepares writes; it removes no attribute. The caller stores them with writeMergedAttributes().
 */
class ISAACSIM_SENSORS_PARTICIPANT_API SensorOutputPublisher
{
public:
    /**
     * @brief Continue the frame identities of a sensor's RenderVars from the stage.
     *
     * @details Call this function after addSensor() and before the sensor's first prepare(). Each stream takes over
     * what an earlier participant, or an earlier sensor of the product, left on its RenderVar (OutputStream::resume()):
     * a RenderVar that has no `sensor:frame:frameId` starts at zero.
     *
     * @param[in] sensor Key of the sensor that was registered with addSensor().
     * @param[in] state World state to read through.
     * @param[in] inputOrdinal Sealed ordinal to read at.
     *
     * @return Success, or an error if the sensor is not registered, or a frame identity or its output attributes cannot
     *         be read at the input ordinal.
     */
    common::interfaces::Result<void> resume(size_t sensor, const usd::ovstage::WorldState& state, uint64_t inputOrdinal);

    /**
     * @brief The SensorFrameState of a sensor.
     *
     * @param[in] sensor Key of the sensor that was registered with addSensor().
     *
     * @return The state, or no value if the sensor is not registered.
     */
    std::optional<SensorFrameState> frameState(size_t sensor) const;

    /**
     * @brief Register a sensor with the publisher.
     *
     * @param[in] sensor Key of the sensor in the participant, which stays the same while the sensor exists.
     * @param[in] descriptor Descriptor of the sensor from ovsensors.
     * @param[in] variables RenderVars that the product of the sensor selects.
     *
     * @return Success, or an error if the product does not name exactly one sensor prim or selects no RenderVar.
     */
    common::interfaces::Result<void> addSensor(size_t sensor,
                                               const ovsensors_descriptor_t& descriptor,
                                               const std::vector<OutputVariable>& variables);

    /**
     * @brief Prepare the writes of one sensor for one activation.
     *
     * @details
     * The function appends the writes of the current frame of each RenderVar that the product of the sensor selects.
     * Do not call it for a sensor that has no new frame. If `frame` is null, or its output is not valid, the function
     * invalidates the current frames.
     *
     * The function updates the publication state of the streams: frame identities and written fields. Call
     * checkpoint() before the prepare() calls of an activation and rollback() if the activation is not stored.
     *
     * @param[in] sensor Key of the sensor that was registered with addSensor().
     * @param[in] frame Newest frame of the sensor, or null if the sensor failed in this step. The function reads it
     *            during the call only.
     * @param[in] instance ovsensors instance that maps the outputs of the frame on the CPU.
     * @param[in,out] writes List that receives the writes. The function appends nothing if it fails.
     * @param[in] mapDeadline The activation's deadline: each map of an output waits at most until then, and only polls
     *            after it, so the maps fit in the time the host allows the activation. Unused without @p frame.
     * @param[out] unreadableOutputs If not null, receives why each output of the frame that has no data could not be
     *             read: the frame has no output, or two outputs, of the name a RenderVar names, it cannot be mapped,
     *             its producer failed or has not finished, or its mapping needs a CUDA wait.
     *             The RenderVars of such an output are invalidated; the sensor's other outputs publish. It also
     *             receives why a frame whose capture interval is not a time in nanoseconds invalidates every RenderVar.
     * @param[out] resetRequired If not null, set to true when ovsensors answers a map with RESET_REQUIRED, so the
     * caller resets the providers before its next step. It is left unchanged otherwise.
     * @param[out] keptMappings If not null, receives each mapping whose unmap a provider's cleanup failed, with the
     * status of that unmap, which the caller must count and unmap again; with null, such a failure is an error.
     *
     * @return Success, or an error if the sensor is not registered, the output a RenderVar names has two tensors of
     *         its name, a map fails for a reason that is not the frame's (policy() of Call::eMap is Outcome::eFatal),
     * or an output cannot be unmapped.
     */
    common::interfaces::Result<void> prepare(size_t sensor,
                                             const ovsensors_frame_t* frame,
                                             ovsensors_instance_t* instance,
                                             std::vector<AttributeWrite>& writes,
                                             std::chrono::steady_clock::time_point mapDeadline,
                                             std::vector<std::string>* unreadableOutputs = nullptr,
                                             bool* resetRequired = nullptr,
                                             std::vector<KeptMapping>* keptMappings = nullptr);

    /**
     * @brief Prepare the invalidation of the current frames of one sensor. The sensor becomes
     * SensorFrameState::eCurrent.
     *
     * @param[in] sensor Key of the sensor that was registered with addSensor().
     * @param[in,out] writes List that receives the writes.
     *
     * @return Success, or an error if the sensor is not registered.
     */
    common::interfaces::Result<void> invalidate(size_t sensor, std::vector<AttributeWrite>& writes);

    /**
     * @brief Handle a step in which the sensor has no sample due.
     *
     * @details A SensorFrameState::eStale sensor invalidates its frames and becomes SensorFrameState::eCurrent, so a
     * reader does not take a frame of an earlier run, or from before a reset, for a current one. Otherwise the function
     * appends nothing.
     *
     * @param[in] sensor Key of the sensor that was registered with addSensor().
     * @param[in,out] writes List that receives the writes.
     *
     * @return Success, or an error if the sensor is not registered.
     */
    common::interfaces::Result<void> hold(size_t sensor, std::vector<AttributeWrite>& writes);

    /**
     * @brief Record that every sensor was reset: each SensorFrameState::eCurrent sensor becomes
     * SensorFrameState::eStale.
     */
    void markReset() noexcept;

    /**
     * @brief Save the SensorFrameState of every sensor and the publication state of every stream, for rollback().
     *
     * @details It saves only what prepare(), invalidate() and hold() change (see StreamState), not the RenderVars,
     * the attributes of an earlier run, or the logged diagnostics.
     */
    void checkpoint();

    /**
     * @brief Restore the publication state that checkpoint() saved.
     *
     * @details Call it when the writes of an activation are not stored, so the streams match the stage again: the next
     * publication reuses the frame identities, and the written fields are the ones the stage holds.
     */
    void rollback();

    /**
     * @brief Remove a sensor that addSensor() registered, with its saved state. Its RenderVars keep what the stage
     * holds.
     *
     * @param[in] sensor Key of the sensor.
     */
    void removeSensor(size_t sensor) noexcept;

    /**
     * @brief Remove all sensors that addSensor() registered.
     */
    void releaseSensors();

private:
    /** Where one sensor publishes: a stream for each RenderVar its RenderProduct selects. */
    struct Target
    {
        std::string provider; // the provider serving the sensor, as ovsensors names it
        std::vector<OutputStream> streams;
        SensorFrameState state = SensorFrameState::eNone;
    };

    /** What checkpoint() saves of one sensor: its frame state and the publication state of each stream. */
    struct Saved
    {
        SensorFrameState state = SensorFrameState::eNone;
        std::vector<StreamState> streams; // parallel to Target::streams
    };

    std::unordered_map<size_t, Target> m_targets; // per sensor
    std::unordered_map<size_t, Saved> m_saved; // per sensor, as of the last checkpoint()
};

} // namespace participant
} // namespace sensors
} // namespace isaacsim
