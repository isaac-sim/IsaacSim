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

#include "SensorOutputPublisher.hpp"

#include "Common.hpp"
#include "OutputStream.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/participant/SensorParticipant.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>
#include <ovsensors/ovsensors.h>
#include <ovsensors/ovsensors_types.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{

namespace
{

/**
 * @brief Ends a mapping when it goes out of scope. A mapping whose unmap a provider's cleanup failed is kept for the
 * participant to unmap again.
 */
class Unmapper
{
public:
    Unmapper(ovsensors_instance_t* instance, ovsensors_map_handle_t map, std::vector<KeptMapping>* kept)
        : m_instance(instance), m_map(map), m_kept(kept)
    {
    }
    Unmapper(const Unmapper&) = delete;
    Unmapper& operator=(const Unmapper&) = delete;
    ~Unmapper()
    {
        // A destructor has nowhere to report failure; call end() first to handle it.
        (void)end();
    }

    /**
     * @brief End the mapping. Do not read the tensors afterwards.
     *
     * @return Success, also when the mapping is kept, or an error if ovsensors cannot end the mapping. A call after a
     *         success does nothing.
     */
    interfaces::Result<void> end()
    {
        if (!m_instance)
        {
            return {};
        }
        // The tensors are CPU data read synchronously, so there is no consumer work to wait on.
        const ovsensors_api_status_t status = ovsensors_unmap_output(m_instance, m_map, { 0, 0 }).status;
        const Outcome outcome = policy(Call::eUnmap, status);
        if (outcome == Outcome::eRetry && m_kept)
        {
            m_kept->push_back({ m_map, status });
        }
        else if (outcome != Outcome::eDone)
        {
            return ovsensorsError("unmap output");
        }
        m_instance = nullptr;
        return {};
    }

private:
    ovsensors_instance_t* m_instance;
    ovsensors_map_handle_t m_map;
    std::vector<KeptMapping>* m_kept;
};

/**
 * @brief The channels of one mapped sensor output, copied for publication, and how its RenderVar requests them.
 */
struct MappedOutput
{
    /** One entry for each tensor of the output, in mapped order; only the tensors that the RenderVar requests are
     * copied. */
    std::vector<ProviderField> tensors;
    std::vector<ProviderField> params; ///< Every parameter of the output, in mapped order, when the RenderVar requests
                                       ///< them.
    std::optional<size_t> simple; ///< The tensor the RenderVar requests as a simple output, or none for the output.
};

const isaacsim::common::logging::Logger g_kLogger("isaacsim.sensors.participant");

/** A frame time of ovsensors, in seconds, as the nearest nanosecond; no value if it is not finite or does not fit. */
std::optional<interfaces::Timestamp> toTimestamp(double seconds) noexcept
{
    // 2^63, the first value past the range of int64, is exact in a double.
    constexpr double kLimit = 9223372036854775808.0;
    const double nanoseconds = std::round(seconds * 1e9);
    if (!(nanoseconds > -kLimit && nanoseconds < kLimit))
    {
        return std::nullopt;
    }
    return static_cast<interfaces::Timestamp>(nanoseconds);
}

/**
 * @brief Copy every tensor and parameter of a sensor output.
 *
 * @details The function maps the output on the CPU and unmaps it before it returns, also when it fails.
 *
 * @param[in] instance ovsensors instance that owns the output.
 * @param[in] output Output to read.
 * @param[in] outputName Name of the output, which the `sourceName` of its RenderVar names. The RenderVar requests the
 * output's tensor of that name as a simple output when the output holds one, and the whole output otherwise.
 * @param[in] timeout Time limit in nanoseconds to map the output.
 * @param[out] unreadable Receives why the output cannot be read in this frame, when it cannot: it cannot be mapped,
 *             its producer failed or has not finished, or its mapping needs a CUDA wait. The function then returns
 *             no channels; the participant and the other outputs are unaffected.
 * @param[out] resetRequired Set when ovsensors answers the map with RESET_REQUIRED, the output then being unreadable.
 * @param[out] kept Receives the mapping when a provider's cleanup fails its unmap, or null to fail then.
 *
 * @return The copied channels and the RenderVar's request, or none if the output is unreadable. Returns an
 *         error if the map fails for a reason that is not the frame's (ERROR, INVALID_ARGUMENT, INVALID_HANDLE,
 *         NOT_ATTACHED, OUT_OF_MEMORY, INTERNAL or a status this participant does not know), the output has two
 *         tensors of its own name, or the output cannot be unmapped.
 */
interfaces::Result<MappedOutput> copyOutput(ovsensors_instance_t* instance,
                                            const ovsensors_output_t& output,
                                            const std::string& outputName,
                                            ovsensors_timeout_ns_t timeout,
                                            std::string& unreadable,
                                            bool& resetRequired,
                                            std::vector<KeptMapping>* kept)
{
    ovsensors_mapped_t mapped{};
    const ovsensors_map_output_description_t request{ OVSENSORS_MAP_DEVICE_TYPE_CPU, 0 };
    const ovsensors_api_status_t status =
        ovsensors_map_output(instance, output.handle, &request, timeout, &mapped).status;
    if (status != OVSENSORS_API_SUCCESS)
    {
        const ovx_string_t detail = ovsensors_get_last_error();
        std::string reason = "map output " + outputName + " (" + statusName(status) + ")" +
                             (detail.ptr ? ": " + std::string(detail.ptr, detail.length) : "");
        // Every failed map is logged here at verbose level; the participant warns once for each distinct reason of a
        // sensor, and the host logs the error of an activation that fails.
        const Outcome outcome = policy(Call::eMap, status);
        if (outcome == Outcome::eFatal)
        {
            return failure(reason);
        }
        resetRequired = resetRequired || outcome == Outcome::eNeedsReset;
        ISAACSIM_LOG_VERBOSE(g_kLogger, "{}; its RenderVars are invalid in this frame", reason);
        unreadable = std::move(reason);
        return MappedOutput{};
    }
    Unmapper unmapper(instance, mapped.map, kept);
    if (mapped.status != OVSENSORS_EVENT_COMPLETED)
    {
        unreadable =
            "output " + outputName + ": " +
            (mapped.status == OVSENSORS_EVENT_FAILURE ? "the producer failed: " + toString(mapped.error_message) :
                                                        std::string("the producer has not finished it"));
    }
    // Reading is safe only with no producer dependency; this participant links no CUDA runtime to wait on one.
    else if (mapped.cuda_sync.wait_event != 0)
    {
        unreadable = "output " + outputName + ": the mapping carries a CUDA dependency this participant cannot wait on";
    }
    if (!unreadable.empty())
    {
        if (auto ended = unmapper.end(); !ended)
        {
            return interfaces::Unexpected(ended.getError());
        }
        return MappedOutput{};
    }
    MappedOutput copied;
    for (size_t index = 0; index < mapped.tensor_count; ++index)
    {
        if (toString(mapped.tensors[index].name) == outputName)
        {
            if (copied.simple)
            {
                return failure("the output " + outputName + " has two tensors named " + outputName);
            }
            copied.simple = index;
        }
    }
    // Copy only what the RenderVar requests: every channel for a composite output, else the selected tensor.
    const bool everything = !copied.simple;
    copied.tensors.resize(mapped.tensor_count);
    for (size_t index = 0; index < mapped.tensor_count; ++index)
    {
        if (everything || index == *copied.simple)
        {
            copied.tensors[index] =
                copyProviderField(*mapped.tensors[index].dl, toString(mapped.tensors[index].name), false);
        }
    }
    for (size_t index = 0; everything && index < mapped.param_count; ++index)
    {
        copied.params.push_back(copyProviderField(mapped.params[index].dl, toString(mapped.params[index].name), true));
    }
    if (auto ended = unmapper.end(); !ended)
    {
        return interfaces::Unexpected(ended.getError());
    }
    return copied;
}

} // namespace

interfaces::Result<void> SensorOutputPublisher::addSensor(size_t sensor,
                                                          const ovsensors_descriptor_t& descriptor,
                                                          const std::vector<OutputVariable>& variables)
{
    if (descriptor.source_count != 1)
    {
        return failure(
            "an output publishes one value per RenderVar, so the product must name exactly one sensor prim, "
            "not " +
            std::to_string(descriptor.source_count));
    }
    if (variables.empty())
    {
        return failure("the product selects no outputs: its orderedVars lists no RenderVar");
    }
    Target target{ toString(descriptor.provider_name), {} };
    for (const OutputVariable& variable : variables)
    {
        target.streams.emplace_back(variable.path, variable.sourceName);
    }
    m_targets.insert_or_assign(sensor, std::move(target));
    return {};
}

interfaces::Result<void> SensorOutputPublisher::resume(size_t sensor,
                                                       const usd::ovstage::WorldState& state,
                                                       uint64_t inputOrdinal)
{
    const auto found = m_targets.find(sensor);
    if (found == m_targets.end())
    {
        return failure("sensor was not added to this publisher");
    }
    Target& target = found->second;
    for (OutputStream& stream : target.streams)
    {
        auto resumed = stream.resume(state, inputOrdinal);
        if (!resumed)
        {
            return interfaces::Unexpected(resumed.getError());
        }
        if (resumed.getValue())
        {
            target.state = SensorFrameState::eStale; // an earlier participant's frame is not current
        }
    }
    return {};
}

std::optional<SensorFrameState> SensorOutputPublisher::frameState(size_t sensor) const
{
    const auto found = m_targets.find(sensor);
    if (found == m_targets.end())
    {
        return std::nullopt;
    }
    return found->second.state;
}

interfaces::Result<void> SensorOutputPublisher::hold(size_t sensor, std::vector<AttributeWrite>& writes)
{
    auto found = m_targets.find(sensor);
    if (found == m_targets.end())
    {
        return failure("sensor was not added to this publisher");
    }
    if (found->second.state == SensorFrameState::eStale)
    {
        return invalidate(sensor, writes);
    }
    return {};
}

void SensorOutputPublisher::markReset() noexcept
{
    for (auto& [sensor, target] : m_targets)
    {
        if (target.state == SensorFrameState::eCurrent)
        {
            target.state = SensorFrameState::eStale;
        }
    }
}

interfaces::Result<void> SensorOutputPublisher::prepare(size_t sensor,
                                                        const ovsensors_frame_t* frame,
                                                        ovsensors_instance_t* instance,
                                                        std::vector<AttributeWrite>& writes,
                                                        std::chrono::steady_clock::time_point mapDeadline,
                                                        std::vector<std::string>* unreadableOutputs,
                                                        bool* resetRequiredOut,
                                                        std::vector<KeptMapping>* keptMappings)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.participant");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "SensorOutputPublisher.prepare");

    auto found = m_targets.find(sensor);
    if (found == m_targets.end())
    {
        return failure("sensor was not added to this publisher");
    }
    Target& target = found->second;
    std::vector<AttributeWrite> prepared;
    // A sensor with nothing to publish invalidates its current frames.
    const auto invalidateAll = [&]()
    {
        for (OutputStream& stream : target.streams)
        {
            stream.invalidate(prepared);
        }
        std::move(prepared.begin(), prepared.end(), std::back_inserter(writes));
        target.state = SensorFrameState::eCurrent;
    };
    if (!frame)
    {
        invalidateAll();
        return {};
    }
    const std::optional<interfaces::Timestamp> startTime = toTimestamp(frame->frame_start_time);
    const std::optional<interfaces::Timestamp> endTime = toTimestamp(frame->frame_end_time);
    if (!startTime || !endTime)
    {
        invalidateAll();
        if (unreadableOutputs)
        {
            unreadableOutputs->push_back("the frame's capture interval is not finite or does not fit in nanoseconds");
        }
        return {};
    }

    // Publish a RenderVar's stream from the output of the frame that its `sourceName` names.
    const auto publishOutput = [&](const ovsensors_output_t& output, OutputStream& stream) -> interfaces::Result<void>
    {
        if (output.validity != OVSENSORS_OUTPUT_VALID)
        {
            stream.invalidate(prepared);
            return {};
        }
        std::string unreadable;
        // Within an activation, each map gets what is left of its deadline, so slow maps drop their outputs before the
        // host fails the run.
        const ovsensors_timeout_ns_t mapTimeout = remainingUntil(mapDeadline);
        bool resetRequired = false;
        auto copied =
            copyOutput(instance, output, stream.sourceName(), mapTimeout, unreadable, resetRequired, keptMappings);
        if (resetRequired && resetRequiredOut)
        {
            *resetRequiredOut = true;
        }
        if (!copied)
        {
            return interfaces::Unexpected(copied.getError());
        }
        if (!unreadable.empty())
        {
            // This output has no data this frame: its RenderVar is invalid, the sensor's other outputs publish.
            stream.invalidate(prepared);
            if (unreadableOutputs)
            {
                unreadableOutputs->push_back(std::move(unreadable));
            }
            return {};
        }
        const MappedOutput& mapped = copied.getValue();
        ProviderFrame streamFrame;
        streamFrame.startTime = *startTime;
        streamFrame.endTime = *endTime;
        streamFrame.simple = mapped.simple.has_value();
        if (streamFrame.simple)
        {
            streamFrame.fields.push_back(&mapped.tensors[*mapped.simple]);
        }
        else
        {
            for (const ProviderField& channel : mapped.tensors)
            {
                streamFrame.fields.push_back(&channel);
            }
            for (const ProviderField& channel : mapped.params)
            {
                streamFrame.fields.push_back(&channel);
            }
        }
        stream.publish(streamFrame, prepared);
        return {};
    };
    // The outputs of the frame with a name, or a message that lists the names the frame has.
    const auto findOutput = [&](const std::string& name) -> interfaces::Result<const ovsensors_output_t*>
    {
        const ovsensors_output_t* output = nullptr;
        for (size_t index = 0; index < frame->output_count; ++index)
        {
            if (toString(frame->outputs[index].name) == name)
            {
                if (output)
                {
                    return failure("the frame has two outputs named " + name);
                }
                output = &frame->outputs[index];
            }
        }
        if (output)
        {
            return output;
        }
        std::string names;
        for (size_t index = 0; index < frame->output_count; ++index)
        {
            names += (index ? ", " : "") + toString(frame->outputs[index].name);
        }
        return failure("the provider " + (target.provider.empty() ? std::string("of this sensor") : target.provider) +
                       " does not produce it: the frame has no output named " + name +
                       "; its outputs are: " + (names.empty() ? std::string("none") : names));
    };

    // Each RenderVar publishes the output its `sourceName` names. A RenderVar whose output the frame lacks, such as an
    // AOV the renderer does not implement, has an invalid frame; the others are published.
    for (OutputStream& stream : target.streams)
    {
        auto output = findOutput(stream.sourceName());
        if (!output)
        {
            stream.invalidate(prepared);
            if (unreadableOutputs)
            {
                // Reported once per sensor, so a misspelled sourceName or an output the provider never produces
                // is not silent.
                unreadableOutputs->push_back("RenderVar " + stream.path() + ": " + output.getError().message);
            }
            continue;
        }
        if (auto published = publishOutput(*output.getValue(), stream); !published)
        {
            return published;
        }
    }
    std::move(prepared.begin(), prepared.end(), std::back_inserter(writes));
    target.state = SensorFrameState::eCurrent;
    return {};
}

interfaces::Result<void> SensorOutputPublisher::invalidate(size_t sensor, std::vector<AttributeWrite>& writes)
{
    auto found = m_targets.find(sensor);
    if (found == m_targets.end())
    {
        return failure("sensor was not added to this publisher");
    }
    for (OutputStream& stream : found->second.streams)
    {
        stream.invalidate(writes);
    }
    found->second.state = SensorFrameState::eCurrent;
    return {};
}

void SensorOutputPublisher::checkpoint()
{
    // Assigned in place, so a later checkpoint reuses the storage of the earlier one.
    for (const auto& [sensor, target] : m_targets)
    {
        Saved& saved = m_saved[sensor];
        saved.state = target.state;
        saved.streams.resize(target.streams.size());
        for (size_t index = 0; index < target.streams.size(); ++index)
        {
            saved.streams[index] = target.streams[index].state();
        }
    }
}

void SensorOutputPublisher::rollback()
{
    for (auto& [sensor, target] : m_targets)
    {
        const auto saved = m_saved.find(sensor);
        if (saved == m_saved.end() || saved->second.streams.size() != target.streams.size())
        {
            continue; // not checkpointed as it is now: nothing to restore
        }
        target.state = saved->second.state;
        for (size_t index = 0; index < target.streams.size(); ++index)
        {
            target.streams[index].restore(saved->second.streams[index]);
        }
    }
}

void SensorOutputPublisher::removeSensor(size_t sensor) noexcept
{
    m_targets.erase(sensor);
    m_saved.erase(sensor);
}

void SensorOutputPublisher::releaseSensors()
{
    m_targets.clear();
    m_saved.clear();
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
