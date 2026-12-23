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
 * @brief Reading the current frames that sensors publish on their RenderVars.
 */

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/outputs/Export.h>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace outputs
{

/** @brief Field name of a simple output, whose one tensor is the whole AOV. */
inline constexpr char g_kSimpleField[] = "";

/**
 * @brief What the stage holds for the current frame of a RenderVar, as a reader sees it.
 * @details The publication side's RenderVar frame state (Valid or Invalid), plus the cases a reader meets that the
 * publisher never writes.
 */
enum class OutputFrameStatus
{
    eUnpublished, ///< The RenderVar holds no frame: nothing published on it.
    eInvalid, ///< The frame is not a valid measurement; only its frameId is meaningful.
    eValid, ///< The frame is a complete, valid measurement.
    eUnsupportedSchema, ///< The frame follows another version of the output attribute contract than this library
                        ///< reads.
    eMalformed, ///< The RenderVar's attributes break the output attribute contract, for example a frame attribute
                ///< with more than one value, a shape that does not match its values, or a valid frame read with
                ///< fields whose RenderVar has no `sourceName` to select its AOV; OutputFrame::error says how.
};

/**
 * @brief What the stage holds for one field of a frame, as a reader sees it.
 */
enum class OutputFieldStatus
{
    ePresent, ///< The field has values: a tensor in its logical shape, possibly empty, or a parameter.
    eMissing, ///< The field is marked missing: its shape is [-1].
    eNotHeld, ///< The RenderVar holds no such field, for example a field name the AOV does not have, or a field of an
              ///< AOV that the RenderVar's `sourceName` no longer selects.
    eFrameNotValid, ///< The frame is not valid, so its fields are not read.
};

/**
 * @brief One field of a frame.
 */
struct OutputField
{
    std::string name; ///< Field name as requested; g_kSimpleField for a simple output.
    OutputFieldStatus status = OutputFieldStatus::eNotHeld; ///< What the stage holds for the field.
    /**
     * @brief Values in the field's logical shape when #status is OutputFieldStatus::ePresent; otherwise no value. A
     * scalar parameter reads as one value of shape [1].
     */
    std::optional<common::array::Array> values;
};

/**
 * @brief The current frame of one RenderVar.
 */
struct OutputFrame
{
    std::string path; ///< RenderVar prim.
    OutputFrameStatus status = OutputFrameStatus::eUnpublished; ///< What the stage holds for the frame.
    /** @brief Identity of the publication, or no value if nothing was published on the RenderVar. */
    std::optional<uint64_t> frameId;
    /** @brief Start of the capture interval, in simulation nanoseconds; 0 unless the frame is valid. */
    common::interfaces::Timestamp startTime = 0;
    /** @brief End of the capture interval, in simulation nanoseconds; 0 unless the frame is valid. */
    common::interfaces::Timestamp endTime = 0;
    std::vector<OutputField> fields; ///< One per requested field, in request order.
    /** @brief How the RenderVar breaks the output attribute contract when #status is OutputFrameStatus::eMalformed;
     * otherwise empty. */
    std::string error;

    /** @brief Whether the frame is a complete, valid measurement. */
    bool valid() const noexcept
    {
        return status == OutputFrameStatus::eValid;
    }

    /**
     * @brief Get the values of a field.
     * @param[in] name Field name; g_kSimpleField, the default, for a simple output.
     * @return The values, or null if the field is not present or was not requested.
     */
    const common::array::Array* field(std::string_view name = g_kSimpleField) const noexcept
    {
        const auto found = std::find_if(
            fields.begin(), fields.end(), [&](const OutputField& candidate) { return candidate.name == name; });
        return found == fields.end() || !found->values ? nullptr : &*found->values;
    }
};

/**
 * @brief The current frames of several RenderVars, read from one state.
 */
struct OutputFrames
{
    std::vector<OutputFrame> frames; ///< One per selected RenderVar, in selection order.
    /**
     * @brief Simulation time, in nanoseconds, of the state read or, for a table that a context composes from live
     * reads while no run is in progress, the latest published time observed before the reads. Each frame's own time
     * is its capture interval, which can end before this time.
     */
    common::interfaces::Timestamp time = 0;
};

/**
 * @brief One RenderVar to read, and the fields to read from it.
 */
struct OutputSelection
{
    std::string path; ///< The prim path of the RenderVar.
    /** @brief Fields to read, each once: g_kSimpleField alone for a simple output, or the composite output's names. */
    std::vector<std::string> fields{ std::string(g_kSimpleField) };
};

/**
 * @brief Read the current frame of each selected RenderVar, with the same fields, from one consistent state.
 * @details Every attribute of every frame comes from the same state in one IData::readAttributes() call, so a
 * frame's metadata and values always belong to the same publication, even while the simulation steps; a provider that
 * composes a table from live reads, as a context does while no run is in progress, is only as consistent as it
 * documents. A read with fields first reads each RenderVar's `sourceName`, as currently authored, with
 * IData::read(); it selects the AOV whose fields the RenderVar holds.
 *
 * Each frame and field reports its status. A present tensor field is reshaped from its flat value to the dimensions in
 * its `shape` attribute, which holds them as a list or, as a context lays it out, as a column. A RenderVar whose
 * attributes break the output attribute contract reads as a frame of status OutputFrameStatus::eMalformed, with the
 * reason in OutputFrame::error; the other frames read normally.
 * @param[in] data Data to read, such as a context over the simulated stage or a SimulationView.
 * @param[in] renderVars RenderVar prims: explicit paths, each once, or filters. They can select different AOVs.
 * @param[in] fields Fields to read, each once: g_kSimpleField alone for a simple output, or the composite output's
 * tensor and parameter names.
 * @param[in] time Earlier simulation time to read the state after, or no value for the current state.
 * @return The frames, or the failure: StatusCode::eInvalidArgument for a repeated field, and the failures of
 * IData::readAttributes() and IData::read().
 */
ISAACSIM_SENSORS_OUTPUTS_API common::interfaces::Result<OutputFrames> readOutputFrames(
    const common::interfaces::IData& data,
    const common::interfaces::Query& renderVars,
    const std::vector<std::string>& fields = { std::string(g_kSimpleField) },
    std::optional<common::interfaces::Timestamp> time = std::nullopt);

/**
 * @brief Read the current frames of RenderVars with different fields, such as simple and composite outputs, together.
 * @details As the other overload, in one IData::readAttributes() call for all of @p selections, so the frames
 * describe the same state, unless the provider documents a table composed from live reads.
 * @param[in] data Data to read, such as a context over the simulated stage or a SimulationView.
 * @param[in] selections RenderVars to read, each once, with their fields.
 * @param[in] time Earlier simulation time to read the state after, or no value for the current state.
 * @return The frames, one per selection in order, or the failure, as the other overload; also
 * StatusCode::eInvalidArgument for a repeated RenderVar.
 */
ISAACSIM_SENSORS_OUTPUTS_API common::interfaces::Result<OutputFrames> readOutputFrames(
    const common::interfaces::IData& data,
    const std::vector<OutputSelection>& selections,
    std::optional<common::interfaces::Timestamp> time = std::nullopt);

} // namespace outputs
} // namespace sensors
} // namespace isaacsim
