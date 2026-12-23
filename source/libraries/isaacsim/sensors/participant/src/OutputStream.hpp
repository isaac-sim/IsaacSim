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
 * @brief Current-frame publication of one sensor output stream: one AOV on one RenderVar.
 */

#pragma once

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/sensors/participant/Export.h>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{

/** How many distinct reasons a scope logs; past it, further reasons are not logged. */
constexpr size_t g_kMaxReportedReasons = 64;

/**
 * @brief The reasons logged for each scope, such as a RenderProduct, so that each is logged once.
 *
 * @details A scope logs at most g_kMaxReportedReasons distinct reasons, which keeps a reason with changing details from
 * growing the record without end.
 */
class LogOnce
{
public:
    /** @return Whether @p reason is new for @p scope, which then records it. */
    bool first(const std::string& scope, const std::string& reason)
    {
        std::set<std::string>& logged = m_logged[scope];
        return logged.size() < g_kMaxReportedReasons && logged.insert(reason).second;
    }

    /** @brief Forget what @p scope logged, so its reasons are logged again. */
    void forget(const std::string& scope)
    {
        m_logged.erase(scope);
    }

    /** @brief Forget every scope but @p scopes, which are sorted, and the empty scope. */
    void keep(const std::vector<std::string>& scopes)
    {
        for (auto scope = m_logged.begin(); scope != m_logged.end();)
        {
            // The empty scope is the participant's own.
            scope = scope->first.empty() || std::binary_search(scopes.begin(), scopes.end(), scope->first) ?
                        std::next(scope) :
                        m_logged.erase(scope);
        }
    }

private:
    std::map<std::string, std::set<std::string>> m_logged;
};

/**
 * @brief One tensor or parameter of a mapped sensor output, copied for publication.
 */
struct ProviderField
{
    std::string name; ///< Tensor or parameter name.
    bool parameter = false; ///< Whether the channel is a CPU parameter rather than a tensor.
    /**
     * @brief The values as a contiguous one-dimensional CPU array, in their stored type.
     *
     * @details No value when the channel cannot be published; #unsupported then says why.
     */
    std::optional<common::array::Array> values;
    std::vector<int64_t> shape; ///< Logical dimensions. Vector lanes are a trailing dimension.
    std::string unsupported; ///< Why the channel cannot be published; empty when it can.
};

/**
 * @brief Copy a mapped tensor or parameter for publication.
 *
 * @details
 * The function copies the values in logical row-major order. Vector lanes become a trailing dimension. A uint16 element
 * type is widened to uint32 without changing the values. A channel that is not CPU data, has an element type that
 * native storage cannot hold, or has an invalid layout is returned without values and with the reason.
 *
 * @param[in] tensor DLPack descriptor of the channel. Its payload must remain valid during the call.
 * @param[in] name Name of the channel.
 * @param[in] parameter Whether the channel is a CPU parameter.
 *
 * @return The copied channel.
 */
ISAACSIM_SENSORS_PARTICIPANT_API ProviderField copyProviderField(const DLTensor& tensor,
                                                                 const std::string& name,
                                                                 bool parameter);

/**
 * @brief One frame of one stream: the capture interval and the fields of the AOV.
 */
struct ProviderFrame
{
    common::interfaces::Timestamp startTime = 0; ///< Start of the measurement, in simulation nanoseconds.
    common::interfaces::Timestamp endTime = 0; ///< End of the measurement, in simulation nanoseconds.
    /**
     * @brief Whether the AOV is a simple output: one tensor that is the whole AOV.
     *
     * @details The field of a simple output is named after the AOV, and its attributes omit the field component.
     */
    bool simple = false;
    std::vector<const ProviderField*> fields; ///< Fields of the AOV, borrowed for the call that takes the frame.
};

/**
 * @brief How the stage stores one field: by this stream, or by an earlier participant on the same RenderVar.
 */
struct StreamField
{
    common::array::Dtype::Kind dtype = common::array::Dtype::Kind::eBool; ///< Stored element type.
    bool scalar = false; ///< A native scalar, which has no shape attribute; otherwise a value array and a shape.
    std::vector<int64_t> shape; ///< Shape attribute as last written; `[-1]` while the field is missing.
};

/**
 * @brief The publication state of one stream that publish() and invalidate() change.
 *
 * @details It is what a failed activation must restore, so the stream matches the stage again: the frame identity, the
 * fields written so far, and whether the attributes of an earlier run were settled. The stream's names, the attributes
 * of an earlier run, and its logged diagnostics are not part of it.
 */
struct StreamState
{
    bool simple = false; ///< Whether the AOV was published as a simple output.
    uint64_t nextFrameId = 0; ///< The `sensor:frame:frameId` of the next publication.
    bool schemaWritten = false; ///< Whether `sensor:frame:schemaVersion`, which never changes, was written.
    bool settled = true; ///< Whether the earlier attributes that this run does not store were marked missing.
    std::map<std::string, StreamField> fields; ///< Written fields, by field name.
};

/**
 * @brief Publication state of one stream: the AOV that one RenderVar requests.
 *
 * @details
 * The stream writes the common frame attributes under `sensor:frame:` and the AOV fields under
 * `sensor:output:<sourceName>:`. It remembers the fields it has written, so a frame that omits a field clears it, and
 * it counts publications for `sensor:frame:frameId`.
 *
 * Frame state of the RenderVar (`sensor:frame:valid`), with `frameId` advancing on every publish() and invalidate():
 *
 * | From              | Event                                         | To        |
 * |-------------------|-----------------------------------------------|-----------|
 * | none, valid, invalid | publish() of a frame that passes the checks | valid     |
 * | none, valid, invalid | publish() of a frame that fails a check     | invalid   |
 * | none, valid, invalid | invalidate()                                | invalid   |
 *
 * A check that fails because a field's type or form differs from the type the stage stores fails again for every
 * frame while it differs, so the RenderVar stays invalid until the provider sends the stored type again.
 *
 * State of each field: a tensor or array field is present (its `shape` is the logical shape) or missing (`shape`
 * `[-1]`, empty value); a frame that omits it, or an invalidation, makes it missing. A scalar parameter is present
 * from its first publication; a frame that omits it is invalid. No attribute is removed.
 *
 * Attributes of an earlier run, which resume() finds, are settled once, by the first publish() or invalidate(): a
 * field that this run stores with the same type and form takes its attributes over, the other earlier arrays are
 * marked missing, and the other earlier scalars stay.
 */
class ISAACSIM_SENSORS_PARTICIPANT_API OutputStream
{
public:
    /**
     * @brief Create the stream of one RenderVar.
     *
     * @param[in] path Prim path of the RenderVar.
     * @param[in] sourceName The `sourceName` of the RenderVar, which identifies the AOV.
     */
    OutputStream(std::string path, std::string sourceName);

    /** @brief Prim path of the RenderVar. */
    const std::string& path() const noexcept
    {
        return m_path;
    }

    /** @brief The `sourceName` of the RenderVar, which names the output it publishes. */
    const std::string& sourceName() const noexcept
    {
        return m_sourceName;
    }

    /**
     * @brief Take over what an earlier participant, or an earlier sensor of the product, left on the RenderVar.
     *
     * @details
     * Call it once, before the first publish() or invalidate(). The stream continues the frame identity that the
     * stage holds, and reads how each output attribute of the RenderVar is stored. It removes no attribute. A field
     * stores over the attributes of the same name when they have its element type and form; a field with another type
     * or form, or over an attribute that holds no numbers, makes every frame invalid, because the stage keeps the
     * stored type until it is reset.
     *
     * @param[in] state World state to read through.
     * @param[in] inputOrdinal Sealed ordinal to read at.
     *
     * @return Whether the stage holds an earlier frame of the RenderVar, or an error if its frame identity or its
     *         output attributes cannot be read.
     */
    common::interfaces::Result<bool> resume(const usd::ovstage::WorldState& state, uint64_t inputOrdinal);

    /** @brief The publication state that publish() and invalidate() change. */
    const StreamState& state() const noexcept
    {
        return m_state;
    }

    /**
     * @brief Restore a publication state that state() returned.
     *
     * @param[in] state State to restore.
     */
    void restore(const StreamState& state);

    /**
     * @brief Prepare the publication of one frame.
     *
     * @details
     * The function publishes every field of the frame as the provider delivers it, in its own element type and shape:
     * it trims, reorders and type-checks nothing, since the provider marks whether the frame is valid. It checks the
     * capture interval's order, that no two fields share a name, that each field keeps the type and form the stage
     * stores it with, and that no scalar parameter published before is omitted. A parameter stored as an array stays an
     * array when a frame holds a single element. Providers keep their output types for the life of a sensor, so a frame
     * whose field changes type is invalid, and so is every later frame while the type differs. A frame that passes
     * the checks becomes the current frame: the function writes the common frame attributes with `valid` true and
     * every field, and sets each tensor field that the frame omits to the missing shape. A frame that fails a check
     * invalidates the stream instead, as invalidate() does, and the function logs each reason once until the stream
     * publishes a valid frame. The single field of a simple output that native storage cannot hold invalidates the
     * frame; such a field of a composite output is excluded with a diagnostic that the function logs once. The
     * function removes no attribute.
     *
     * @param[in] frame The frame.
     * @param[in,out] writes List that receives the writes.
     *
     * @return Whether the frame became the current frame.
     */
    bool publish(const ProviderFrame& frame, std::vector<usd::ovstage::AttributeWrite>& writes);

    /**
     * @brief Prepare the invalidation of the current frame.
     *
     * @details
     * The function writes `valid` false and the next frame identity, and sets every tensor field that the stream has
     * written to the missing shape with no values, so no stale bulk data remains. Parameters keep their attributes and
     * their values, which have no meaning while `valid` is false. The capture interval is not written.
     *
     * @param[in,out] writes List that receives the writes.
     */
    void invalidate(std::vector<usd::ovstage::AttributeWrite>& writes);

private:
    void _writeFrame(bool valid, std::vector<usd::ovstage::AttributeWrite>& writes);
    void _clearTensor(const std::string& field, StreamField& state, std::vector<usd::ovstage::AttributeWrite>& writes) const;
    std::string _attribute(const std::string& field, const char* suffix) const;
    void _report(const std::string& key, const std::string& message);
    void _settleEarlier(const std::set<std::string>& written, std::vector<usd::ovstage::AttributeWrite>& writes);

    std::string m_path;
    std::string m_sourceName;
    StreamState m_state; // what publish() and invalidate() change, which state() and restore() save and restore
    std::map<std::string, StreamField> m_earlier; // value attributes of an earlier participant, by name
    std::set<std::string> m_unknown; // attributes of an earlier participant whose type is unknown
    // Diagnostics already logged: "" for the stream's own, "invalid" for the reasons of the current invalid frames.
    LogOnce m_logged;
};

} // namespace participant
} // namespace sensors
} // namespace isaacsim
