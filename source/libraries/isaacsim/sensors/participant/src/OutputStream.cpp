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

#include "OutputStream.hpp"

#include "Common.hpp"

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <cstdint>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace participant
{

using outputs::details::g_kFrameEndTimeAttribute;
using outputs::details::g_kFrameIdAttribute;
using outputs::details::g_kFrameSchemaVersionAttribute;
using outputs::details::g_kFrameStartTimeAttribute;
using outputs::details::g_kFrameValidAttribute;
using outputs::details::g_kMissingDimension;
using outputs::details::g_kOutputPrefix;
using outputs::details::g_kOutputSchemaVersion;
using outputs::details::g_kShapeSuffix;
using outputs::details::g_kValueSuffix;
using outputs::details::outputAttribute;

namespace
{

using Kind = array::Dtype::Kind;

const isaacsim::common::logging::Logger g_kLogger("isaacsim.sensors.participant");

/**
 * The element type native storage holds for a DLPack type, before widening; no value for a type it cannot hold.
 * Native storage has no 8-bit or 16-bit signed integers; uint16 is widened to uint32 after the copy.
 */
std::optional<Kind> storedKind(const DLDataType& dtype)
{
    const auto mapped = array::fromDLPackDtype(dtype);
    if (!mapped || mapped->kind() == Kind::eInt8 || mapped->kind() == Kind::eInt16)
    {
        return std::nullopt;
    }
    return mapped->kind();
}

/** One row of values, for one path. */
interfaces::Values row(const array::Array& values)
{
    return interfaces::Values(values.reshape(array::Shape({ int64_t{ 1 }, static_cast<int64_t>(values.size()) })));
}

/** One scalar, for one path. */
template <typename T>
interfaces::Values scalar(T value, std::optional<Kind> kind = std::nullopt)
{
    if (kind)
    {
        return interfaces::Values(array::Array(std::vector<T>{ value }, array::Dtype(*kind)));
    }
    return interfaces::Values(array::Array(std::vector<T>{ value }));
}

/** Whether a parameter of ``shape`` is stored as a native scalar. */
bool isScalarParameter(const ProviderField& channel)
{
    return channel.parameter && (channel.shape.empty() || (channel.shape.size() == 1 && channel.shape[0] == 1));
}

} // namespace

ProviderField copyProviderField(const DLTensor& tensor, const std::string& name, bool parameter)
{
    ProviderField channel;
    channel.name = name;
    channel.parameter = parameter;
    if (tensor.device.device_type != kDLCPU)
    {
        channel.unsupported = "it is not CPU data";
        return channel;
    }
    const std::optional<Kind> kind = storedKind(tensor.dtype);
    if (!kind)
    {
        channel.unsupported = "native storage cannot hold its element type, DLPack " + array::toString(tensor.dtype);
        return channel;
    }
    if (tensor.ndim < 0 || (tensor.ndim > 0 && !tensor.shape) || tensor.dtype.lanes == 0)
    {
        channel.unsupported = "its layout is invalid";
        return channel;
    }
    // Vector lanes become a trailing dimension of scalar elements, with strides counted in scalars.
    const int64_t lanes = tensor.dtype.lanes;
    std::vector<int64_t> shape(tensor.shape, tensor.shape + tensor.ndim);
    std::vector<int64_t> strides;
    if (tensor.strides)
    {
        strides.assign(tensor.strides, tensor.strides + tensor.ndim);
    }
    int64_t count = 1;
    for (const int64_t extent : shape)
    {
        if (extent < 0 || (extent > 0 && count > std::numeric_limits<int64_t>::max() / extent))
        {
            channel.unsupported = "its dimensions are negative or overflow";
            return channel;
        }
        count *= extent;
    }
    if (lanes > 1)
    {
        if (count > std::numeric_limits<int64_t>::max() / lanes)
        {
            channel.unsupported = "its dimensions overflow";
            return channel;
        }
        count *= lanes;
        shape.push_back(lanes);
        if (!strides.empty())
        {
            // A stride of a unit dimension can be large while the data stays small, so check each one.
            for (int64_t& stride : strides)
            {
                if (stride > std::numeric_limits<int64_t>::max() / lanes ||
                    stride < std::numeric_limits<int64_t>::min() / lanes)
                {
                    channel.unsupported = "its strides overflow";
                    return channel;
                }
                stride *= lanes;
            }
            strides.push_back(1);
        }
    }
    channel.shape = shape;
    try
    {
        array::Array values = array::empty(array::Shape({ 0 }), array::Dtype(*kind));
        if (count > 0)
        {
            DLTensor scalars = tensor;
            scalars.dtype.lanes = 1;
            scalars.ndim = static_cast<int32_t>(shape.size());
            scalars.shape = shape.data();
            scalars.strides = strides.empty() ? nullptr : strides.data();
            values = array::fromDLPackBorrowed(scalars).copy().flatten();
        }
        if (*kind == Kind::eUInt16)
        {
            // Native storage has no uint16; uint32 holds every value exactly.
            values = values.toDtype(array::Dtype(Kind::eUInt32));
        }
        channel.values = std::move(values);
    }
    catch (const std::exception& error)
    {
        channel.unsupported = std::string("it cannot be copied: ") + error.what();
    }
    return channel;
}

OutputStream::OutputStream(std::string path, std::string sourceName)
    : m_path(std::move(path)), m_sourceName(std::move(sourceName))
{
}

void OutputStream::restore(const StreamState& state)
{
    m_state = state;
}

interfaces::Result<bool> OutputStream::resume(const usd::ovstage::WorldState& state, uint64_t inputOrdinal)
{
    const interfaces::Query renderVar(std::vector<std::string>{ m_path });
    auto listed = state.listAttributes(m_path, g_kOutputPrefix, inputOrdinal);
    if (!listed)
    {
        return prefixed(m_path + ": list " + g_kOutputPrefix + " attributes: ", listed.getError());
    }
    const std::vector<std::string>& names = listed.getValue();
    const std::string valueSuffix = std::string(":") + g_kValueSuffix;
    const std::string shapeSuffix = std::string(":") + g_kShapeSuffix;
    const auto endsWith = [](const std::string& name, const std::string& suffix)
    { return name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0; };
    m_earlier.clear();
    m_unknown.clear();
    // How each value attribute is stored, so a field with the same layout can store over it.
    for (const std::string& name : names)
    {
        if (!endsWith(name, valueSuffix))
        {
            continue;
        }
        auto value = state.read(renderVar, name, inputOrdinal);
        if (!value && !interfaces::details::isAbsent(value.getError()))
        {
            // A transient failure must not leave the field unknown, which would invalidate every frame.
            return prefixed(m_path + ": read " + name + ": ", value.getError());
        }
        const auto* numbers = value ? std::get_if<array::Array>(&value.getValue().getStorage()) : nullptr;
        if (!numbers)
        {
            continue; // absent, or not a numeric array: its type is unknown
        }
        const std::string shape = name.substr(0, name.size() - valueSuffix.size()) + shapeSuffix;
        const bool scalar = std::find(names.begin(), names.end(), shape) == names.end();
        m_earlier.emplace(name, StreamField{ numbers->dtype().kind(), scalar, {} });
    }
    // An attribute whose value attribute holds no numbers has an unknown type; a shape goes with its value.
    for (const std::string& name : names)
    {
        const std::string value =
            endsWith(name, shapeSuffix) ? name.substr(0, name.size() - shapeSuffix.size()) + valueSuffix : name;
        if (!m_earlier.count(value))
        {
            m_unknown.insert(name);
        }
    }
    m_state.settled = m_earlier.empty();

    auto read = state.read(renderVar, g_kFrameIdAttribute, inputOrdinal);
    if (!read)
    {
        if (interfaces::details::isAbsent(read.getError()))
        {
            return false; // never published: the stream starts at zero
        }
        return prefixed(m_path + ": read " + g_kFrameIdAttribute + ": ", read.getError());
    }
    const auto* numbers = std::get_if<array::Array>(&read.getValue().getStorage());
    if (!numbers || numbers->size() != 1)
    {
        return failure(m_path + ": " + g_kFrameIdAttribute + " is not one number");
    }
    m_state.nextFrameId = numbers->item<uint64_t>() + 1;
    return true;
}

bool OutputStream::publish(const ProviderFrame& frame, std::vector<usd::ovstage::AttributeWrite>& writes)
{
    std::string invalid; // why the frame is invalid; empty when it is valid
    const auto reject = [&](std::string reason)
    {
        if (invalid.empty())
        {
            invalid = std::move(reason);
        }
    };
    if (frame.startTime > frame.endTime)
    {
        reject("its capture interval [" + std::to_string(frame.startTime) + ", " + std::to_string(frame.endTime) +
               "] ns ends before it starts");
    }
    // Attribute names of this frame's fields; the stream's own simple flag is set only by a valid frame.
    const auto attributeOf = [&](const std::string& field, const char* suffix)
    { return outputAttribute(m_sourceName, frame.simple ? std::string() : field, suffix); };
    const auto form = [](Kind dtype, bool scalar)
    { return array::Dtype(dtype).toString() + (scalar ? " scalar" : " array"); };

    // The fields this frame publishes, by field name, with how each is stored.
    std::map<std::string, std::pair<const ProviderField*, StreamField>> published;
    std::set<std::string> seen; // every field name of the frame, also of fields it cannot publish
    for (const ProviderField* channel : frame.fields)
    {
        const std::string& field = channel->name;
        if (field.empty() && !frame.simple)
        {
            // The attribute of a composite field without a name would be the attribute of a simple output.
            _report("unnamed", "excludes a field without a name");
            continue;
        }
        if (!seen.insert(field).second)
        {
            // A later schema version handles a tensor and a parameter that share a name.
            reject("it has two fields named " + field + ", which this schema version cannot store");
            continue;
        }
        if (!channel->values)
        {
            if (frame.simple)
            {
                // The single field of a simple output is the whole output.
                reject("its field " + field + " cannot be published: " + channel->unsupported);
            }
            else
            {
                _report("excluded:" + field, "excludes the field " + field + " because " + channel->unsupported);
            }
            continue;
        }
        StreamField state{ channel->values->dtype().kind(), isScalarParameter(*channel), {} };
        // The stage keeps the type an attribute was first stored with, by this run or an earlier one.
        const StreamField* stored = nullptr;
        if (const auto known = m_state.fields.find(field); known != m_state.fields.end())
        {
            stored = &known->second;
        }
        else if (const auto earlier = m_earlier.find(attributeOf(field, g_kValueSuffix)); earlier != m_earlier.end())
        {
            stored = &earlier->second;
        }
        if (stored)
        {
            // A parameter stored as an array stays one when a frame holds a single element.
            if (!stored->scalar && state.scalar && stored->dtype == state.dtype)
            {
                state.scalar = false;
            }
            if (stored->dtype != state.dtype || stored->scalar != state.scalar)
            {
                // Providers keep the type of an output for the life of a sensor; a stage of an earlier run with
                // another type needs a reset.
                reject("field " + field + " is stored as " + form(stored->dtype, stored->scalar) + " and is now " +
                       form(state.dtype, state.scalar) + ", which the stage cannot store");
            }
        }
        // Usually no earlier attribute has an unknown type, so the names are built only when one has.
        if (!m_unknown.empty())
        {
            for (const char* suffix : { g_kValueSuffix, g_kShapeSuffix })
            {
                if (const std::string attribute = attributeOf(field, suffix); m_unknown.count(attribute))
                {
                    reject("an earlier run left " + attribute + ", whose type is unknown");
                }
            }
        }
        published.emplace(field, std::make_pair(channel, state));
    }
    // A scalar parameter cannot be marked missing, so a frame must not omit one it published before.
    for (const auto& [field, state] : m_state.fields)
    {
        if (state.scalar && !published.count(field))
        {
            reject("it omits the parameter " + field + ", which it published before");
        }
    }

    if (!invalid.empty())
    {
        if (m_logged.first("invalid", invalid))
        {
            ISAACSIM_LOG_WARNING(g_kLogger, "{} ({}): invalidating the output: {}", m_path, m_sourceName, invalid);
        }
        invalidate(writes);
        return false;
    }
    m_logged.forget("invalid");
    m_state.simple = frame.simple;

    _writeFrame(true, writes);
    writes.push_back({ { m_path }, g_kFrameStartTimeAttribute, scalar(frame.startTime) });
    writes.push_back({ { m_path }, g_kFrameEndTimeAttribute, scalar(frame.endTime) });
    std::set<std::string> written;
    for (auto& [field, entry] : published)
    {
        auto& [channel, state] = entry;
        written.insert(_attribute(field, g_kValueSuffix));
        if (state.scalar)
        {
            writes.push_back({ { m_path }, _attribute(field, g_kValueSuffix), interfaces::Values(*channel->values) });
        }
        else
        {
            writes.push_back({ { m_path }, _attribute(field, g_kValueSuffix), row(*channel->values) });
            // The stage keeps the latest value, so an unchanged shape needs no write.
            const auto known = m_state.fields.find(field);
            if (known == m_state.fields.end() || known->second.shape != channel->shape)
            {
                writes.push_back({ { m_path },
                                   _attribute(field, g_kShapeSuffix),
                                   row(array::Array(std::vector<int64_t>(channel->shape))) });
            }
            state.shape = channel->shape;
        }
    }
    // A tensor field this frame omits must not keep the previous frame's values.
    for (auto& [field, state] : m_state.fields)
    {
        if (!published.count(field))
        {
            written.insert(_attribute(field, g_kValueSuffix));
            _clearTensor(field, state, writes);
        }
    }
    for (const auto& [field, entry] : published)
    {
        m_state.fields.insert_or_assign(field, entry.second);
    }
    _settleEarlier(written, writes);
    return true;
}

void OutputStream::invalidate(std::vector<usd::ovstage::AttributeWrite>& writes)
{
    _writeFrame(false, writes);
    std::set<std::string> written;
    for (auto& [field, state] : m_state.fields)
    {
        written.insert(_attribute(field, g_kValueSuffix));
        if (!state.scalar)
        {
            _clearTensor(field, state, writes);
        }
    }
    _settleEarlier(written, writes);
}

void OutputStream::_settleEarlier(const std::set<std::string>& written, std::vector<usd::ovstage::AttributeWrite>& writes)
{
    if (m_state.settled)
    {
        return;
    }
    m_state.settled = true;
    const std::string valueSuffix = std::string(":") + g_kValueSuffix;
    const std::vector<int64_t> missing{ g_kMissingDimension };
    for (const auto& [attribute, stored] : m_earlier)
    {
        if (written.count(attribute))
        {
            continue; // this run stores the field
        }
        if (stored.scalar)
        {
            // A scalar cannot be marked missing, and the participant does not remove attributes.
            _report("earlier:" + attribute, "keeps " + attribute + " of an earlier run, which this run does not publish");
            continue;
        }
        // Marked missing in its stored type, so no value of the earlier run reads as current.
        const std::string shape = attribute.substr(0, attribute.size() - valueSuffix.size()) + ":" + g_kShapeSuffix;
        writes.push_back({ { m_path }, attribute, row(array::empty(array::Shape({ 0 }), array::Dtype(stored.dtype))) });
        writes.push_back({ { m_path }, shape, row(array::Array(missing)) });
    }
}

void OutputStream::_writeFrame(bool valid, std::vector<usd::ovstage::AttributeWrite>& writes)
{
    if (!m_state.schemaWritten)
    {
        writes.push_back({ { m_path }, g_kFrameSchemaVersionAttribute, scalar<uint32_t>(g_kOutputSchemaVersion) });
        m_state.schemaWritten = true;
    }
    writes.push_back({ { m_path }, g_kFrameValidAttribute, scalar<uint8_t>(valid ? 1 : 0, Kind::eBool) });
    writes.push_back({ { m_path }, g_kFrameIdAttribute, scalar<uint64_t>(m_state.nextFrameId++) });
}

void OutputStream::_clearTensor(const std::string& field,
                                StreamField& state,
                                std::vector<usd::ovstage::AttributeWrite>& writes) const
{
    const std::vector<int64_t> missing{ g_kMissingDimension };
    if (state.shape == missing)
    {
        return; // already missing, with no values
    }
    writes.push_back({ { m_path },
                       _attribute(field, g_kValueSuffix),
                       row(array::empty(array::Shape({ 0 }), array::Dtype(state.dtype))) });
    writes.push_back({ { m_path }, _attribute(field, g_kShapeSuffix), row(array::Array(missing)) });
    state.shape = missing;
}

std::string OutputStream::_attribute(const std::string& field, const char* suffix) const
{
    return outputAttribute(m_sourceName, m_state.simple ? std::string() : field, suffix);
}

void OutputStream::_report(const std::string& key, const std::string& message)
{
    if (m_logged.first("", key))
    {
        ISAACSIM_LOG_WARNING(g_kLogger, "{} ({}): {}", m_path, m_sourceName, message);
    }
}

} // namespace participant
} // namespace sensors
} // namespace isaacsim
