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

#include "isaacsim/sensors/outputs/OutputFrames.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace sensors
{
namespace outputs
{

namespace interfaces = isaacsim::common::interfaces;
namespace array = isaacsim::common::array;
using details::g_kFrameEndTimeAttribute;
using details::g_kFrameIdAttribute;
using details::g_kFrameSchemaVersionAttribute;
using details::g_kFrameStartTimeAttribute;
using details::g_kFrameValidAttribute;
using details::g_kMissingDimension;
using details::g_kOutputSchemaVersion;
using details::g_kShapeSuffix;
using details::g_kValueSuffix;
using details::outputAttribute;

namespace
{

interfaces::Unexpected invalid(std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, std::move(message), {} });
}

// The frame attributes lead each read, then each field's value and shape.
constexpr size_t g_kValid = 0;
constexpr size_t g_kFrameId = 1;
constexpr size_t g_kStartTime = 2;
constexpr size_t g_kEndTime = 3;
constexpr size_t g_kSchemaVersion = 4;

// One value of a frame attribute, or no value when the RenderVar does not hold it; a row of another size is malformed.
template <typename T>
interfaces::Result<std::optional<T>> single(const std::optional<array::Array>& row,
                                            const char* attribute,
                                            const std::string& path)
{
    if (!row)
    {
        return std::optional<T>();
    }
    if (row->size() != 1)
    {
        return invalid(path + ": " + attribute + " holds " + std::to_string(row->size()) + " values, not one");
    }
    return std::optional<T>(row->item<T>());
}

// One frame time, which the contract stores as int64 nanoseconds, or no value when the RenderVar does not hold it.
interfaces::Result<std::optional<interfaces::Timestamp>> time(const std::optional<array::Array>& row,
                                                              const char* attribute,
                                                              const std::string& path)
{
    if (row && row->dtype().kind() != array::Dtype::Kind::eInt64)
    {
        return invalid(path + ": " + attribute + " holds " + row->dtype().toString() + ", not int64 nanoseconds");
    }
    return single<interfaces::Timestamp>(row, attribute, path);
}

// One field of a valid frame: its status and, when present, its values in their logical shape.
interfaces::Result<OutputField> readField(const std::string& name,
                                          const std::optional<array::Array>& value,
                                          const std::optional<array::Array>& shape,
                                          const std::string& attribute,
                                          const std::string& path)
{
    if (!value)
    {
        return OutputField{ name, OutputFieldStatus::eNotHeld, std::nullopt };
    }
    if (!shape)
    {
        // A parameter has no shape: it reads as stored.
        return OutputField{ name, OutputFieldStatus::ePresent, value };
    }
    // A context lays out an array of scalars with one component per element, so a list of dimensions can also arrive
    // as a column.
    const bool column = shape->ndim() == 2 && shape->shape()[1] == 1;
    if (shape->ndim() != 1 && !column)
    {
        return invalid(path + ": the shape of " + attribute + " is not a list of dimensions");
    }
    const auto dimensions =
        (column ? shape->reshape(array::Shape({ shape->shape()[0] })) : *shape).get<std::vector<int64_t>>();
    if (dimensions.size() == 1 && dimensions.front() == g_kMissingDimension)
    {
        return OutputField{ name, OutputFieldStatus::eMissing, std::nullopt };
    }
    size_t count = 1;
    for (const auto dimension : dimensions)
    {
        if (dimension < 0 ||
            (dimension != 0 && count > std::numeric_limits<size_t>::max() / static_cast<size_t>(dimension)))
        {
            return invalid(path + ": " + attribute + " has an invalid shape");
        }
        count *= static_cast<size_t>(dimension);
    }
    if (count != value->size())
    {
        return invalid(path + ": " + attribute + " holds " + std::to_string(value->size()) +
                       " values, but its shape holds " + std::to_string(count));
    }
    return OutputField{ name, OutputFieldStatus::ePresent, value->reshape(array::Shape(dimensions)) };
}

// The `sourceName` of a RenderVar, which selects the AOV whose fields the RenderVar holds.
constexpr char g_kSourceNameAttribute[] = "sourceName";

interfaces::Result<void> check(const std::vector<std::string>& fields)
{
    std::set<std::string_view> unique;
    for (const auto& field : fields)
    {
        if (!unique.insert(field).second)
        {
            return invalid("A read of output frames names field '" + field + "' more than once");
        }
    }
    return {};
}

// Fill one frame from its row of a table: its status and, for a valid frame, its capture interval and its fields, whose
// value columns are at `columns`. Fails for attributes that break the output attribute contract, such as a frame
// attribute with more than one value or a shape that does not match its values, and with `aovError`, when set, for a
// valid frame.
template <typename Cell>
interfaces::Result<void> readFrame(OutputFrame& frame,
                                   const std::vector<std::string>& fields,
                                   const std::vector<size_t>& columns,
                                   const std::vector<std::string>& attributes,
                                   const std::string& aovError,
                                   const Cell& cell)
{
    auto id = single<uint64_t>(cell(g_kFrameId), g_kFrameIdAttribute, frame.path);
    if (!id)
    {
        return interfaces::Unexpected(std::move(id.getError()));
    }
    frame.frameId = id.getValue();
    auto valid = single<bool>(cell(g_kValid), g_kFrameValidAttribute, frame.path);
    if (!valid)
    {
        return interfaces::Unexpected(std::move(valid.getError()));
    }
    auto schema = single<uint32_t>(cell(g_kSchemaVersion), g_kFrameSchemaVersionAttribute, frame.path);
    if (!schema)
    {
        return interfaces::Unexpected(std::move(schema.getError()));
    }
    if (!frame.frameId && !valid.getValue())
    {
        frame.status = OutputFrameStatus::eUnpublished;
    }
    else if (schema.getValue() != std::optional<uint32_t>(g_kOutputSchemaVersion))
    {
        frame.status = OutputFrameStatus::eUnsupportedSchema;
    }
    else
    {
        frame.status = valid.getValue().value_or(false) ? OutputFrameStatus::eValid : OutputFrameStatus::eInvalid;
    }
    // Only a valid frame's capture interval and fields are read.
    if (!frame.valid())
    {
        return {};
    }
    auto start = time(cell(g_kStartTime), g_kFrameStartTimeAttribute, frame.path);
    if (!start)
    {
        return interfaces::Unexpected(std::move(start.getError()));
    }
    auto end = time(cell(g_kEndTime), g_kFrameEndTimeAttribute, frame.path);
    if (!end)
    {
        return interfaces::Unexpected(std::move(end.getError()));
    }
    frame.startTime = start.getValue().value_or(0);
    frame.endTime = end.getValue().value_or(0);
    if (!aovError.empty())
    {
        return invalid(aovError);
    }
    frame.fields.reserve(fields.size());
    for (size_t index = 0; index < fields.size(); ++index)
    {
        const size_t column = columns[index];
        auto field = readField(fields[index], cell(column), cell(column + 1), attributes[column], frame.path);
        if (!field)
        {
            return interfaces::Unexpected(std::move(field.getError()));
        }
        frame.fields.push_back(std::move(field.getValue()));
    }
    return {};
}

// The AOV of a RenderVar whose fields are read: the sourceName that selects it, or why the RenderVar selects none.
struct Aov
{
    std::string sourceName;
    std::string error;
};

// Read the sourceName of the RenderVars at `rows` of `paths` into `aovs`, as currently authored. A RenderVar that lacks
// it fails a read of several, so it is set aside and the others are read again. A read of several that fails
// otherwise, as when one sourceName has another type than the others, reads each RenderVar alone.
interfaces::Result<void> readSourceNames(const interfaces::IData& data,
                                         const std::vector<std::string>& paths,
                                         std::vector<size_t> rows,
                                         std::vector<Aov>& aovs)
{
    while (!rows.empty())
    {
        std::vector<std::string> selected;
        selected.reserve(rows.size());
        for (const size_t row : rows)
        {
            selected.push_back(paths[row]);
        }
        auto read = data.read(interfaces::Query(std::move(selected)), g_kSourceNameAttribute);
        if (read)
        {
            const auto& storage = read.getValue().getStorage();
            const auto* names = std::get_if<interfaces::Values::StringList>(&storage);
            const auto* name = std::get_if<std::string>(&storage);
            for (size_t index = 0; index < rows.size(); ++index)
            {
                const std::string& path = paths[rows[index]];
                Aov& aov = aovs[rows[index]];
                if (names && names->size() == rows.size())
                {
                    aov.sourceName = (*names)[index];
                }
                else if (name && rows.size() == 1)
                {
                    aov.sourceName = *name;
                }
                else
                {
                    aov.error = path + ": the RenderVar's sourceName is not text";
                    continue;
                }
                if (aov.sourceName.empty())
                {
                    aov.error = path + ": the RenderVar's sourceName is empty, so it selects no AOV";
                }
            }
            return {};
        }
        const auto& status = read.getError();
        if (interfaces::details::isAbsent(status))
        {
            const auto absent = status.details.find(std::string(interfaces::details::g_kAbsentPathDetail));
            const auto* path = absent == status.details.end() ? nullptr : std::get_if<std::string>(&absent->second);
            const auto row =
                !path ? rows.end() :
                        std::find_if(rows.begin(), rows.end(), [&](size_t index) { return paths[index] == *path; });
            if (row != rows.end())
            {
                aovs[*row].error = paths[*row] + ": the RenderVar holds a valid frame but no sourceName";
                rows.erase(row);
                continue;
            }
        }
        if (rows.size() == 1)
        {
            return interfaces::Unexpected(status);
        }
        for (const size_t row : rows)
        {
            if (auto alone = readSourceNames(data, paths, { row }, aovs); !alone)
            {
                return alone;
            }
        }
        return {};
    }
    return {};
}

// The fields each selected prim reads: with one request, every prim reads it; otherwise prim i reads request i.
using Requests = std::vector<const std::vector<std::string>*>;

const std::vector<std::string>& fieldsOf(const Requests& requests, size_t row)
{
    return *requests[requests.size() == 1 ? 0 : row];
}

// The prims of a read with fields and the AOV of each.
struct Resolution
{
    std::optional<interfaces::Query> resolved; // The prims that filters select, or no value for an explicit list.
    interfaces::Timestamp time = 0; // Time of the read that resolved the filters.
    std::vector<size_t> named; // The rows whose request names fields.
    std::vector<Aov> aovs; // One per selected prim.
};

// Resolve the prims of a read with fields and read their AOVs. A prim's sourceName names the columns of its fields, so
// a selection by filters first resolves the prims it selects with one read; then the sourceName of each prim whose
// request names fields is read.
interfaces::Result<void> resolve(const interfaces::IData& data,
                                 const interfaces::Query& paths,
                                 const Requests& requests,
                                 std::optional<interfaces::Timestamp> time,
                                 Resolution& resolution)
{
    const auto* selected = interfaces::details::QueryAccess::pathList(paths);
    if (!selected)
    {
        auto read = data.readAttributes(paths, { g_kFrameValidAttribute }, time);
        if (!read)
        {
            return interfaces::Unexpected(std::move(read.getError()));
        }
        resolution.time = read.getValue().time;
        resolution.resolved.emplace(std::move(read.getValue().paths));
        selected = interfaces::details::QueryAccess::pathList(*resolution.resolved);
    }
    for (size_t row = 0; row < selected->size(); ++row)
    {
        if (!fieldsOf(requests, row).empty())
        {
            resolution.named.push_back(row);
        }
    }
    resolution.aovs.resize(selected->size());
    return readSourceNames(data, *selected, resolution.named, resolution.aovs);
}

// The attributes one read takes and, for each prim, the value column of each of its fields.
struct Layout
{
    std::vector<std::string> attributes;
    std::vector<std::vector<size_t>> rowColumns;
};

// Lay out the columns of a read: the frame attributes, then each field of each AOV as a value column followed by its
// shape column. RenderVars of the AOV that read the field share them; RenderVars of other AOVs hold no value in them.
Layout layOut(const Requests& requests, const Resolution& resolution)
{
    Layout layout{ { g_kFrameValidAttribute, g_kFrameIdAttribute, g_kFrameStartTimeAttribute, g_kFrameEndTimeAttribute,
                     g_kFrameSchemaVersionAttribute },
                   std::vector<std::vector<size_t>>(resolution.aovs.size()) };
    std::map<std::pair<std::string_view, std::string_view>, size_t> columns;
    for (const size_t row : resolution.named)
    {
        const Aov& aov = resolution.aovs[row];
        if (!aov.error.empty())
        {
            continue;
        }
        for (const auto& field : fieldsOf(requests, row))
        {
            const auto [found, added] = columns.try_emplace({ aov.sourceName, field }, layout.attributes.size());
            if (added)
            {
                layout.attributes.push_back(outputAttribute(aov.sourceName, field, g_kValueSuffix));
                layout.attributes.push_back(outputAttribute(aov.sourceName, field, g_kShapeSuffix));
            }
            layout.rowColumns[row].push_back(found->second);
        }
    }
    return layout;
}

// Assemble the frames from the table of one read, one per row. `rows` is the number of rows the read must answer, or no
// value when it selects one request's prims by an explicit list without fields, whose rows the table names.
interfaces::Result<OutputFrames> assemble(const interfaces::AttributeTable& table,
                                          const Requests& requests,
                                          Layout layout,
                                          std::vector<Aov> aovs,
                                          std::optional<size_t> rows)
{
    if (table.columns.size() != layout.attributes.size() || (rows && table.paths.size() != *rows))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInternalError, "The read answered other rows or columns than requested", {} });
    }
    OutputFrames frames;
    frames.time = table.time;
    frames.frames.resize(table.paths.size());
    aovs.resize(table.paths.size());
    layout.rowColumns.resize(table.paths.size());
    for (size_t row = 0; row < table.paths.size(); ++row)
    {
        OutputFrame& frame = frames.frames[row];
        frame.path = table.paths[row];
        const auto& fields = fieldsOf(requests, row);
        const auto cell = [&](size_t column) -> const std::optional<array::Array>&
        { return table.columns[column].rows[row]; };
        // A RenderVar whose attributes break the contract is reported in its own frame; the others read normally. A
        // frame that is not valid reads by its frame attributes alone, whatever its RenderVar's sourceName.
        if (auto read = readFrame(frame, fields, layout.rowColumns[row], layout.attributes, aovs[row].error, cell); !read)
        {
            frame.status = OutputFrameStatus::eMalformed;
            frame.error = std::move(read.getError().message);
            frame.startTime = 0;
            frame.endTime = 0;
        }
        if (!frame.valid())
        {
            frame.fields.clear();
            for (const auto& name : fields)
            {
                frame.fields.push_back(OutputField{ name, OutputFieldStatus::eFrameNotValid, std::nullopt });
            }
        }
    }
    return frames;
}

// Read the frames of the selected prims, one request per prim or one for all. The sourceName of each prim whose request
// names fields comes first; then one call reads every frame attribute and the fields of every AOV, so the frames,
// metadata and values alike, describe one state.
interfaces::Result<OutputFrames> readFrames(const interfaces::IData& data,
                                            const interfaces::Query& paths,
                                            const Requests& requests,
                                            std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.sensors.outputs");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "outputs.readOutputFrames");

    for (const auto* request : requests)
    {
        if (auto valid = check(*request); !valid)
        {
            return interfaces::Unexpected(std::move(valid.getError()));
        }
    }
    // An explicit list of no paths selects no frames, as an empty list of selections does.
    if (const auto* listed = interfaces::details::QueryAccess::pathList(paths); listed && listed->empty())
    {
        return OutputFrames{};
    }
    Resolution resolution;
    const bool withFields =
        std::any_of(requests.begin(), requests.end(), [](const auto* request) { return !request->empty(); });
    if (withFields)
    {
        if (auto resolved = resolve(data, paths, requests, time, resolution); !resolved)
        {
            return interfaces::Unexpected(std::move(resolved.getError()));
        }
        // Filters that select no prim select no frames, at the time of the read that resolved them.
        if (resolution.resolved && interfaces::details::QueryAccess::pathList(*resolution.resolved)->empty())
        {
            OutputFrames frames;
            frames.time = resolution.time;
            return frames;
        }
    }
    Layout layout = layOut(requests, resolution);
    auto read = data.readAttributes(resolution.resolved ? *resolution.resolved : paths, layout.attributes, time);
    if (!read)
    {
        return interfaces::Unexpected(std::move(read.getError()));
    }
    // A read with fields answers one row per selected prim, and a read of several requests one per request.
    std::optional<size_t> rows;
    if (withFields)
    {
        rows = resolution.aovs.size();
    }
    else if (requests.size() != 1)
    {
        rows = requests.size();
    }
    return assemble(read.getValue(), requests, std::move(layout), std::move(resolution.aovs), rows);
}

} // namespace

interfaces::Result<OutputFrames> readOutputFrames(const interfaces::IData& data,
                                                  const interfaces::Query& renderVars,
                                                  const std::vector<std::string>& fields,
                                                  std::optional<interfaces::Timestamp> time)
{
    return readFrames(data, renderVars, { &fields }, time);
}

interfaces::Result<OutputFrames> readOutputFrames(const interfaces::IData& data,
                                                  const std::vector<OutputSelection>& selections,
                                                  std::optional<interfaces::Timestamp> time)
{
    std::vector<std::string> paths;
    std::vector<const std::vector<std::string>*> requests;
    paths.reserve(selections.size());
    requests.reserve(selections.size());
    std::set<std::string_view> unique;
    for (const auto& selection : selections)
    {
        if (!unique.insert(selection.path).second)
        {
            return invalid("A read of output frames selects RenderVar '" + selection.path + "' more than once");
        }
        paths.push_back(selection.path);
        requests.push_back(&selection.fields);
    }
    return readFrames(data, interfaces::Query(std::move(paths)), requests, time);
}

} // namespace outputs
} // namespace sensors
} // namespace isaacsim
