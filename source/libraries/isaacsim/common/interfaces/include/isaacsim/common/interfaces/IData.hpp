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

#pragma once

#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

namespace details
{
/** @brief Status detail set by a provider that declined a batch before dispatch and permits individual calls. */
inline constexpr char g_kScalarFallbackDetail[] = "scalar_fallback";

/**
 * @brief Mark a batch refusal that allows the caller to try individual attribute operations.
 * @param[in] status Batch failure before any member was submitted.
 * @return The same failure with the scalar fallback detail set.
 */
inline Status allowScalarFallback(Status status)
{
    status.details.insert_or_assign(g_kScalarFallbackDetail, true);
    return status;
}

/**
 * @brief Check whether the batch provider explicitly permits retrying its members individually.
 * @param[in] status Failure returned by the batch operation.
 * @return True if the provider set the scalar fallback detail to true.
 */
inline bool allowsScalarFallback(const Status& status)
{
    const auto entry = status.details.find(g_kScalarFallbackDetail);
    return entry != status.details.end() && entry->second == DetailValue(true);
}

/** @brief Normalize column indices once, preserving duplicates and order and rejecting an out-of-range member. */
inline Result<std::vector<int64_t>> resolveColumns(const std::vector<int64_t>& indices, int64_t width)
{
    auto normalized = indices;
    for (auto& column : normalized)
    {
        const auto original = column;
        if (column < 0)
        {
            column += width;
        }
        if (column < 0 || column >= width)
        {
            return Unexpected(Status{ StatusCode::eOutOfRange,
                                      "Column index " + std::to_string(original) + " is out of range for width " +
                                          std::to_string(width),
                                      { { "column_index", original } } });
        }
    }
    return normalized;
}
} // namespace details

/** @brief Attribute values and the publication time of each prim's own value, in path order. */
struct TimestampedValues
{
    /** @brief Attribute values, one per path. */
    Values values;
    /** @brief Publication time in nanoseconds of each path's own value, one per path; a provider documents what it
     * reports when it cannot tell, such as a bound for a value older than the history it keeps. */
    std::vector<Timestamp> timestamps;
};

/** @brief One attribute column in a batched write. */
struct AttributeWrite
{
    /** @brief An explicit path list in value row order. */
    Query paths;
    /** @brief Attribute name. */
    std::string attribute;
    /** @brief Values to write. */
    Values values;
};

namespace details
{

/** @brief Validate a dense selection, then pack the columns of a single numeric table in request order. */
template <class ReadTable>
Result<std::vector<Values>> readDenseBatch(const Query& paths,
                                           const std::vector<std::string>& attributes,
                                           const ReadTable& readTable)
{
    const auto selection = details::QueryAccess::requireBatchSelection(paths, attributes);
    if (!selection)
    {
        return Unexpected(selection.getError());
    }
    const auto& requested = selection.getValue();
    auto result = readTable();
    if (!result)
    {
        return Unexpected(result.getError());
    }
    const auto& table = result.getValue();
    if (table.paths != requested || table.columns.size() != attributes.size())
    {
        return Unexpected(Status{ StatusCode::eInternalError, "Provider returned a different batch selection" });
    }
    std::vector<Values> values;
    values.reserve(attributes.size());
    for (size_t index = 0; index < attributes.size(); ++index)
    {
        const auto& column = table.columns[index];
        if (column.attribute != attributes[index])
        {
            return Unexpected(Status{ StatusCode::eInternalError, "Provider returned an invalid attribute column" });
        }
        auto dense = details::packDenseColumn(requested, column);
        if (!dense)
        {
            return Unexpected(std::move(dense).getError());
        }
        values.emplace_back(std::move(dense).getValue());
    }
    return values;
}

} // namespace details

/**
 * @class IData
 * @brief Batched access to simulation data, at the current time or at an explicit time.
 */
class IData
{
public:
    /**
     * @brief Destroys the simulation data interface.
     */
    virtual ~IData() = default;

    /**
     * @brief Reads the values of one attribute, one per path.
     * @details Values follow the path order, including repeated paths. A listed prim that is missing or lacks the
     * value fails the whole read with StatusCode::eInvalidArgument, as a shorter result would shift its rows; the
     * failure carries details::g_kAbsentDetail and details::g_kAbsentPathDetail, which details::isAbsent() tests, to
     * tell it from a malformed request. An invalid path also fails with StatusCode::eInvalidArgument, without them.
     * StatusCode::eNotFound is for structural operations. A requested value that is no longer retained, or a time
     * beyond confirmed simulation progress, fails with StatusCode::eOutOfRange.
     * The call does not wait for simulation progress. On OVStage, a read that selects prims storing the attribute
     * together with prims that show an unauthored schema fallback of another type can return the fallback's bytes read
     * as the stored type, or read that prim as if it had no value. Read such prims separately.
     *
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     *
     * @return The values, or the failure.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<Values> read(const Query& paths,
                                std::string_view attribute,
                                std::optional<Timestamp> time = std::nullopt) const = 0;

    /**
     * @brief Reads values together with their publication times.
     * @details Each time is when that path's own value was published, not when the attribute last changed on any
     * prim. A time can be older than any state that can still be read: a read at it fails with
     * StatusCode::eOutOfRange once another prim's value of the attribute changed after it. On OVStage, a read that
     * selects prims storing the attribute together with prims that show an unauthored schema fallback of another type
     * can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims
     * separately.
     * @param[in] paths Prims to read, in result order.
     * @param[in] attribute Attribute name.
     * @param[in] time Sealed time to read, or the current context.
     * @return Values and one timestamp per path, or the failure. The default implementation fails with
     * StatusCode::eNotSupported.
     */
    virtual Result<TimestampedValues> readWithTimestamps(const Query& /*paths*/,
                                                         std::string_view /*attribute*/,
                                                         std::optional<Timestamp> /*time*/ = std::nullopt) const
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Publication timestamps are unavailable" });
    }

    /**
     * @brief Reads several numeric attributes of the selected prims together, from one consistent state.
     * @details Unlike read(), each row keeps its own shape, and a selected prim that lacks an attribute has no value in
     * that attribute's row instead of failing the read. Every column describes the same state, at
     * AttributeTable::time, except where a provider documents that it composes a table without a time from separate
     * reads of a live state, which other writers may change between them; AttributeTable::time is then a lower bound.
     * Text attributes fail with StatusCode::eNotSupported. A requested state that is no longer
     * retained, or a time beyond confirmed simulation progress, fails with StatusCode::eOutOfRange. The call does not
     * wait for simulation progress. On OVStage, a read that selects prims storing the attribute together with prims
     * that show an unauthored schema fallback of another type can return the fallback's bytes read as the stored type,
     * or read that prim as if it had no value. Read such prims separately.
     *
     * @param[in] paths Prims to read: explicit paths, each once, or filters.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     *
     * @return The table, or the failure. The default implementation fails with StatusCode::eNotSupported.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<AttributeTable> readAttributes(const Query& /*paths*/,
                                                  const std::vector<std::string>& /*attributes*/,
                                                  std::optional<Timestamp> /*time*/ = std::nullopt) const
    {
        return Unexpected(
            details::allowScalarFallback({ StatusCode::eNotSupported, "Multi-attribute reads are unavailable" }));
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     *
     * @return The result of the Query overload.
     */
    Result<Values> read(const Paths& paths, std::string_view attribute, std::optional<Timestamp> time = std::nullopt) const
    {
        return read(Query(paths), attribute, time);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] time Simulation time to read at, or no value to read in the current context.
     *
     * @return The result of the Query overload.
     */
    Result<Values> read(std::initializer_list<std::string> paths,
                        std::string_view attribute,
                        std::optional<Timestamp> time = std::nullopt) const
    {
        return read(Query(paths), attribute, time);
    }

    /**
     * @brief Writes the values of one attribute, one per path.
     * @details A value count mismatch or a read-only attribute fails with
     * StatusCode::eInvalidArgument. Writing the same prim and attribute twice for one time fails
     * with StatusCode::eWriteConflict, even for equal values, except for a write without a time that the provider
     * applies at once, which a later one replaces. An explicit time is used exactly and
     * never moved; a time that is no longer retained fails with StatusCode::eOutOfRange.
     *
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] time Simulation time to write at, or no value to write at the provider's next input position, which
     * for engine data during a run is physics' next step: a local context files the write as a command physics applies
     * before that step, so a read before it gives the value from before the write. Before the first start and after the
     * run ends, a provider may apply it at once; a local context applies it at once before the first start, also when a
     * server hands it over, so a read after it gives the new value. Exception: before the
     * first start, a write of any value kind of an attribute that none of the selected prims has, and that is neither
     * engine data nor a name the stage converts into the attributes it stores, such as a mass field, becomes time-zero
     * input to the run. It reads back only after the first step, and a second write of it before then fails with
     * StatusCode::eWriteConflict. Engine data that not every selected prim has, and an attribute that only some of
     * them have, are refused whole, as a missing attribute is. Providers whose callers have no participant identity
     * refuse an explicit time with StatusCode::eInvalidArgument (details::makeTimedWriteRefusal()): LocalContext,
     * RemoteContext, RemoteSimulationData and a SimulationServer's plain route; other providers without times, such
     * as a UsdContext or a PhysicsContext, may refuse it with StatusCode::eNotSupported. A participant's view takes the
     * times of its own output.
     *
     * @return Success, or the failure.
     *
     * @note Overrides must keep the default argument, since it binds to the static type.
     */
    virtual Result<void> write(const Query& paths,
                               std::string_view attribute,
                               Values values,
                               std::optional<Timestamp> time = std::nullopt) = 0;

    /**
     * @brief Submit multiple attribute writes together for one simulation input time.
     * @details An accepted batch publishes together. If admission fails, no write in the batch is queued.
     * Providers that decline a batch before dispatch may mark the failure with details::allowScalarFallback().
     * Callers that permit separate writes can then submit the members individually.
     * @param[in] writes Attribute columns. Each prim and attribute pair may appear at most once.
     * @param[in] time Simulation time in nanoseconds, or no value for the provider's next input position.
     * LocalContext, RemoteContext, RemoteSimulationData and a SimulationServer's plain route refuse a time with
     * StatusCode::eInvalidArgument, as write() does; other providers without times may refuse it with
     * StatusCode::eNotSupported.
     * @return Success, the failure, or StatusCode::eNotSupported if the provider cannot accept a batch.
     */
    virtual Result<void> writeBatch(const std::vector<AttributeWrite>& /*writes*/,
                                    std::optional<Timestamp> /*time*/ = std::nullopt)
    {
        return Unexpected(
            details::allowScalarFallback({ StatusCode::eNotSupported, "This data provider cannot write a batch" }));
    }

    /**
     * @brief Read several attributes of the same prims together, from a single state.
     * @details A provider that overrides this returns, as element i, what read(paths, attributes[i], time) returns,
     * such as text or several arrays, with array values that own or share a snapshot on the provider's device; every
     * element comes from the same state. The default packs a single readAttributes() result into one numeric array per
     * attribute with a leading row per requested path, so the rows of each attribute must match in shape and element
     * type. A batch of a RemoteContext (isaacsim.context.remote) has two exceptions, which its readBatch() documents.
     * First, without a time it is not one state in two cases. While the host's run is paused, the host's table reads
     * its columns live and not atomically, so a write while they are read can show in one column and not the other. A
     * batch the host's table refuses as not supported, such as one of text or of poses the host derives, is read column
     * by column from the host, so its columns can come from different states while paused or during a run. With a time,
     * every column is read at that time. Second, a batch the host's table serves packs the rows of that table as the
     * client reads it (RemoteContext::readAttributes()), so a column can be laid out as those rows are rather than as
     * read() gives it, such as `(prims, 1)` where read() gives `(prims,)`. On OVStage, a read that selects prims
     * storing the attribute together with prims that show an unauthored schema fallback of another type can return the
     * fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims separately.
     * @param[in] paths Nonempty explicit list of distinct prim paths in row order.
     * @param[in] attributes Nonempty list of distinct attribute names in request order.
     * @param[in] time Simulation time in nanoseconds, or no value for the current state.
     * @return The values of each attribute, or a failure for an absent row, incompatible rows, or an unsupported read.
     */
    virtual Result<std::vector<Values>> readBatch(const Query& paths,
                                                  const std::vector<std::string>& attributes,
                                                  std::optional<Timestamp> time = std::nullopt) const
    {
        return details::readDenseBatch(paths, attributes, [&] { return readAttributes(paths, attributes, time); });
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] time Simulation time to write at, or no value to write at the next input position.
     *
     * @return The result of the Query overload.
     */
    Result<void> write(const Paths& paths,
                       std::string_view attribute,
                       Values values,
                       std::optional<Timestamp> time = std::nullopt)
    {
        return write(Query(paths), attribute, std::move(values), time);
    }

    /**
     * @brief Forward explicit paths to the Query implementation.
     *
     * @param[in] paths Explicit prim paths.
     * @param[in] attribute Attribute name.
     * @param[in] values Values to write, one per path.
     * @param[in] time Simulation time to write at, or no value to write at the next input position.
     *
     * @return The result of the Query overload.
     */
    Result<void> write(std::initializer_list<std::string> paths,
                       std::string_view attribute,
                       Values values,
                       std::optional<Timestamp> time = std::nullopt)
    {
        return write(Query(paths), attribute, std::move(values), time);
    }

    /**
     * @brief Read selected columns on axis one of a numeric attribute.
     * @details The default gathers columns after a complete read. Providers that can resolve members independently
     * may read only the selected columns. The result preserves all other dimensions. On OVStage, a read that selects
     * prims storing the attribute together with prims that show an unauthored schema fallback of another type can
     * return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read such prims
     * separately.
     * @param[in] paths Prim rows to read.
     * @param[in] attribute Name of a numeric field with at least two dimensions.
     * @param[in] columns Member indices in result order. Repeated indices are allowed. Negative indices count
     * from the end. An empty list selects zero columns.
     * @param[in] time Simulation time to read, or no value for current data.
     * @return Numeric values or the provider failure. An invalid member index reports @c eOutOfRange.
     */
    virtual Result<Values> readColumns(const Query& paths,
                                       std::string_view attribute,
                                       const std::vector<int64_t>& columns,
                                       std::optional<Timestamp> time = std::nullopt) const
    {
        auto values = read(paths, attribute, time);
        if (!values)
        {
            return Unexpected(std::move(values.getError()));
        }
        auto* data = std::get_if<array::Array>(&values.getValue().getStorage());
        if (!data || data->ndim() < 2)
        {
            return Unexpected(
                Status{ StatusCode::eInvalidArgument, "Column selection requires a numeric field with an axis one" });
        }
        auto normalized = details::resolveColumns(columns, data->shape()[1]);
        if (!normalized)
        {
            return Unexpected(std::move(normalized.getError()));
        }
        try
        {
            return Values(array::take(*data, normalized.getValue(), 1));
        }
        catch (const std::exception& error)
        {
            return Unexpected(Status{ StatusCode::eInternalError, error.what() });
        }
    }
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
