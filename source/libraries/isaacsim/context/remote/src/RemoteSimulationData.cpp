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

#include "ClientConfig.hpp"
#include "WireTypeName.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

namespace
{

namespace array = common::array;
namespace interfaces = common::interfaces;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::details::QueryAccess;
namespace progression = interfaces::details::progression;

/** @brief The ordinal a server reports for values it read before the run fixed its time-to-ordinal mapping. */
constexpr int64_t g_kUnmappedOrdinal = -1;

/** @brief The column of an attribute in a result set, or -1 when the set does not hold it. */
int columnOf(const wire::ResultSet& set, std::string_view attribute)
{
    for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
    {
        if (set.attributes(index) == attribute)
        {
            return index;
        }
    }
    return -1;
}

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

/**
 * @brief The refusal of a read whose prims' arrays differ in length, which a service carries as one array per prim and
 * the codec cannot decode as one array: StatusCode::eInvalidArgument with the `attribute` and
 * common::interfaces::details::g_kIncompatibleRowsDetail, as host code's context refuses such rows.
 * @return No value when the column's rows have one shape, or do not decode one by one, so the codec's failure stands.
 */
std::optional<interfaces::Status> incompatibleRows(const wire::ValueColumn& column, std::string_view attribute)
{
    // Decoding the rows costs a copy of the column, but only on a read that already failed; telling lengths apart
    // without it would need a codec helper, and the codec's decoding is not changed for one error message.
    const auto rows = protocol::decodeRows(column);
    if (!rows || rows.getValue().empty())
    {
        return std::nullopt;
    }
    const auto& first = rows.getValue().front().shape();
    if (std::all_of(rows.getValue().begin(), rows.getValue().end(),
                    [&](const array::Array& row) { return row.shape() == first; }))
    {
        return std::nullopt;
    }
    return interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                               "The values of '" + std::string(attribute) +
                                   "' differ in length across the prims, so they cannot be read as one array",
                               { { "attribute", std::string(attribute) },
                                 { std::string(interfaces::details::g_kIncompatibleRowsDetail), true } } };
}

/** @brief Whether a reply acknowledges the host-context opt-in for a form: the form's whole name is in its list. */
bool acknowledges(const protocol::IClientCall& call, std::string_view form)
{
    const auto acknowledged = call.getTrailer(protocol::g_kHostContextMetadata);
    if (!acknowledged)
    {
        return false;
    }
    std::string_view rest = *acknowledged;
    for (;;)
    {
        const auto comma = rest.find(',');
        if (rest.substr(0, comma) == form)
        {
            return true;
        }
        if (comma == std::string_view::npos)
        {
            return false;
        }
        rest.remove_prefix(comma + 1);
    }
}

/**
 * @brief The failure of an acknowledged reply, with the details the host's context reported, and the local code of
 * the refusals they mark; a retired run's refusal stays as received.
 */
interfaces::Status contextFailure(const protocol::IClientCall& call, interfaces::Status status)
{
    protocol::restoreStatusDetails(call, status);
    const auto unpublished = status.details.find(std::string(interfaces::details::g_kUnpublishedDetail));
    if (interfaces::details::isSimulationRunning(status))
    {
        status.code = interfaces::StatusCode::ePreconditionFailed;
    }
    else if (unpublished != status.details.end() && unpublished->second == interfaces::DetailValue(true))
    {
        status.code = interfaces::StatusCode::eNotSupported;
    }
    return status;
}

/**
 * @brief The refusal of an attribute that a reply left out, as the host's context refuses it: with the
 * `simulation_running` detail while a run is in progress, or the `unpublished` detail for data the simulation does not
 * publish; no value for a reply that left nothing out.
 */
std::optional<interfaces::Status> leftOutRefusal(const interfaces::Status& reported, std::string_view attribute)
{
    if (interfaces::details::isSimulationRunning(reported))
    {
        return interfaces::details::makeSimulationRunning(attribute);
    }
    const auto unpublished = reported.details.find(std::string(interfaces::details::g_kUnpublishedDetail));
    if (unpublished == reported.details.end() || unpublished->second != interfaces::DetailValue(true))
    {
        return std::nullopt;
    }
    return interfaces::Status{ interfaces::StatusCode::eNotSupported,
                               "'" + std::string(attribute) +
                                   "' is not in the state the host serves, such as engine data the simulation does "
                                   "not publish; read it without a time while nothing runs",
                               { { std::string(interfaces::details::g_kUnpublishedDetail), true } } };
}

} // namespace

struct RemoteSimulationData::Impl
{
    RemoteSimulationClientConfig config;

    /**
     * @brief Prepare a call: its deadline and access token, and with the opt-in its key; a table read always carries
     * the key and asks for the table form.
     */
    std::unique_ptr<protocol::IClientCall> prepare(
        std::optional<std::chrono::system_clock::time_point> deadline = std::nullopt, bool readsTable = false) const
    {
        protocol::CallOptions options;
        options.deadline = deadline.value_or(std::chrono::system_clock::now() + config.deadline);
        if (!config.accessToken.empty())
        {
            options.metadata.emplace_back(std::string(protocol::g_kAccessTokenMetadata), config.accessToken);
        }
        if (config.hostContext || readsTable)
        {
            options.metadata.emplace_back(
                std::string(protocol::g_kHostContextMetadata), std::string(protocol::g_kHostContextRequest));
            if (readsTable)
            {
                options.metadata.emplace_back(
                    std::string(protocol::g_kReadRowsMetadata), std::string(protocol::g_kReadRowsRequest));
            }
        }
        return config.connection->prepareCall(std::move(options));
    }

    /** @brief The run's time-to-ordinal mapping, kept once read; guarded by mappingMutex. */
    mutable std::optional<progression::TimeMapping> mapping;
    mutable std::mutex mappingMutex;

    /** @brief Get the run's time-to-ordinal mapping, read once from its `/__sp` prim. */
    interfaces::Result<progression::TimeMapping> getMapping(const RemoteSimulationData& data) const
    {
        {
            std::lock_guard<std::mutex> lock(mappingMutex);
            if (mapping)
            {
                return *mapping;
            }
        }
        // Read outside the lock: the read goes through this client.
        auto read = progression::readTimeMapping(data);
        if (!read)
        {
            return interfaces::Unexpected(std::move(read.getError()));
        }
        std::lock_guard<std::mutex> lock(mappingMutex);
        mapping = read.getValue();
        return *mapping;
    }

    /**
     * @brief Read the ordinal the service's progress reached: -1 before the run has a time-to-ordinal mapping.
     * @details A failure carries the status details its reply reported (protocol::restoreStatusDetails()), such as
     * `run_retired`.
     * @param[in] deadline When the request ends, or no value for the client's deadline from now.
     */
    interfaces::Result<int64_t> readProgress(std::optional<std::chrono::system_clock::time_point> deadline = std::nullopt) const
    {
        wire::ReadSimulationTimeRequest request;
        request.set_simulation_id(config.simulationId);
        const auto prepared = prepare(deadline);
        wire::ReadSimulationTimeResponse response;
        const auto status = ::isaacsim::usd::ovstage::blockingWait(
            [&] { return config.connection->readSimulationTime(*prepared, request, response); });
        auto finished = protocol::finishCall(*prepared, status);
        if (!finished)
        {
            protocol::restoreStatusDetails(*prepared, finished.getError());
            return interfaces::Unexpected(std::move(finished.getError()));
        }
        return std::max<int64_t>(response.simulation_time_ns(), -1);
    }

    /**
     * @brief Send a read of selected attributes of a selection, at an ordinal or the latest state.
     * @details A failure carries the status details its reply reported (protocol::restoreStatusDetails()).
     * @param[out] reported When given, collects the status details of every successful reply, which a host that reads
     * from its context reports for attributes it left out.
     */
    interfaces::Result<wire::ReadWorldStateResponse> call(const interfaces::Query& paths,
                                                          const std::vector<std::string>& select,
                                                          std::optional<int64_t> end,
                                                          bool timestamped,
                                                          interfaces::Status* reported = nullptr) const;


    /** @brief The prims a selection reads: an explicit list as given, or the prims a predicate selection lists. */
    interfaces::Result<std::vector<std::string>> targets(const interfaces::Query& paths, std::optional<int64_t> end) const
    {
        std::vector<std::string> targets;
        if (const auto* list = QueryAccess::pathList(paths))
        {
            targets = *list;
        }
        else
        {
            auto listed = call(paths, { std::string(protocol::g_kPathAttribute) }, end, false);
            if (!listed)
            {
                return interfaces::Unexpected(std::move(listed.getError()));
            }
            for (const auto& set : listed.getValue().result_sets())
            {
                const int column = columnOf(set, protocol::g_kPathAttribute);
                if (column < 0)
                {
                    return interfaces::Unexpected(failure(
                        interfaces::StatusCode::eInternalError, "The service returned unexpected result columns"));
                }
                auto prims = protocol::decodeValues(set.columns(column));
                const auto* strings =
                    prims ? std::get_if<interfaces::Values::StringList>(&prims.getValue().getStorage()) : nullptr;
                if (!strings)
                {
                    return interfaces::Unexpected(
                        failure(interfaces::StatusCode::eInternalError, "The service returned malformed prim paths"));
                }
                targets.insert(targets.end(), strings->begin(), strings->end());
            }
        }
        return targets;
    }
};

RemoteSimulationData::RemoteSimulationData(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

RemoteSimulationData::~RemoteSimulationData() = default;

interfaces::Result<std::shared_ptr<RemoteSimulationData>> RemoteSimulationData::connect(RemoteSimulationClientConfig config)
{
    if (auto invalid =
            details::checkClientConfig(config.connection, config.simulationId, config.accessToken, config.deadline))
    {
        return interfaces::Unexpected(std::move(*invalid));
    }
    auto impl = std::make_unique<Impl>();
    impl->config = std::move(config);
    return std::shared_ptr<RemoteSimulationData>(new RemoteSimulationData(std::move(impl)));
}

interfaces::Result<interfaces::Values> RemoteSimulationData::read(const interfaces::Query& paths,
                                                                  std::string_view attribute,
                                                                  std::optional<interfaces::Timestamp> time) const
{
    auto result = _read(paths, attribute, time, false);
    if (!result)
    {
        return interfaces::Unexpected(std::move(result.getError()));
    }
    return std::move(result.getValue().values);
}

interfaces::Result<interfaces::TimestampedValues> RemoteSimulationData::readWithTimestamps(
    const interfaces::Query& paths, std::string_view attribute, std::optional<interfaces::Timestamp> time) const
{
    return _read(paths, attribute, time, true);
}

interfaces::Result<interfaces::AttributeTable> RemoteSimulationData::readAttributes(
    const interfaces::Query& paths,
    const std::vector<std::string>& attributes,
    std::optional<interfaces::Timestamp> time) const
{
    std::set<std::string_view> named;
    for (const auto& attribute : attributes)
    {
        if (attribute.empty() || attribute == protocol::g_kPathAttribute || !named.insert(attribute).second)
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument,
                                                  "Read attributes by name, each once, not '" + attribute + "'"));
        }
    }
    // Explicit paths name each prim once, as the local read requires; the service would merge a repeated one.
    const auto* list = QueryAccess::pathList(paths);
    if (list)
    {
        std::set<std::string_view> unique;
        for (const auto& path : *list)
        {
            if (!unique.insert(path).second)
            {
                return interfaces::Unexpected(
                    failure(interfaces::StatusCode::eInvalidArgument, "Read each prim once, not '" + path + "' again"));
            }
        }
    }
    if (list && list->empty())
    {
        // No request selects a list of no prims: the empty table is answered here, at the time the host's state has.
        return _readNothing(attributes, time);
    }
    return _readTable(paths, attributes, time);
}

interfaces::Result<interfaces::AttributeTable> RemoteSimulationData::_readNothing(
    const std::vector<std::string>& attributes, std::optional<interfaces::Timestamp> time) const
{
    interfaces::AttributeTable table;
    for (const auto& attribute : attributes)
    {
        table.columns.push_back({ attribute, {}, std::nullopt });
    }
    if (time && *time < 0)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eOutOfRange, "Simulation time starts at zero"));
    }
    auto reached = m_impl->readProgress();
    if (!reached)
    {
        return interfaces::Unexpected(std::move(reached.getError()));
    }
    if (!time && reached.getValue() < 0)
    {
        // Before the run has a mapping, the host's state is the initial world, which a local read reports at time zero.
        table.time = 0;
        return table;
    }
    auto mapping = m_impl->getMapping(*this);
    if (!mapping)
    {
        return interfaces::Unexpected(std::move(mapping.getError()));
    }
    if (!time)
    {
        table.time = std::max<interfaces::Timestamp>(mapping.getValue().getCompletedTime(reached.getValue()), 0);
        return table;
    }
    // The plain route addresses time by ordinal: a read at a time ends with that time step.
    const std::optional<int64_t> end = mapping.getValue().getStepEnd(*time);
    if (!end)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eOutOfRange, "The time has no ordinal"));
    }
    if (*end > reached.getValue())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eOutOfRange, "The host has not reached the requested time"));
    }
    table.time = *time;
    return table;
}

interfaces::Result<interfaces::AttributeTable> RemoteSimulationData::_readTable(
    const interfaces::Query& paths,
    const std::vector<std::string>& attributes,
    std::optional<interfaces::Timestamp> time) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteSimulationData.readTable");
    const auto fail = [](interfaces::StatusCode code, std::string message) {
        return interfaces::Result<interfaces::AttributeTable>(interfaces::Unexpected(failure(code, std::move(message))));
    };
    wire::ReadWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    auto* spec = request.mutable_read();
    spec->add_select(std::string(protocol::g_kPathAttribute));
    for (const auto& attribute : attributes)
    {
        spec->add_select(attribute);
    }
    if (auto filter = protocol::encodeQuery(paths, *spec->mutable_filter()); !filter)
    {
        return interfaces::Unexpected(std::move(filter.getError()));
    }
    if (time)
    {
        if (*time < 0)
        {
            return fail(interfaces::StatusCode::eOutOfRange, "Simulation time starts at zero");
        }
        auto mapping = m_impl->getMapping(*this);
        if (!mapping)
        {
            return interfaces::Unexpected(std::move(mapping.getError()));
        }
        // The plain route addresses time by ordinal: a read at a time ends with that time step.
        const std::optional<int64_t> end = mapping.getValue().getStepEnd(*time);
        if (!end)
        {
            return fail(interfaces::StatusCode::eOutOfRange, "The time has no ordinal");
        }
        spec->mutable_simulation_time_range()->set_simulation_time_ns(*end);
    }
    spec->set_history(wire::LATEST);

    const auto prepared = m_impl->prepare(std::nullopt, true);
    wire::ReadWorldStateResponse response;
    const auto status = ::isaacsim::usd::ovstage::blockingWait(
        [&] { return m_impl->config.connection->readWorldState(*prepared, request, response); });
    if (!acknowledges(*prepared, protocol::g_kHostContextRowsForm))
    {
        // A failure fails as any read does, since a host that serves tables fails without the acknowledgment too, as
        // its listener's refusals and a missing access token do. A successful reply without it is from a host that
        // serves no tables, which is not an Isaac Sim SimulationServer of this release.
        if (auto finished = protocol::finishCall(*prepared, status); !finished)
        {
            protocol::restoreStatusDetails(*prepared, finished.getError());
            return interfaces::Unexpected(std::move(finished.getError()));
        }
        return fail(interfaces::StatusCode::eNotSupported,
                    "The host does not serve tables; it must be an Isaac Sim SimulationServer of the same release");
    }
    if (auto finished = protocol::finishCall(*prepared, status); !finished)
    {
        return interfaces::Unexpected(contextFailure(*prepared, std::move(finished.getError())));
    }

    // The table's prims, in its order, then for each attribute sets of `usd-path` and the rows of the prims that hold
    // a value, one per value encoding.
    const auto unexpected = [&]
    { return fail(interfaces::StatusCode::eInternalError, "The service returned an unexpected table"); };
    const auto pathsOf = [](const wire::ValueColumn& column) -> std::optional<interfaces::Values::StringList>
    {
        auto decoded = protocol::decodeValues(column);
        auto* strings = decoded ? std::get_if<interfaces::Values::StringList>(&decoded.getValue().getStorage()) : nullptr;
        return strings ? std::optional<interfaces::Values::StringList>(std::move(*strings)) : std::nullopt;
    };
    const auto& sets = response.result_sets();
    if (response.has_iterator() || sets.empty() || sets[0].attributes_size() != 1 || sets[0].columns_size() != 1 ||
        sets[0].attributes(0) != protocol::g_kPathAttribute)
    {
        return unexpected();
    }
    auto listed = pathsOf(sets[0].columns(0));
    if (!listed)
    {
        return unexpected();
    }
    interfaces::AttributeTable table;
    table.paths = std::move(*listed);
    std::map<std::string_view, size_t, std::less<>> rowOf;
    for (size_t row = 0; row < table.paths.size(); ++row)
    {
        if (!rowOf.emplace(table.paths[row], row).second)
        {
            return unexpected();
        }
    }
    for (const auto& attribute : attributes)
    {
        table.columns.push_back({ attribute, std::vector<std::optional<array::Array>>(table.paths.size()), std::nullopt });
    }
    std::vector<bool> typed(attributes.size(), false); // whether a set gave the column its type yet
    for (int index = 1; index < sets.size(); ++index)
    {
        const auto& set = sets[index];
        if (set.attributes_size() != 2 || set.columns_size() != 2 || set.attributes(0) != protocol::g_kPathAttribute)
        {
            return unexpected();
        }
        const auto named = std::find(attributes.begin(), attributes.end(), set.attributes(1));
        const auto prims = pathsOf(set.columns(0));
        if (named == attributes.end() || !prims)
        {
            return unexpected();
        }
        auto rows = protocol::decodeRows(set.columns(1));
        if (!rows)
        {
            return interfaces::Unexpected(std::move(rows.getError()));
        }
        if (rows.getValue().size() != prims->size())
        {
            return unexpected();
        }
        const auto column = static_cast<size_t>(named - attributes.begin());
        auto& output = table.columns[column];
        // The host answers each value encoding in its own set: a declared type is shared only when every set of the
        // column has it.
        const std::optional<std::string> declared =
            set.columns(1).has_type_name() ? std::optional<std::string>(set.columns(1).type_name()) : std::nullopt;
        if (!typed[column])
        {
            output.typeName = declared;
            typed[column] = true;
        }
        else if (output.typeName != declared)
        {
            output.typeName.reset();
        }
        for (size_t row = 0; row < prims->size(); ++row)
        {
            const auto found = rowOf.find((*prims)[row]);
            if (found == rowOf.end() || output.rows[found->second])
            {
                return unexpected();
            }
            output.rows[found->second] = std::move(rows.getValue()[row]);
        }
    }
    const auto reported = prepared->getTrailer(protocol::g_kTableTimeMetadata);
    if (!reported)
    {
        return unexpected();
    }
    const auto* end = reported->data() + reported->size();
    if (const auto [parsed, error] = std::from_chars(reported->data(), end, table.time);
        error != std::errc() || parsed != end)
    {
        return unexpected();
    }
    return table;
}

interfaces::Result<interfaces::TimestampedValues> RemoteSimulationData::_read(const interfaces::Query& paths,
                                                                              std::string_view attribute,
                                                                              std::optional<interfaces::Timestamp> time,
                                                                              bool timestamped,
                                                                              bool* declared) const
{
    if (declared)
    {
        *declared = false;
    }
    if (attribute.empty())
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "The attribute is empty"));
    }
    const bool readsPaths = attribute == protocol::g_kPathAttribute;
    if (readsPaths && timestamped)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eNotSupported, "Prim paths have no publication times to read remotely"));
    }

    // The plain route addresses time by ordinal: a read at a time ends with that time step.
    std::optional<progression::TimeMapping> mapping;
    if (time || timestamped)
    {
        if (time && *time < 0)
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eOutOfRange, "Simulation time starts at zero"));
        }
        auto found = m_impl->getMapping(*this);
        if (found)
        {
            mapping = found.getValue();
        }
        // Before the first start there is no mapping. A timestamped read without a time then reads the initial world,
        // which the server reports at its ordinal before any mapping, and a local read stamps with time zero.
        else if (time || found.getError().code != interfaces::StatusCode::eOutOfRange)
        {
            return interfaces::Unexpected(std::move(found.getError()));
        }
    }
    std::optional<int64_t> end;
    if (time)
    {
        end = mapping->getStepEnd(*time);
        if (!end)
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eOutOfRange, "The time has no ordinal"));
        }
    }

    // A predicate selection first lists its prims, in the simulation's order, and is then read as that path list, so
    // values keep that order and a matched prim without a value fails the read as it does locally.
    auto listed = m_impl->targets(paths, end);
    if (!listed)
    {
        return interfaces::Unexpected(std::move(listed.getError()));
    }
    std::vector<std::string> targets = std::move(listed.getValue());
    if (readsPaths && !QueryAccess::pathList(paths))
    {
        // The listing already holds the matched prims' paths.
        return interfaces::TimestampedValues{ interfaces::Values(std::move(targets)), {} };
    }
    if (targets.empty())
    {
        // As a local read of no prims: an empty string list for paths, otherwise an empty numeric array.
        return interfaces::TimestampedValues{ readsPaths ? interfaces::Values(interfaces::Values::StringList{}) :
                                                           interfaces::Values(array::empty(array::Shape{ 0 })),
                                              {} };
    }

    std::vector<std::string> select{ std::string(protocol::g_kPathAttribute) };
    if (!readsPaths)
    {
        select.emplace_back(attribute);
    }
    interfaces::Status reported{};
    auto read = m_impl->call(interfaces::Query(targets), select, end, timestamped, &reported);
    if (!read)
    {
        return interfaces::Unexpected(std::move(read.getError()));
    }
    // A host that reads from its context leaves out an attribute that the state the context serves does not hold, for
    // some prims or all, and says why; a read of it is refused as the context refuses it.
    if (!readsPaths)
    {
        if (auto refused = leftOutRefusal(reported, attribute))
        {
            return interfaces::Unexpected(std::move(*refused));
        }
    }
    const auto& response = read.getValue();

    // The host answers each set as `usd-path`, then the attribute; a set of `usd-path` alone lists prims that lack it.
    struct Row
    {
        int set;
        int column;
        int row;
    };
    std::map<std::string, Row, std::less<>> byPath;
    for (int set = 0; set < response.result_sets_size(); ++set)
    {
        const auto& result = response.result_sets(set);
        const bool pathsOnly = result.attributes_size() == 1;
        if (result.attributes_size() != result.columns_size() || result.attributes_size() < 1 ||
            result.attributes_size() > 2 || result.attributes(0) != protocol::g_kPathAttribute ||
            (!pathsOnly && result.attributes(1) != attribute))
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError, "The service returned unexpected result columns"));
        }
        if (pathsOnly && !readsPaths)
        {
            continue;
        }
        const int pathColumn = 0;
        const int valueColumn = pathsOnly ? 0 : 1;
        if (timestamped && !result.has_simulation_time_ns())
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError, "The service returned values without timestamps"));
        }
        auto keys = protocol::decodeValues(result.columns(pathColumn));
        const auto* prims = keys ? std::get_if<interfaces::Values::StringList>(&keys.getValue().getStorage()) : nullptr;
        if (!prims || static_cast<int>(prims->size()) != protocol::rowCount(result.columns(valueColumn)))
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError, "The service returned malformed prim paths"));
        }
        for (size_t row = 0; row < prims->size(); ++row)
        {
            byPath.emplace((*prims)[row], Row{ set, valueColumn, static_cast<int>(row) });
        }
    }

    interfaces::TimestampedValues result{ interfaces::Values(interfaces::Values::StringList{}), {} };
    wire::ValueColumn gathered;
    // Whether rows were stamped without a mapping, which the start of the run may have overtaken, and whether one of
    // them reported an ordinal of the run, which only the mapping can turn into a time.
    bool unmapped = false;
    bool started = false;
    for (const auto& path : targets)
    {
        // A service omits the rows of prims without the value, whether the prim or its attribute is missing.
        const auto found = byPath.find(path);
        if (found == byPath.end())
        {
            return interfaces::Unexpected(
                interfaces::details::makeAbsent(path, interfaces::details::Absence::eAttribute,
                                                "No value of '" + std::string(attribute) + "' at '" + path + "'"));
        }
        const auto& [set, column, row] = found->second;
        auto appended = protocol::appendRows(response.result_sets(set).columns(column), { row }, gathered);
        if (!appended)
        {
            return interfaces::Unexpected(std::move(appended.getError()));
        }
        if (timestamped)
        {
            const auto ordinal = response.result_sets(set).simulation_time_ns();
            if (!mapping)
            {
                // Only the ordinal before any mapping is a sentinel; a run that started before the server took its
                // mapping reports its own ordinals, read again below with the mapping.
                if (ordinal < 0 && ordinal != g_kUnmappedOrdinal)
                {
                    return interfaces::Unexpected(
                        failure(interfaces::StatusCode::eInternalError, "The service returned an invalid ordinal"));
                }
                unmapped = true;
                started = started || ordinal >= 0;
            }
            result.timestamps.push_back(mapping ? mapping->getTimeOf(ordinal) : 0);
        }
    }
    if (unmapped)
    {
        // The server takes its mapping before it reads, so a run that started in between can have published the
        // values read later than the ordinal before any mapping says. Once the mapping exists, read again with it,
        // once, as getMapping() keeps it; without one the run has not started, and the values are the initial world's,
        // which only the sentinel reports.
        auto found = m_impl->getMapping(*this);
        if (found)
        {
            return _read(paths, attribute, time, timestamped, declared);
        }
        if (started || found.getError().code != interfaces::StatusCode::eOutOfRange)
        {
            return interfaces::Unexpected(std::move(found.getError()));
        }
    }
    auto values = protocol::decodeValues(gathered);
    if (!values)
    {
        if (values.getError().code == interfaces::StatusCode::eNotSupported)
        {
            if (auto refused = incompatibleRows(gathered, attribute))
            {
                return interfaces::Unexpected(std::move(*refused));
            }
        }
        return interfaces::Unexpected(std::move(values.getError()));
    }
    if (declared)
    {
        *declared = gathered.has_type_name();
    }
    result.values = std::move(values.getValue());
    if (readsPaths)
    {
        // A local read names no type for prim paths.
        result.values.setTypeName(std::nullopt);
    }
    return result;
}

interfaces::Result<wire::ReadWorldStateResponse> RemoteSimulationData::Impl::call(const interfaces::Query& paths,
                                                                                  const std::vector<std::string>& select,
                                                                                  std::optional<int64_t> end,
                                                                                  bool timestamped,
                                                                                  interfaces::Status* reported) const
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id(config.simulationId);
    auto* spec = request.mutable_read();
    for (const auto& name : select)
    {
        spec->add_select(name);
    }
    auto filter = protocol::encodeQuery(paths, *spec->mutable_filter());
    if (!filter)
    {
        return interfaces::Unexpected(std::move(filter.getError()));
    }
    if (end)
    {
        spec->mutable_simulation_time_range()->set_simulation_time_ns(*end);
    }
    spec->set_history(timestamped ? wire::LATEST_TIMESTAMPED : wire::LATEST);

    const auto prepared = prepare();
    wire::ReadWorldStateResponse response;
    const auto status = ::isaacsim::usd::ovstage::blockingWait(
        [&] { return config.connection->readWorldState(*prepared, request, response); });
    auto finished = protocol::finishCall(*prepared, status);
    if (!finished)
    {
        protocol::restoreStatusDetails(*prepared, finished.getError());
        return interfaces::Unexpected(std::move(finished.getError()));
    }
    if (reported)
    {
        protocol::restoreStatusDetails(*prepared, *reported);
    }
    // A SimulationServer answers every read whole.
    if (response.has_iterator())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInternalError, "The service returned an unexpected paged reply"));
    }
    return response;
}

interfaces::Result<void> RemoteSimulationData::write(const interfaces::Query& paths,
                                                     std::string_view attribute,
                                                     interfaces::Values values,
                                                     std::optional<interfaces::Timestamp> time)
{
    std::vector<interfaces::AttributeWrite> writes;
    writes.push_back({ paths, std::string(attribute), std::move(values) });
    return writeBatch(writes, time);
}

interfaces::Result<void> RemoteSimulationData::writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                                          std::optional<interfaces::Timestamp> time)
{
    // This client has no participant identity, so it sets no time: refused before anything is sent.
    if (time)
    {
        return interfaces::Unexpected(interfaces::details::makeTimedWriteRefusal());
    }
    if (writes.empty())
    {
        return {};
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteSimulationData.writeBatch");

    wire::WriteWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    wire::Update* update = nullptr;
    std::vector<std::string> previousPaths;
    for (const auto& item : writes)
    {
        auto list = QueryAccess::requirePathList(item.paths);
        if (!list)
        {
            return interfaces::Unexpected(std::move(list.getError()));
        }
        if (item.attribute.empty())
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument, "The attribute is empty"));
        }
        // A single update can hold all contiguous columns sharing the same keys.
        if (!update || list.getValue() != previousPaths)
        {
            previousPaths = std::move(list.getValue());
            update = request.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name(std::string(protocol::g_kPathAttribute));
            auto keys =
                protocol::encodeValues(interfaces::Values(previousPaths), *update->mutable_keys()->mutable_values());
            if (!keys)
            {
                return keys;
            }
        }
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name(item.attribute);
        auto encoded = details::encodeWrittenValues(item.values, *column->mutable_values());
        if (!encoded)
        {
            return encoded;
        }
        const int pathCount = protocol::rowCount(update->keys().values());
        if (pathCount > 1 && protocol::rowCount(column->values()) == 1)
        {
            const auto* field = wire::ValueColumn::descriptor()->FindFieldByNumber(column->values().packed_case());
            constexpr std::string_view arraySuffix = "_array";
            const std::string_view name = field ? field->name() : std::string_view();
            if (field &&
                (name.size() < arraySuffix.size() || name.substr(name.size() - arraySuffix.size()) != arraySuffix))
            {
                ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteSimulationData.broadcastWrite");
                // The wire requires one row per key. Array-valued attributes still need an explicit row for each prim.
                wire::ValueColumn rows;
                auto expanded = protocol::appendRows(column->values(), std::vector<int>(pathCount, 0), rows);
                if (!expanded)
                {
                    return expanded;
                }
                column->mutable_values()->Swap(&rows);
            }
        }
    }
    // The write carries no time, as on the outside-in route: the service writes it at its earliest input position.
    const auto prepared = m_impl->prepare();
    wire::WriteWorldStateResponse response;
    const auto status = ::isaacsim::usd::ovstage::blockingWait(
        [&] { return m_impl->config.connection->writeWorldState(*prepared, request, response); });
    // A refusal carries the details its reply reported, such as `scalar_fallback`, which permits writing the columns
    // one by one, as a read's failure does.
    auto finished = protocol::finishCall(*prepared, status, true);
    if (!finished)
    {
        protocol::restoreStatusDetails(*prepared, finished.getError());
    }
    return finished;
}

interfaces::Result<interfaces::Timestamp> RemoteSimulationData::readSimulationTime(
    std::optional<std::chrono::system_clock::time_point> deadline) const
{
    // The service reports the ordinal its progress reached; -1 before any.
    auto reached = m_impl->readProgress(deadline);
    if (!reached)
    {
        return interfaces::Unexpected(std::move(reached.getError()));
    }
    if (reached.getValue() < 0)
    {
        return interfaces::Timestamp{ -1 };
    }
    auto mapping = m_impl->getMapping(*this);
    if (!mapping)
    {
        return interfaces::Unexpected(std::move(mapping.getError()));
    }
    return mapping.getValue().getCompletedTime(reached.getValue());
}

} // namespace remote
} // namespace context
} // namespace isaacsim
