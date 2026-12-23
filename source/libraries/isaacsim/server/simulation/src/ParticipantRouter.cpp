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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/ParticipantRouter.hpp>
#include <isaacsim/server/simulation/RaggedRead.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#if defined(__GLIBCXX__)
#    include <cxxabi.h> // IWYU pragma: keep
#endif

namespace isaacsim
{
namespace server
{
namespace simulation
{

namespace
{

namespace array = common::array;
namespace interfaces = common::interfaces;
namespace progression = interfaces::details::progression;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::details::ActivationOutcome;
using interfaces::details::QueryAccess;

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

/** @brief The values of a request metadata key: none, one, or the failure of a repeated key. */
interfaces::Result<std::optional<std::string>> metadataValue(const protocol::IServerCall& call, std::string_view key)
{
    const auto metadata = call.getRequestMetadata(key);
    if (metadata.count == 0)
    {
        return std::optional<std::string>();
    }
    if (metadata.count > 1)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument, "Metadata '" + std::string(key) + "' is repeated"));
    }
    return std::optional<std::string>(std::string(metadata.first));
}

/** @brief When a call's wait ends: its own budget, or the call's deadline when that comes first. */
struct Budget
{
    std::chrono::steady_clock::time_point until;
    bool callDeadline{ false };
};

Budget budgetOf(const protocol::IServerCall& call, std::chrono::milliseconds wait)
{
    const auto now = std::chrono::steady_clock::now();
    std::chrono::steady_clock::duration budget = wait;
    bool callDeadline = false;
    if (call.getDeadline() != std::chrono::system_clock::time_point::max())
    {
        const auto remaining = call.getDeadline() - std::chrono::system_clock::now();
        if (remaining < budget)
        {
            budget = std::max<std::chrono::steady_clock::duration>(
                std::chrono::duration_cast<std::chrono::steady_clock::duration>(remaining),
                std::chrono::steady_clock::duration::zero());
            callDeadline = true;
        }
    }
    return { now + budget, callDeadline };
}

/** @brief The answer of a wait that ended: idle within its budget, which the client waits again after. */
protocol::CallStatus idle(protocol::IServerCall& call, const Budget& budget)
{
    if (budget.callDeadline)
    {
        return protocol::CallStatus{ protocol::CallCode::eDeadlineExceeded, "The call's deadline passed", {}, false };
    }
    call.addTrailer(protocol::g_kLongPollIdleMetadata, "1");
    return protocol::CallStatus{ protocol::CallCode::eDeadlineExceeded, "TIMEOUT", {}, false };
}

/** @brief The answer of a failed call: its status, with the trailers the participant route defines for it. */
protocol::CallStatus fail(protocol::IServerCall& call, const interfaces::Status& status)
{
    return protocol::failParticipantCall(call, status);
}

protocol::CallStatus fail(protocol::IServerCall& call, interfaces::StatusCode code, std::string message)
{
    return fail(call, failure(code, std::move(message)));
}

/**
 * @brief The answer of a call whose participant could not be bound: a binding the host refuses as invalid is the
 * endpoint's configuration error, FAILED_PRECONDITION with `invalid_configuration` in
 * protocol::g_kEndpointErrorMetadata.
 */
protocol::CallStatus failBinding(protocol::IServerCall& call, const interfaces::Status& status)
{
    if (status.code != interfaces::StatusCode::eInvalidArgument)
    {
        return fail(call, status);
    }
    call.addTrailer(protocol::g_kStatusCodeMetadata, std::to_string(static_cast<int>(status.code)));
    call.addTrailer(protocol::g_kEndpointErrorMetadata, protocol::g_kEndpointErrorInvalidConfiguration);
    return protocol::CallStatus{ protocol::CallCode::eFailedPrecondition, status.message, {}, false };
}

/** @brief The terminal answer a terminal view named again: unresolved, or the World State epoch's terminal status. */
protocol::CallStatus terminalAnswer(protocol::IServerCall& call, std::string_view terminal)
{
    if (terminal == protocol::g_kWriteOutcomeUnresolved)
    {
        return fail(call, interfaces::StatusCode::eAmbiguousWrite, "The outcome of a step write is unresolved");
    }
    call.addTrailer(
        protocol::g_kStatusCodeMetadata, std::to_string(static_cast<int>(interfaces::StatusCode::eInternalError)));
    call.addTrailer(protocol::g_kWriteOutcomeMetadata, protocol::g_kWriteOutcomeTerminal);
    return protocol::CallStatus{ protocol::CallCode::eInternal, "The World State epoch is terminal", {}, false };
}

/** @brief A one-row int64 value. */
interfaces::Values int64Value(int64_t value)
{
    return interfaces::Values(array::Array(std::vector<int64_t>{ value }));
}

/** @brief A one-row bool value. */
interfaces::Values boolValue(bool value)
{
    auto stored = array::zeros(array::Shape(std::vector<int64_t>{ 1 }), array::Dtype::Bool());
    *static_cast<bool*>(stored.data()) = value;
    return interfaces::Values(std::move(stored));
}

/** @brief Add a result set of one prim and its values, in selection order. */
interfaces::Result<void> addPrimSet(wire::ReadWorldStateResponse& response,
                                    const std::string& path,
                                    const std::vector<std::pair<std::string, interfaces::Values>>& columns)
{
    if (columns.empty())
    {
        return {};
    }
    auto* set = response.add_result_sets();
    set->add_attributes(std::string(protocol::g_kPathAttribute));
    auto paths = protocol::encodeValues(interfaces::Values(interfaces::Values::StringList{ path }), *set->add_columns());
    if (!paths)
    {
        return paths;
    }
    for (const auto& [name, values] : columns)
    {
        set->add_attributes(name);
        auto encoded = protocol::encodeValues(values, *set->add_columns());
        if (!encoded)
        {
            return encoded;
        }
    }
    return {};
}

/** @brief The selected attributes and prims of a read: attributes other than `usd-path`, and a path list. */
struct Selection
{
    std::vector<std::string> attributes;
    std::vector<std::string> paths;
};

interfaces::Result<Selection> selectionOf(const wire::ReadRequest& spec)
{
    Selection selection;
    for (const auto& name : spec.select())
    {
        if (name.empty() || name.find('*') != std::string::npos)
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInvalidArgument, "Invalid attribute name '" + name + "'"));
        }
        if (name != protocol::g_kPathAttribute &&
            std::find(selection.attributes.begin(), selection.attributes.end(), name) == selection.attributes.end())
        {
            selection.attributes.push_back(name);
        }
    }
    if (spec.filter().predicates_size() == 0)
    {
        return selection;
    }
    auto query = protocol::decodeFilter(spec.filter());
    if (!query)
    {
        return interfaces::Unexpected(std::move(query.getError()));
    }
    const auto* list = QueryAccess::pathList(query.getValue());
    if (!list)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eNotSupported, "A participant reads a path list of prims"));
    }
    selection.paths = *list;
    return selection;
}

} // namespace

struct ParticipantRouter::Participant
{
    /** @brief Serves one bind at a time, outside the router's lock. */
    std::mutex binding;
    /** @brief The bound endpoint, set once under binding; null until bound. */
    std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint;
    /** @brief Set under binding when a failed bind removed this entry; a caller that waited on it looks again. */
    bool retired{ false };
    /** @brief Whether an activation read opened an activation, which ends the participant's initialization. */
    std::atomic<bool> activated{ false };
    /** @brief Serves one step write at a time. */
    std::mutex writes;
    /** @brief Activation time and attempt number of the last accepted step write; guarded by writes. */
    std::optional<std::pair<int64_t, uint32_t>> accepted;
    /**
     * @brief Activation time of a step write the endpoint may or may not have applied; guarded by writes. Never
     * forgotten, as no later step write of the participant can be applied safely.
     */
    std::optional<int64_t> unresolved;
};

ParticipantRouter::ParticipantRouter(ParticipantBinder bind, std::chrono::milliseconds maximumWait)
    : m_bind(std::move(bind)), m_maximumWait(maximumWait)
{
}

interfaces::Result<std::shared_ptr<ParticipantRouter::Participant>> ParticipantRouter::_participant(
    const std::string& participantId)
{
    const auto shutDown = []
    { return interfaces::Unexpected(failure(interfaces::StatusCode::eUnavailable, "The server is shutting down")); };
    for (;;)
    {
        std::shared_ptr<Participant> participant;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_closed.load())
            {
                return shutDown();
            }
            auto& entry = m_participants[participantId];
            if (!entry)
            {
                entry = std::make_shared<Participant>();
            }
            participant = entry;
        }
        // The binder runs outside the router's lock, so a slow bind delays only its own participant.
        std::lock_guard<std::mutex> binding(participant->binding);
        if (participant->retired)
        {
            continue;
        }
        if (participant->endpoint)
        {
            return participant;
        }
        auto endpoint = m_bind(participantId);
        if (!endpoint || !endpoint.getValue())
        {
            // Keep no entry for an identity that is not served, so unknown identities do not accumulate; callers
            // that wait on this entry look again instead of binding on it.
            participant->retired = true;
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                const auto found = m_participants.find(participantId);
                if (found != m_participants.end() && found->second == participant)
                {
                    m_participants.erase(found);
                }
            }
            if (!endpoint)
            {
                return interfaces::Unexpected(std::move(endpoint.getError()));
            }
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eNotFound, "Participant '" + participantId + "' is not served"));
        }
        participant->endpoint = std::move(endpoint.getValue());
        // close() sets m_closed before it closes bound endpoints under their binding locks, so one of the two closes
        // it.
        if (m_closed.load())
        {
            participant->endpoint->close();
            return shutDown();
        }
        return participant;
    }
}

void ParticipantRouter::close()
{
    std::vector<std::shared_ptr<Participant>> participants;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_closed = true;
        for (const auto& [identity, participant] : m_participants)
        {
            participants.push_back(participant);
        }
    }
    for (const auto& participant : participants)
    {
        std::lock_guard<std::mutex> binding(participant->binding);
        if (participant->endpoint)
        {
            participant->endpoint->close();
        }
    }
}

protocol::CallStatus ParticipantRouter::read(protocol::IServerCall& call,
                                             const MappingReader& readMapping,
                                             const std::string& participantId,
                                             const wire::ReadWorldStateRequest& request,
                                             wire::ReadWorldStateResponse& response)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ParticipantRouter.read");

    if (request.query_case() != wire::ReadWorldStateRequest::kRead)
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "A participant read has no continuation");
    }
    auto barrier = metadataValue(call, protocol::g_kRunBarrierMetadata);
    auto activation = metadataValue(call, protocol::g_kActivationReadMetadata);
    auto viewTerminal = metadataValue(call, protocol::g_kViewTerminalMetadata);
    if (!barrier || !activation || !viewTerminal)
    {
        return fail(call, !barrier    ? barrier.getError() :
                          !activation ? activation.getError() :
                                        viewTerminal.getError());
    }
    const bool opens = barrier.getValue() == std::optional<std::string>("1");
    const bool waits = activation.getValue() == std::optional<std::string>("1");
    if ((barrier.getValue() && !opens) || (activation.getValue() && !waits) || (opens && waits))
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "Invalid participant read metadata");
    }
    // A terminal view names its terminal answer on its activation reads, and only there.
    const auto& terminal = viewTerminal.getValue();
    if (terminal &&
        (!waits || (*terminal != protocol::g_kWriteOutcomeUnresolved && *terminal != protocol::g_kWriteOutcomeTerminal)))
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "The terminal view entry of an activation read is 'unresolved' or 'terminal'");
    }
    auto participant = _participant(participantId);
    if (!participant)
    {
        return failBinding(call, participant.getError());
    }
    auto& state = *participant.getValue();
    auto& endpoint = *state.endpoint;
    auto selection = selectionOf(request.read());
    if (!selection)
    {
        return fail(call, selection.getError());
    }
    const auto& select = selection.getValue();
    // A read without an open activation fails with ePreconditionFailed; open() tells whether the run ended.
    const auto readFailure = [&](interfaces::Status status) -> interfaces::Status
    {
        if (status.code == interfaces::StatusCode::ePreconditionFailed)
        {
            auto opened = endpoint.open({ std::chrono::steady_clock::now() });
            if (!opened)
            {
                return std::move(opened.getError());
            }
        }
        return status;
    };
    const auto budget =
        budgetOf(call, std::min(std::chrono::milliseconds(std::max<int64_t>(request.max_wait_ms(), 0)), m_maximumWait));

    using Groups = std::vector<std::pair<interfaces::Values::StringList, wire::ValueColumn>>;
    // The rows of `values`, as the group of `paths`.
    const auto addGroup = [](Groups& groups, interfaces::Values::StringList paths, const interfaces::Values& values)
    {
        groups.emplace_back(std::move(paths), wire::ValueColumn());
        return protocol::encodeValues(values, groups.back().second);
    };
    // Read prim by prim, and answer the prims that have the attribute, in one group per encoding, as prims may hold
    // an attribute with different types.
    const auto readEachPrim = [&](const std::string& attribute, Groups& groups) -> interfaces::Result<void>
    {
        for (const auto& path : select.paths)
        {
            auto value = endpoint.read(interfaces::Query(std::vector<std::string>{ path }), attribute, std::nullopt);
            if (!value)
            {
                if (interfaces::details::isAbsent(value.getError()))
                {
                    continue;
                }
                return interfaces::Unexpected(readFailure(std::move(value.getError())));
            }
            wire::ValueColumn row;
            auto encoded = protocol::encodeValues(value.getValue(), row);
            if (!encoded)
            {
                return encoded;
            }
            auto group =
                std::find_if(groups.begin(), groups.end(),
                             [&](const auto& candidate) { return protocol::sameEncoding(candidate.second, row); });
            if (group == groups.end())
            {
                group = groups.emplace(groups.end());
            }
            auto appended = protocol::appendRows(row, { 0 }, group->second);
            if (!appended)
            {
                return appended;
            }
            group->first.push_back(path);
        }
        return {};
    };
    // The selection's prims that are in `keep`, in the selection's order with its repeats.
    const auto keeping = [&](const interfaces::Values::StringList& keep)
    {
        const std::set<std::string> kept(keep.begin(), keep.end());
        interfaces::Values::StringList present;
        std::copy_if(select.paths.begin(), select.paths.end(), std::back_inserter(present),
                     [&](const std::string& path) { return kept.count(path) != 0; });
        return present;
    };
    // The paths a HAS read of `attribute` lists, no value when the endpoint cannot list them.
    const auto listHolding =
        [&](const std::string& attribute) -> interfaces::Result<std::optional<interfaces::Values::StringList>>
    {
        auto holding = interfaces::Query(select.paths);
        holding.has(attribute);
        auto listed = endpoint.read(holding, protocol::g_kPathAttribute, std::nullopt);
        if (!listed && listed.getError().code != interfaces::StatusCode::eNotSupported)
        {
            return interfaces::Unexpected(readFailure(std::move(listed.getError())));
        }
        const auto* having =
            listed ? std::get_if<interfaces::Values::StringList>(&listed.getValue().getStorage()) : nullptr;
        return having ? std::optional<interfaces::Values::StringList>(*having) : std::nullopt;
    };
    // Prims whose rows differ in shape, such as point clouds of different sizes, as one group of per-prim arrays. No
    // value when some prim lacks a row, or the read fails: the caller's dense failure then stands.
    const auto readRagged = [&](const std::vector<std::string>& paths, const std::string& attribute,
                                Groups& groups) -> std::optional<interfaces::Result<void>>
    {
        auto table = endpoint.readAttributes(interfaces::Query(paths), { attribute }, std::nullopt);
        if (!table || table.getValue().columns.size() != 1)
        {
            return std::nullopt;
        }
        auto& column = table.getValue().columns.front();
        // One group per element type, as a column holds one type; the client places each group's rows by path.
        std::vector<std::pair<std::vector<std::string>, std::vector<array::Array>>> byType;
        std::map<array::Dtype::Kind, size_t> typeIndex;
        for (size_t row = 0; row < column.rows.size(); ++row)
        {
            if (!column.rows[row])
            {
                return std::nullopt;
            }
            const auto [found, added] = typeIndex.emplace(column.rows[row]->dtype().kind(), byType.size());
            if (added)
            {
                byType.emplace_back();
            }
            byType[found->second].first.push_back(paths[row]);
            byType[found->second].second.push_back(std::move(*column.rows[row]));
        }
        for (auto& [typePaths, rows] : byType)
        {
            groups.emplace_back(std::move(typePaths), wire::ValueColumn());
            if (auto encoded = protocol::encodeRows(
                    rows, byType.size() == 1 ? column.typeName : std::nullopt, groups.back().second);
                !encoded)
            {
                return encoded;
            }
        }
        return interfaces::Result<void>();
    };
    // For more prims than are read one at a time, answer the prims that have the attribute together; the client
    // finds the ones that are not answered. `absent` is the whole read's failure, which stands when no list of
    // prims can be had. As the simulation's server does, first narrow the selection to the prims that exist and read
    // that, as an attribute computed for existing prims is not matched by HAS; only then list the holders.
    const auto readHolders = [&](const std::string& attribute, Groups& groups,
                                 interfaces::Status absent) -> interfaces::Result<void>
    {
        auto exist = endpoint.read(interfaces::Query(select.paths), protocol::g_kPathAttribute, std::nullopt);
        if (!exist && !interfaces::details::isAbsent(exist.getError()))
        {
            return interfaces::Unexpected(readFailure(std::move(exist.getError())));
        }
        if (!exist)
        {
            auto existing = listHolding(std::string(protocol::g_kPathAttribute));
            if (!existing)
            {
                return interfaces::Unexpected(std::move(existing.getError()));
            }
            if (existing.getValue() && existing.getValue()->size() < select.paths.size())
            {
                auto present = keeping(*existing.getValue());
                if (present.empty())
                {
                    return {};
                }
                auto narrowed = endpoint.read(interfaces::Query(present), attribute, std::nullopt);
                if (narrowed)
                {
                    return addGroup(groups, std::move(present), narrowed.getValue());
                }
                if (needsRaggedRead(narrowed.getError()))
                {
                    if (auto ragged = readRagged(present, attribute, groups))
                    {
                        return std::move(*ragged);
                    }
                }
                if (!interfaces::details::isAbsent(narrowed.getError()))
                {
                    return interfaces::Unexpected(readFailure(std::move(narrowed.getError())));
                }
            }
        }
        auto having = listHolding(attribute);
        if (!having)
        {
            return interfaces::Unexpected(std::move(having.getError()));
        }
        if (!having.getValue())
        {
            return interfaces::Unexpected(readFailure(std::move(absent)));
        }
        auto present = keeping(*having.getValue());
        if (present.empty())
        {
            return {};
        }
        // Holders with different types, or a read that fails otherwise, fail the whole read.
        auto holders = endpoint.read(interfaces::Query(present), attribute, std::nullopt);
        if (!holders)
        {
            if (needsRaggedRead(holders.getError()))
            {
                if (auto ragged = readRagged(present, attribute, groups))
                {
                    return std::move(*ragged);
                }
            }
            return interfaces::Unexpected(readFailure(std::move(holders.getError())));
        }
        return addGroup(groups, std::move(present), holders.getValue());
    };

    // The selected values of the open activation's input: one result set per attribute, of the prims that have it.
    const auto readSelection = [&]() -> interfaces::Result<void>
    {
        if (select.paths.empty())
        {
            return {};
        }
        for (const auto& attribute : select.attributes)
        {
            Groups groups;
            auto values = endpoint.read(interfaces::Query(select.paths), attribute, std::nullopt);
            if (values)
            {
                auto encoded = addGroup(groups, select.paths, values.getValue());
                if (!encoded)
                {
                    return encoded;
                }
            }
            else if (auto ragged = needsRaggedRead(values.getError()) ? readRagged(select.paths, attribute, groups) :
                                                                        std::nullopt)
            {
                if (!*ragged)
                {
                    return std::move(*ragged);
                }
            }
            else if (!interfaces::details::isAbsent(values.getError()))
            {
                return interfaces::Unexpected(readFailure(std::move(values.getError())));
            }
            else if (select.paths.size() > 1)
            {
                // Some prims lack the attribute, or hold it with different types.
                auto answered = select.paths.size() > protocol::g_kMaximumPrimByPrim ?
                                    readHolders(attribute, groups, std::move(values.getError())) :
                                    readEachPrim(attribute, groups);
                if (!answered)
                {
                    return answered;
                }
            }
            for (auto& [present, gathered] : groups)
            {
                auto* set = response.add_result_sets();
                set->add_attributes(std::string(protocol::g_kPathAttribute));
                auto paths = protocol::encodeValues(interfaces::Values(present), *set->add_columns());
                if (!paths)
                {
                    return paths;
                }
                set->add_attributes(attribute);
                *set->add_columns() = std::move(gathered);
            }
        }
        return {};
    };

    if (opens)
    {
        auto opened = endpoint.open({ budget.until });
        if (!opened)
        {
            return fail(call, opened.getError());
        }
        if (!opened.getValue())
        {
            return idle(call, budget);
        }
        // The run barrier also waits for the run's time-to-ordinal mapping, which the participant binds to.
        auto interval = std::chrono::milliseconds(1);
        auto mapping = readMapping();
        while (!mapping && mapping.getError().code == interfaces::StatusCode::eOutOfRange &&
               std::chrono::steady_clock::now() < budget.until && !m_closed.load() && !call.isCancelled())
        {
            std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(
                interval, budget.until - std::chrono::steady_clock::now()));
            interval = std::min(interval * 2, std::chrono::milliseconds(16));
            mapping = readMapping();
        }
        if (m_closed.load())
        {
            return fail(call, interfaces::StatusCode::eUnavailable, "The server is shutting down");
        }
        const auto failMapping = [&](const interfaces::Status& status)
        {
            protocol::addStatusDetails(call, status);
            return fail(call, status);
        };
        if (!mapping)
        {
            return mapping.getError().code == interfaces::StatusCode::eOutOfRange ? idle(call, budget) :
                                                                                    failMapping(mapping.getError());
        }
        auto binding = endpoint.getBinding();
        if (!binding)
        {
            return fail(call, binding.getError());
        }
        // The binding answers the run the mapping was read for only while that run still serves the server.
        if (const auto still = readMapping(); !still)
        {
            return failMapping(still.getError());
        }
        const auto& bound = binding.getValue();
        const auto own = std::string(progression::g_kEndpointPrimPathPrefix) + participantId;
        const auto selected = [&](progression::Attribute attribute)
        {
            const auto name = progression::getAttributeSchema(attribute).name;
            return std::find(select.attributes.begin(), select.attributes.end(), name) != select.attributes.end();
        };
        const auto name = [](progression::Attribute attribute)
        { return std::string(progression::getAttributeSchema(attribute).name); };
        for (const auto& path : select.paths)
        {
            std::vector<std::pair<std::string, interfaces::Values>> columns;
            if (path == progression::g_kRootPrimPath)
            {
                if (selected(progression::Attribute::eTimeZeroOrdinal))
                {
                    columns.emplace_back(
                        name(progression::Attribute::eTimeZeroOrdinal), int64Value(mapping.getValue().timeZeroOrdinal));
                }
                if (selected(progression::Attribute::eRoleCount))
                {
                    columns.emplace_back(
                        name(progression::Attribute::eRoleCount), int64Value(mapping.getValue().roleCount));
                }
            }
            else if (path == own)
            {
                if (selected(progression::Attribute::ePosition))
                {
                    columns.emplace_back(name(progression::Attribute::ePosition), int64Value(bound.position));
                }
                if (selected(progression::Attribute::eReactive))
                {
                    columns.emplace_back(name(progression::Attribute::eReactive), boolValue(bound.reactive));
                }
                if (selected(progression::Attribute::eLatencyMinNs))
                {
                    columns.emplace_back(
                        name(progression::Attribute::eLatencyMinNs), int64Value(bound.latencyMin.count()));
                }
                // The latency is a whole number of nanoseconds, so its divisor is always 1.
                if (selected(progression::Attribute::eLatencyMinDivisor))
                {
                    columns.emplace_back(name(progression::Attribute::eLatencyMinDivisor), int64Value(1));
                }
                if (bound.initializationOrdinal && selected(progression::Attribute::eInitOrdinal))
                {
                    columns.emplace_back(
                        name(progression::Attribute::eInitOrdinal), int64Value(*bound.initializationOrdinal));
                }
                if (bound.rate && selected(progression::Attribute::eRateNumerator))
                {
                    columns.emplace_back(name(progression::Attribute::eRateNumerator),
                                         int64Value(static_cast<int64_t>(bound.rate->numerator)));
                }
                if (bound.rate && selected(progression::Attribute::eRateDenominator))
                {
                    columns.emplace_back(name(progression::Attribute::eRateDenominator),
                                         int64Value(static_cast<int64_t>(bound.rate->denominator)));
                }
                if (bound.outputRate && selected(progression::Attribute::eOutputRateNumerator))
                {
                    columns.emplace_back(name(progression::Attribute::eOutputRateNumerator),
                                         int64Value(static_cast<int64_t>(bound.outputRate->numerator)));
                }
                if (bound.outputRate && selected(progression::Attribute::eOutputRateDenominator))
                {
                    columns.emplace_back(name(progression::Attribute::eOutputRateDenominator),
                                         int64Value(static_cast<int64_t>(bound.outputRate->denominator)));
                }
                if (bound.reactive && selected(progression::Attribute::eInputs))
                {
                    interfaces::Values::StringList inputs;
                    for (const auto& producer : bound.producers)
                    {
                        inputs.push_back(std::string(progression::g_kEndpointPrimPathPrefix) + producer);
                    }
                    columns.emplace_back(name(progression::Attribute::eInputs),
                                         interfaces::Values(interfaces::Values::NestedStringList{ inputs }));
                }
            }
            auto added = addPrimSet(response, path, columns);
            if (!added)
            {
                return fail(call, added.getError());
            }
        }
        return protocol::CallStatus{};
    }

    if (waits)
    {
        // A terminal view never waits and never opens an activation: it learns the run's end, or its terminal answer.
        if (terminal)
        {
            auto opened = endpoint.open({ std::chrono::steady_clock::now() });
            if (!opened)
            {
                return fail(call, opened.getError());
            }
            return terminalAnswer(call, *terminal);
        }
        auto reply = endpoint.waitForActivation({ budget.until });
        if (!reply)
        {
            return fail(call, reply.getError());
        }
        switch (reply.getValue().outcome)
        {
        case ActivationOutcome::eNotReady:
            return idle(call, budget);
        case ActivationOutcome::eStopped:
            call.addTrailer(protocol::g_kRunStateMetadata, "stopped");
            return protocol::CallStatus{};
        case ActivationOutcome::eActivation:
            break;
        }
        state.activated = true;
        {
            // The step write record belongs to the previous activation.
            std::lock_guard<std::mutex> lock(state.writes);
            state.accepted.reset();
        }
        auto values = readSelection();
        if (!values)
        {
            return fail(call, values.getError());
        }
        if (!endpoint.getOutputTime())
        {
            call.addTrailer(protocol::g_kSkipOutputMetadata, "1");
        }
        call.addTrailer(protocol::g_kActivationTimeMetadata, std::to_string(reply.getValue().time));
        return protocol::CallStatus{};
    }

    // An ordinary read names one time: the initialization's before the first activation, the open activation's after.
    const auto& range = request.read().simulation_time_range();
    if (!range.has_simulation_time_ns() || range.has_start_simulation_time_ns())
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "A participant read names one simulation time");
    }
    const auto time = range.simulation_time_ns();
    const auto readable = state.activated.load() ? endpoint.getCurrentTime() : progression::g_kInitializationTimeNs;
    if (time != readable)
    {
        return fail(call, interfaces::StatusCode::eNotSupported,
                    "A participant reads at " + std::to_string(readable) + " ns, not at " + std::to_string(time) + " ns");
    }
    auto values = readSelection();
    if (!values)
    {
        return fail(call, values.getError());
    }
    return protocol::CallStatus{};
}

protocol::CallStatus ParticipantRouter::write(protocol::IServerCall& call,
                                              const std::string& participantId,
                                              const wire::WriteWorldStateRequest& request)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ParticipantRouter.write");

    auto reported = metadataValue(call, protocol::g_kParticipantFailureMetadata);
    auto attemptText = metadataValue(call, protocol::g_kStepAttemptMetadata);
    auto advance = metadataValue(call, protocol::g_kAdvanceOutputTimeMetadata);
    if (!reported || !attemptText || !advance)
    {
        return fail(call, !reported ? reported.getError() : !attemptText ? attemptText.getError() : advance.getError());
    }
    if (reported.getValue() && advance.getValue())
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "A write carries a failure report or an output time advance, not both");
    }
    auto participant = _participant(participantId);
    if (!participant)
    {
        return failBinding(call, participant.getError());
    }
    auto& state = *participant.getValue();
    if (reported.getValue())
    {
        if (request.write_size() != 0)
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument, "A failure report carries no writes");
        }
        auto failed = state.endpoint->participantFailed(*reported.getValue());
        return failed ? protocol::CallStatus{} : fail(call, failed.getError());
    }
    if (advance.getValue())
    {
        const auto& text = *advance.getValue();
        int64_t outputTime = 0;
        const auto* end = text.data() + text.size();
        const auto parsed = std::from_chars(text.data(), end, outputTime);
        if (request.write_size() != 0 || parsed.ec != std::errc{} || parsed.ptr != end)
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument,
                        "An output time advance carries no writes and one decimal time");
        }
        std::lock_guard<std::mutex> lock(state.writes);
        if (state.unresolved)
        {
            return fail(call, interfaces::StatusCode::eAmbiguousWrite,
                        "The outcome of the step write that ends the activation at " +
                            std::to_string(*state.unresolved) + " ns is unresolved");
        }
        // Without output latency, the output time already reaches the open activation's time.
        const auto open =
            state.activated.load() ? state.endpoint->getCurrentTime() : progression::g_kInitializationTimeNs;
        if (outputTime > open)
        {
            return fail(call, interfaces::StatusCode::eNotSupported,
                        "Advancing the output time beyond the open activation needs output latency, which is not "
                        "supported");
        }
        return protocol::CallStatus{};
    }

    uint32_t attempt = 1;
    if (attemptText.getValue())
    {
        const auto& text = *attemptText.getValue();
        const auto* end = text.data() + text.size();
        const auto parsed = std::from_chars(text.data(), end, attempt);
        if (parsed.ec != std::errc{} || parsed.ptr != end || attempt == 0)
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument, "Invalid step write attempt '" + text + "'");
        }
    }
    if (request.write_size() == 0)
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "A step write has no operations");
    }
    for (const auto& operation : request.write())
    {
        if (operation.has_delete_() || operation.has_update_simulation_time_ns())
        {
            return fail(call, interfaces::StatusCode::eNotSupported, "A step write carries only updates");
        }
        if (!operation.has_update())
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument, "A write operation has no content");
        }
        if (operation.update().write_mode() == wire::INSERT)
        {
            return fail(call, interfaces::StatusCode::eNotSupported, "Create-only writes are not supported");
        }
    }

    // The last update ends the activation: keyed by the participant's own prim, at the activation's time.
    const auto& progress = request.write(request.write_size() - 1).update();
    const auto own = std::string(progression::g_kEndpointPrimPathPrefix) + participantId;
    auto keys = protocol::decodeValues(progress.keys().values());
    const auto* ownKeys = keys ? std::get_if<interfaces::Values::StringList>(&keys.getValue().getStorage()) : nullptr;
    if (progress.keys().attribute().attribute_name() != protocol::g_kPathAttribute || !ownKeys ||
        *ownKeys != interfaces::Values::StringList{ own } || !progress.has_simulation_time_ns())
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "A step write ends with an update of '" + own + "' at the time of the activation it ends");
    }
    const int64_t activationTime = progress.simulation_time_ns();
    std::optional<int64_t> deadline;
    std::optional<int64_t> latencyNs;
    std::optional<int64_t> latencyDivisor;
    for (const auto& column : progress.values())
    {
        const auto schema = progression::findAttributeSchema(column.attribute().attribute_name());
        auto value = protocol::decodeValues(column.values());
        const auto* stored = value ? std::get_if<array::Array>(&value.getValue().getStorage()) : nullptr;
        if (!schema || !stored || stored->dtype() != array::Dtype::Int64() || stored->size() != 1 ||
            (schema->attribute != progression::Attribute::eDeadlineNs &&
             schema->attribute != progression::Attribute::eLatencyMinNs &&
             schema->attribute != progression::Attribute::eLatencyMinDivisor))
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument,
                        "A step write's progress carries one int64 '__sp:deadlineNs' and optionally "
                        "'__sp:latencyMinNs' with '__sp:latencyMinDivisor'");
        }
        const int64_t number = stored->item<int64_t>();
        switch (schema->attribute)
        {
        case progression::Attribute::eDeadlineNs:
            deadline = number;
            break;
        case progression::Attribute::eLatencyMinNs:
            latencyNs = number;
            break;
        default:
            latencyDivisor = number;
            break;
        }
    }
    if (!deadline)
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument, "A step write needs '__sp:deadlineNs'");
    }
    // The latency is latencyMinNs / latencyMinDivisor nanoseconds; a divisor travels only with the latency.
    if (latencyDivisor && (!latencyNs || *latencyDivisor < 1))
    {
        return fail(call, interfaces::StatusCode::eInvalidArgument,
                    "'__sp:latencyMinDivisor' is at least 1 and travels with '__sp:latencyMinNs'");
    }
    std::optional<interfaces::Duration> latency;
    if (latencyNs)
    {
        const int64_t divisor = latencyDivisor.value_or(1);
        if (*latencyNs % divisor != 0)
        {
            return fail(call, interfaces::StatusCode::eNotSupported,
                        "A latency that is not a whole number of nanoseconds is not supported");
        }
        latency = interfaces::Duration(*latencyNs / divisor);
    }

    // The payload travels with the step write, which the endpoint applies whole or not at all.
    interfaces::details::StepWrite step;
    if (*deadline != progression::g_kNoDeadlineNs)
    {
        step.deadline = *deadline;
    }
    step.latencyMin = latency;
    for (int index = 0; index + 1 < request.write_size(); ++index)
    {
        const auto& update = request.write(index).update();
        auto paths = protocol::decodeValues(update.keys().values());
        const auto* list = paths ? std::get_if<interfaces::Values::StringList>(&paths.getValue().getStorage()) : nullptr;
        if (update.keys().attribute().attribute_name() != protocol::g_kPathAttribute || !list || update.values_size() == 0)
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument,
                        "A payload update is keyed by 'usd-path' and writes at least one attribute");
        }
        if (std::any_of(list->begin(), list->end(),
                        [](const std::string& path) { return progression::isReservedPrimPath(path); }))
        {
            return fail(call, interfaces::StatusCode::eInvalidArgument, "'/__sp' prims are reserved");
        }
        // Initialization output, at -1, and output at the activation's own time take the activation's time.
        const std::optional<interfaces::Timestamp> time =
            update.has_simulation_time_ns() && update.simulation_time_ns() >= 0 &&
                    update.simulation_time_ns() != activationTime ?
                std::optional<interfaces::Timestamp>(update.simulation_time_ns()) :
                std::nullopt;
        for (const auto& column : update.values())
        {
            const auto& attribute = column.attribute().attribute_name();
            if (attribute.empty() || attribute == protocol::g_kPathAttribute ||
                progression::isReservedAttributeName(attribute) || progression::isReservedInputName(attribute))
            {
                return fail(
                    call, interfaces::StatusCode::eInvalidArgument, "Invalid payload attribute '" + attribute + "'");
            }
            // Untyped unless the participant named a type, so the host takes the values as a view's of host code.
            auto values = protocol::decodeWrittenValues(column.values());
            if (!values)
            {
                return fail(call, values.getError());
            }
            step.payload.push_back({ *list, attribute, std::move(values.getValue()), time });
        }
    }

    std::lock_guard<std::mutex> lock(state.writes);
    // A step write whose outcome is unknown may have been applied, so no step write may follow it.
    if (state.unresolved)
    {
        return fail(call, interfaces::StatusCode::eAmbiguousWrite,
                    "The outcome of the step write that ends the activation at " + std::to_string(*state.unresolved) +
                        " ns is unresolved");
    }
    // An identical resend of the accepted attempt is answered from the record, without applying it again.
    if (state.accepted == std::make_pair(activationTime, attempt))
    {
        return protocol::CallStatus{};
    }
    if (call.isCancelled())
    {
        return fail(call, interfaces::StatusCode::eCancelled, "The step write was cancelled");
    }
    // A step write ends the open activation, or the initialization before the first one; a stale one ends nothing and
    // fails its precondition, as the reference endpoint answers a write of an activation that is not open.
    const auto open = state.activated.load() ? state.endpoint->getCurrentTime() : progression::g_kInitializationTimeNs;
    if (activationTime != open)
    {
        return fail(call, interfaces::StatusCode::ePreconditionFailed,
                    "A step write ends the activation at " + std::to_string(open) + " ns, not at " +
                        std::to_string(activationTime) + " ns");
    }
    interfaces::Result<void> written;
    try
    {
        written = state.endpoint->write(step, { budgetOf(call, m_maximumWait).until });
    }
    catch (const std::exception& error)
    {
        written = interfaces::Unexpected(failure(interfaces::StatusCode::eAmbiguousWrite,
                                                 std::string("The step write failed while applied: ") + error.what()));
    }
#if defined(__GLIBCXX__)
    // Thread cancellation unwinds with this type; it must be rethrown.
    catch (const abi::__forced_unwind&)
    {
        throw;
    }
#endif
    catch (...)
    {
        written = interfaces::Unexpected(
            failure(interfaces::StatusCode::eAmbiguousWrite, "The step write failed while applied"));
    }
    if (!written)
    {
        if (written.getError().code == interfaces::StatusCode::eAmbiguousWrite)
        {
            // Neither applying it again nor a corrected attempt is safe, so the participant cannot go on: it fails,
            // as when it reports a permanent failure itself. The latch keeps it from stepping even if that fails.
            state.unresolved = activationTime;
            try
            {
                (void)state.endpoint->participantFailed(written.getError().message);
            }
#if defined(__GLIBCXX__)
            catch (const abi::__forced_unwind&)
            {
                throw;
            }
#endif
            catch (...)
            {
                // The answer below reports the unresolved outcome either way.
            }
        }
        return fail(call, written.getError());
    }
    state.accepted = std::make_pair(activationTime, attempt);
    return protocol::CallStatus{};
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
