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
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/InProcessListener.hpp>
#include <isaacsim/server/simulation/PrimPath.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace server
{
namespace simulation
{

namespace
{

namespace interfaces = common::interfaces;
namespace ovsim = protocol::ovsim;
namespace progression = interfaces::details::progression;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
using Deadline = std::chrono::system_clock::time_point;

interfaces::Unexpected failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/** @brief One dispatched call: no request metadata, the caller's deadline, and the trailers the handler adds. */
class Call final : public ovsim::IServerCall
{
public:
    Call(Deadline deadline, const std::atomic<bool>& stopped) : m_deadline(deadline), m_stopped(stopped)
    {
    }

    ovsim::RequestMetadata getRequestMetadata(std::string_view /*key*/) const override
    {
        return {};
    }

    Deadline getDeadline() const noexcept override
    {
        return m_deadline;
    }

    bool isCancelled() const noexcept override
    {
        return m_stopped.load() || std::chrono::system_clock::now() >= m_deadline;
    }

    void addTrailer(std::string_view key, std::string_view value) override
    {
        trailers.emplace_back(key, value);
    }

    ovsim::Metadata trailers;

private:
    Deadline m_deadline;
    const std::atomic<bool>& m_stopped;
};

/** @brief The trailers of a call that returned, read as a client reads a finished call's. */
class FinishedCall final : public ovsim::IClientCall
{
public:
    explicit FinishedCall(const ovsim::Metadata& trailers) : m_trailers(trailers)
    {
    }

    void cancel() noexcept override
    {
        // The call has returned; there is nothing left to cancel.
    }

    std::optional<std::string_view> getTrailer(std::string_view key) const override
    {
        const auto found = std::find_if(
            m_trailers.begin(), m_trailers.end(), [key](const auto& trailer) { return trailer.first == key; });
        return found == m_trailers.end() ? std::nullopt : std::optional<std::string_view>(found->second);
    }

private:
    const ovsim::Metadata& m_trailers;
};

/** @brief The names of the canonical call codes, by number. */
constexpr std::array<std::string_view, 17> g_kCallCodeNames{
    "OK",        "CANCELLED",      "UNKNOWN",           "INVALID_ARGUMENT",   "DEADLINE_EXCEEDED",
    "NOT_FOUND", "ALREADY_EXISTS", "PERMISSION_DENIED", "RESOURCE_EXHAUSTED", "FAILED_PRECONDITION",
    "ABORTED",   "OUT_OF_RANGE",   "UNIMPLEMENTED",     "INTERNAL",           "UNAVAILABLE",
    "DATA_LOSS", "UNAUTHENTICATED"
};

/**
 * @brief The paths that name one prim as the server requires; the server refuses a whole read that lists another, so
 * such a path is left out, as a prim that does not exist.
 */
std::vector<std::string> keepPrimPaths(const std::vector<std::string>& paths)
{
    std::vector<std::string> kept;
    std::copy_if(paths.begin(), paths.end(), std::back_inserter(kept),
                 [](const std::string& path) { return namesOnePrim(path); });
    return kept;
}

/** @brief A read request of selected attributes, filtered by prim paths, already kept, and `HAS` predicates. */
interfaces::Result<wire::ReadWorldStateRequest> makeRequest(const std::string& simulationId,
                                                            const std::vector<std::string>& select,
                                                            const std::optional<std::vector<std::string>>& paths,
                                                            const std::vector<std::string>& has,
                                                            wire::History history)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id(simulationId);
    request.set_max_wait_ms(0);
    auto* read = request.mutable_read();
    read->set_history(history);
    for (const auto& name : select)
    {
        read->add_select(name);
    }
    interfaces::Query filter;
    if (paths)
    {
        filter.in(ovsim::g_kPathAttribute, *paths);
    }
    for (const auto& name : has)
    {
        filter.has(name);
    }
    auto encoded = ovsim::encodeQuery(filter, *read->mutable_filter());
    if (!encoded)
    {
        return interfaces::Unexpected(std::move(encoded.getError()));
    }
    return request;
}

/** @brief The wire arm of a column, such as `packed_float3`. */
std::string packedKindOf(const wire::ValueColumn& column)
{
    const auto* field = wire::ValueColumn::descriptor()->FindFieldByNumber(static_cast<int>(column.packed_case()));
    return field ? std::string(field->name()) : std::string();
}

/** @brief The prim paths of a result set's `usd-path` column. */
interfaces::Result<std::vector<std::string>> pathsOf(const wire::ResultSet& set)
{
    for (int index = 0; index < set.attributes_size(); ++index)
    {
        if (set.attributes(index) != ovsim::g_kPathAttribute || index >= set.columns_size())
        {
            continue;
        }
        auto decoded = ovsim::decodeValues(set.columns(index));
        const auto* paths =
            decoded ? std::get_if<interfaces::Values::StringList>(&decoded.getValue().getStorage()) : nullptr;
        if (paths)
        {
            return *paths;
        }
    }
    return failure(interfaces::StatusCode::eDataLoss, "A result set has no prim paths");
}

/** @brief Decode a column, as one array per prim when its array values differ in length. */
interfaces::Result<std::variant<interfaces::Values, std::vector<common::array::Array>>> decodeColumn(
    const wire::ValueColumn& column)
{
    auto values = ovsim::decodeValues(column);
    if (values)
    {
        return std::move(values.getValue());
    }
    if (values.getError().code == interfaces::StatusCode::eNotSupported)
    {
        auto rows = ovsim::decodeRows(column);
        if (rows)
        {
            return std::move(rows.getValue());
        }
    }
    return interfaces::Unexpected(std::move(values.getError()));
}

} // namespace

InProcessListener::~InProcessListener()
{
    shutdown();
}

ovsim::Capabilities InProcessListener::getCapabilities() const noexcept
{
    return ovsim::Capabilities{ true, true, true, true, true };
}

interfaces::Result<void> InProcessListener::start(ovsim::IWorldStateHandler& handler)
{
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_started || m_stopped)
    {
        return failure(interfaces::StatusCode::ePreconditionFailed, "The listener was started before");
    }
    m_started = true;
    m_handler = &handler;
    return {};
}

void InProcessListener::shutdown()
{
    std::unique_lock<std::mutex> lock(m_mutex);
    if (!m_started)
    {
        // A listener never started has nothing to stop, and can still start.
        return;
    }
    m_stopped = true;
    m_idle.wait(lock, [this] { return m_inFlight == 0; });
    m_handler = nullptr;
}

interfaces::Result<void> InProcessListener::_checkServing()
{
    // The same check _dispatch() admits a call by; this one runs before the answers a read gives without a call.
    std::lock_guard<std::mutex> lock(m_mutex);
    if (!m_handler || m_stopped)
    {
        return failure(interfaces::StatusCode::eStopped, "The listener does not serve calls");
    }
    return {};
}

template <typename Request, typename Response>
interfaces::Result<ovsim::Metadata> InProcessListener::_dispatch(
    ovsim::CallStatus (ovsim::IWorldStateHandler::*method)(ovsim::IServerCall&, const Request&, Response&),
    const Request& request,
    Response& response,
    Deadline deadline)
{
    ovsim::IWorldStateHandler* handler = nullptr;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!m_handler || m_stopped)
        {
            return failure(interfaces::StatusCode::eStopped, "The listener does not serve calls");
        }
        handler = m_handler;
        ++m_inFlight;
    }
    // Admitted: the call ends on every exit, and shutdown() waits for it with the mutex released.
    struct Admission
    {
        InProcessListener& listener;
        ~Admission()
        {
            std::lock_guard<std::mutex> lock(listener.m_mutex);
            if (--listener.m_inFlight == 0)
            {
                listener.m_idle.notify_all();
            }
        }
    } admission{ *this };
    Call call(deadline, m_stopped);
    const auto status = (handler->*method)(call, request, response);
    if (status.ok())
    {
        return std::move(call.trailers);
    }
    const FinishedCall finished(call.trailers);
    auto restored = ovsim::finishCall(finished, status).getError();
    ovsim::restoreStatusDetails(finished, restored);
    const auto code = static_cast<int32_t>(status.code);
    const bool named = code >= 0 && static_cast<size_t>(code) < g_kCallCodeNames.size();
    restored.details.insert_or_assign(
        "call_code", named ? std::string(g_kCallCodeNames[static_cast<size_t>(code)]) : std::to_string(code));
    return interfaces::Unexpected(std::move(restored));
}

interfaces::Result<progression::TimeMapping> InProcessListener::_getMapping(const std::string& simulationId,
                                                                            Deadline deadline)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_mapping)
        {
            return *m_mapping;
        }
    }
    // An untimed read of `/__sp`, outside the lock; a run without a mapping yet is read again on the next call.
    const std::string timeZero(progression::getAttributeSchema(progression::Attribute::eTimeZeroOrdinal).name);
    const std::string roleCount(progression::getAttributeSchema(progression::Attribute::eRoleCount).name);
    auto request = makeRequest(simulationId, { timeZero, roleCount },
                               std::vector<std::string>{ std::string(progression::g_kRootPrimPath) }, {}, wire::LATEST);
    if (!request)
    {
        return interfaces::Unexpected(std::move(request.getError()));
    }
    wire::ReadWorldStateResponse response;
    auto called = _dispatch(&ovsim::IWorldStateHandler::readWorldState, request.getValue(), response, deadline);
    if (!called)
    {
        return interfaces::Unexpected(std::move(called.getError()));
    }
    std::map<std::string, int64_t> values;
    for (const auto& set : response.result_sets())
    {
        for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
        {
            if (set.attributes(index) != timeZero && set.attributes(index) != roleCount)
            {
                continue;
            }
            auto decoded = ovsim::decodeValues(set.columns(index));
            const auto* stored = decoded ? std::get_if<common::array::Array>(&decoded.getValue().getStorage()) : nullptr;
            if (!stored || stored->dtype() != common::array::Dtype::Int64() || stored->size() != 1)
            {
                return failure(interfaces::StatusCode::eDataLoss, "'" + set.attributes(index) + "' is not one int64");
            }
            values[set.attributes(index)] = stored->item<int64_t>();
        }
    }
    if (values.count(timeZero) == 0 || values.count(roleCount) == 0)
    {
        return failure(interfaces::StatusCode::eOutOfRange, "The run has no time-to-ordinal mapping yet");
    }
    const progression::TimeMapping mapping{ values[timeZero], values[roleCount] };
    if (!mapping.isValid())
    {
        return failure(interfaces::StatusCode::eDataLoss, "The run's time-to-ordinal mapping is invalid");
    }
    std::lock_guard<std::mutex> lock(m_mutex);
    m_mapping = mapping;
    return mapping;
}

interfaces::Result<InProcessRead> InProcessListener::read(const InProcessReadRequest& request)
{
    const auto paths = request.paths ? std::optional(keepPrimPaths(*request.paths)) : std::nullopt;
    auto serving = _checkServing();
    if (!serving)
    {
        return interfaces::Unexpected(std::move(serving.getError()));
    }
    if (paths && paths->empty())
    {
        // A list that names no prim matches nothing; the server is not asked with an empty one.
        return InProcessRead{};
    }
    auto mapping = _getMapping(request.simulationId, request.deadline);
    if (!mapping)
    {
        return interfaces::Unexpected(std::move(mapping.getError()));
    }
    const auto end = mapping.getValue().getStepEnd(request.endNs);
    const auto start = request.startNs ? mapping.getValue().getOrdinal(*request.startNs, 0) : std::optional<int64_t>(0);
    if (!end || !start)
    {
        return failure(interfaces::StatusCode::ePreconditionFailed, "The time has no ordinal");
    }
    auto select = request.select;
    if (std::find(select.begin(), select.end(), ovsim::g_kPathAttribute) == select.end())
    {
        select.emplace_back(ovsim::g_kPathAttribute);
    }
    auto wireRequest = makeRequest(request.simulationId, select, paths, request.has, wire::LATEST_TIMESTAMPED);
    if (!wireRequest)
    {
        return interfaces::Unexpected(std::move(wireRequest.getError()));
    }
    auto* range = wireRequest.getValue().mutable_read()->mutable_simulation_time_range();
    range->set_simulation_time_ns(*end);
    if (request.startNs)
    {
        range->set_start_simulation_time_ns(*start);
    }
    wire::ReadWorldStateResponse response;
    auto trailers =
        _dispatch(&ovsim::IWorldStateHandler::readWorldState, wireRequest.getValue(), response, request.deadline);
    if (!trailers)
    {
        return interfaces::Unexpected(std::move(trailers.getError()));
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "InProcessListener.convertRead");
    InProcessRead answer;
    const auto leftOut = FinishedCall(trailers.getValue()).getTrailer(ovsim::g_kStatusDetailsMetadata);
    if (leftOut)
    {
        answer.leftOut = std::string(*leftOut);
    }
    for (const auto& set : response.result_sets())
    {
        InProcessSet converted;
        converted.timeNs = mapping.getValue().getTimeOf(set.simulation_time_ns());
        auto paths = pathsOf(set);
        if (!paths)
        {
            return interfaces::Unexpected(std::move(paths.getError()));
        }
        converted.paths = std::move(paths.getValue());
        for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
        {
            if (set.attributes(index) == ovsim::g_kPathAttribute)
            {
                continue;
            }
            const auto& column = set.columns(index);
            auto rows = decodeColumn(column);
            if (!rows)
            {
                return interfaces::Unexpected(std::move(rows.getError()));
            }
            converted.columns.push_back(
                InProcessColumn{ set.attributes(index), packedKindOf(column),
                                 column.has_type_name() ? std::optional<std::string>(column.type_name()) : std::nullopt,
                                 std::move(rows.getValue()) });
        }
        answer.sets.push_back(std::move(converted));
    }
    return answer;
}

interfaces::Result<int64_t> InProcessListener::readSimulationTime(const std::string& simulationId, Deadline deadline)
{
    wire::ReadSimulationTimeRequest request;
    request.set_simulation_id(simulationId);
    wire::ReadSimulationTimeResponse response;
    auto called = _dispatch(&ovsim::IWorldStateHandler::readSimulationTime, request, response, deadline);
    if (!called)
    {
        return interfaces::Unexpected(std::move(called.getError()));
    }
    if (response.simulation_time_ns() < 0)
    {
        return failure(interfaces::StatusCode::eOutOfRange, "The run has no progress yet");
    }
    auto mapping = _getMapping(simulationId, deadline);
    if (!mapping)
    {
        return interfaces::Unexpected(std::move(mapping.getError()));
    }
    // Once the run started, its initial world precedes time step 0, which is not complete until every participant
    // sealed it.
    const auto completed = mapping.getValue().getCompletedTime(response.simulation_time_ns());
    if (completed < 0)
    {
        return failure(interfaces::StatusCode::eOutOfRange, "No time step is complete yet");
    }
    return completed;
}

interfaces::Result<InProcessArms> InProcessListener::readArms(const std::string& simulationId,
                                                              const std::vector<std::string>& paths,
                                                              const std::vector<std::string>& names,
                                                              Deadline deadline)
{
    auto kept = keepPrimPaths(paths);
    auto serving = _checkServing();
    if (!serving)
    {
        return interfaces::Unexpected(std::move(serving.getError()));
    }
    if (kept.empty())
    {
        return InProcessArms{};
    }
    std::vector<std::string> select{ std::string(ovsim::g_kPathAttribute) };
    select.insert(select.end(), names.begin(), names.end());
    auto request = makeRequest(simulationId, select, std::move(kept), {}, wire::LATEST);
    if (!request)
    {
        return interfaces::Unexpected(std::move(request.getError()));
    }
    wire::ReadWorldStateResponse response;
    auto called = _dispatch(&ovsim::IWorldStateHandler::readWorldState, request.getValue(), response, deadline);
    if (!called)
    {
        return interfaces::Unexpected(std::move(called.getError()));
    }
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.server.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "InProcessListener.convertArms");
    InProcessArms arms;
    for (const auto& set : response.result_sets())
    {
        auto setPaths = pathsOf(set);
        if (!setPaths)
        {
            return interfaces::Unexpected(std::move(setPaths.getError()));
        }
        for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
        {
            if (set.attributes(index) == ovsim::g_kPathAttribute)
            {
                continue;
            }
            const auto kind = packedKindOf(set.columns(index));
            for (const auto& path : setPaths.getValue())
            {
                arms.insert_or_assign({ path, set.attributes(index) }, kind);
            }
        }
    }
    return arms;
}

} // namespace simulation
} // namespace server
} // namespace isaacsim
