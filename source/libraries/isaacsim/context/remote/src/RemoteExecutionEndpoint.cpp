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

#include "CallPolicy.hpp"
#include "ClientConfig.hpp"
#include "WireTypeName.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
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
#include <unordered_map>
#include <unordered_set>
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
namespace progression = interfaces::details::progression;
namespace protocol = isaacsim::protocol::ovsim;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::details::ActivationOutcome;
using interfaces::details::ActivationReply;
using interfaces::details::QueryAccess;

interfaces::Status failure(interfaces::StatusCode code, std::string message)
{
    return interfaces::Status{ code, std::move(message), {} };
}

std::string attributeName(progression::Attribute attribute)
{
    return std::string(progression::getAttributeSchema(attribute).name);
}

/** @brief The endpoint's terminal answer a view latches: none, an unresolved step write, or a terminal epoch. */
enum class Terminal
{
    eNone,
    eUnresolved,
    eWorldState,
};

/** @brief The terminal answer a finished call carries, from its protocol::g_kWriteOutcomeMetadata trailer. */
Terminal terminalOf(const protocol::IClientCall& call, const protocol::CallStatus& status)
{
    const auto outcome = call.getTrailer(protocol::g_kWriteOutcomeMetadata);
    if (status.code == protocol::CallCode::eUnknown && outcome == protocol::g_kWriteOutcomeUnresolved)
    {
        return Terminal::eUnresolved;
    }
    if (outcome == protocol::g_kWriteOutcomeTerminal)
    {
        return Terminal::eWorldState;
    }
    return Terminal::eNone;
}

/** @brief The failure of a finished call, with the run's end as the participant route reports it. */
interfaces::Status failureOf(const protocol::IClientCall& call, const protocol::CallStatus& status)
{
    auto result = protocol::fromCallStatus(status, protocol::reportedStatusCode(call));
    // A terminal answer decides first, whatever the code, as a host without the status code trailer sends it.
    switch (terminalOf(call, status))
    {
    case Terminal::eUnresolved:
        result.code = interfaces::StatusCode::eAmbiguousWrite;
        return result;
    case Terminal::eWorldState:
        result.code = interfaces::StatusCode::eInternalError;
        return result;
    case Terminal::eNone:
        break;
    }
    // The endpoint's configuration error, which a host without the status code trailer reports by name.
    if (status.code == protocol::CallCode::eFailedPrecondition &&
        call.getTrailer(protocol::g_kEndpointErrorMetadata) == protocol::g_kEndpointErrorInvalidConfiguration)
    {
        result.code = interfaces::StatusCode::eInvalidArgument;
        return result;
    }
    const auto runState = call.getTrailer(protocol::g_kRunStateMetadata);
    if (runState == "stopped")
    {
        return failure(interfaces::StatusCode::eStopped, "The simulation stopped");
    }
    if (runState == "failed")
    {
        if (auto message = call.getTrailer(protocol::g_kSimulationFailureMetadata))
        {
            result.message = std::string(*message);
        }
        result.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
    }
    return result;
}

/** @brief The one int64 value of a result set's column, if the set has it. */
std::optional<int64_t> int64Of(const wire::ResultSet& set, const std::string& attribute)
{
    for (int column = 0; column < set.attributes_size(); ++column)
    {
        if (set.attributes(column) != attribute)
        {
            continue;
        }
        auto values = protocol::decodeValues(set.columns(column));
        const auto* stored = values ? std::get_if<array::Array>(&values.getValue().getStorage()) : nullptr;
        if (!stored || stored->size() != 1 || stored->dtype() != array::Dtype::Int64())
        {
            return std::nullopt;
        }
        return stored->item<int64_t>();
    }
    return std::nullopt;
}

/** @brief The decoded values of a result set's column, if the set has it. */
std::optional<interfaces::Values> valuesOf(const wire::ResultSet& set, const std::string& attribute)
{
    for (int column = 0; column < set.attributes_size(); ++column)
    {
        if (set.attributes(column) == attribute)
        {
            auto values = protocol::decodeValues(set.columns(column));
            if (values)
            {
                return std::move(values.getValue());
            }
        }
    }
    return std::nullopt;
}

/** @brief The prim paths of a result set, from its `usd-path` column. */
interfaces::Values::StringList pathsOf(const wire::ResultSet& set)
{
    auto values = valuesOf(set, std::string(protocol::g_kPathAttribute));
    const auto* paths = values ? std::get_if<interfaces::Values::StringList>(&values->getStorage()) : nullptr;
    return paths ? *paths : interfaces::Values::StringList{};
}

/** @brief Key an update by a path list. */
interfaces::Result<void> keyUpdate(wire::Update& update, const std::vector<std::string>& paths)
{
    update.mutable_keys()->mutable_attribute()->set_attribute_name(std::string(protocol::g_kPathAttribute));
    return protocol::encodeValues(interfaces::Values(paths), *update.mutable_keys()->mutable_values());
}

/** @brief What the endpoint keeps of a query's path list: its encoded key column and its first repeated path. */
struct EncodedPaths
{
    wire::ValueColumn keys;
    std::optional<std::string> repeated;
};

/** @brief The first path that repeats in a list, in list order. */
std::optional<std::string> firstRepeated(const std::vector<std::string>& paths)
{
    if (paths.size() > 1)
    {
        std::unordered_set<std::string_view> seen;
        seen.reserve(paths.size());
        for (const auto& path : paths)
        {
            if (!seen.insert(path).second)
            {
                return path;
            }
        }
    }
    return std::nullopt;
}

/** @brief The writes of one attribute staged in the open activation, and the index of their paths. */
struct StagedAttribute
{
    /** @brief The staged queries; copies, so their paths stay alive for the index. */
    std::vector<interfaces::Query> queries;
    std::unordered_set<std::string_view> index;
    /** @brief How many queries the index covers; it is built only once a second write needs it. */
    size_t indexed{ 0 };

    /** @brief The first path of a list, in list order, that a staged query selects. */
    const std::string* firstOverlap(const std::vector<std::string>& paths)
    {
        for (; indexed < queries.size(); ++indexed)
        {
            const auto* list = QueryAccess::pathList(queries[indexed]);
            index.insert(list->begin(), list->end());
        }
        for (const auto& path : paths)
        {
            if (index.count(path) != 0)
            {
                return &path;
            }
        }
        return nullptr;
    }
};

} // namespace

struct RemoteExecutionEndpoint::Impl
{
    RemoteExecutionEndpointConfig config;
    std::string ownPath;

    std::atomic<bool> closed{ false };
    /** @brief Calls in flight, cancelled by close(); guarded by callsMutex. */
    std::set<protocol::IClientCall*> calls;
    std::mutex callsMutex;

    mutable std::mutex mutex;
    /** @brief The binding open() received; guarded by mutex. */
    std::optional<interfaces::details::EndpointBinding> binding;
    /** @brief Whether an activation opened since the endpoint opened; guarded by mutex. */
    bool activated{ false };
    /** @brief Whether an activation is open, until the step write that ends it; guarded by mutex. */
    bool activationOpen{ false };
    /** @brief Whether the host's reply marked the open activation as one without an output slot; guarded by mutex.
     */
    bool skipOutput{ false };
    /** @brief Outputs staged for the open activation's step write; guarded by mutex. */
    std::vector<wire::Update> staged;
    /** @brief The staged outputs' paths by attribute; guarded by mutex. */
    std::unordered_map<std::string, StagedAttribute> stagedColumns;
    /** @brief Identity under which a query keeps the key column this endpoint encoded of its paths. */
    std::shared_ptr<const void> keysOwner = std::make_shared<int>(0);
    /** @brief Step write attempts sent for the open activation; guarded by mutex. */
    uint32_t attempts{ 0 };
    /**
     * @brief A step write whose outcome is unknown, as the service could not be reached, and its attempt number; the
     * next write() resends it unchanged. Guarded by mutex.
     */
    std::optional<std::pair<wire::WriteWorldStateRequest, uint32_t>> dispatched;
    /**
     * @brief Whether the last step write was accepted and its activation has not opened yet; a step write until then
     * is the same one, already sent. Guarded by mutex.
     */
    bool accepted{ false };
    /**
     * @brief The host's terminal answer, an unresolved step write or a terminal World State epoch, which ends the
     * participant: later activation reads name it, and step writes and staging fail. Guarded by mutex.
     */
    Terminal terminal{ Terminal::eNone };
    std::atomic<interfaces::Timestamp> current{ 0 };

    interfaces::Result<void> checkOpen() const
    {
        if (closed.load())
        {
            return interfaces::Unexpected(failure(interfaces::StatusCode::eUnavailable, "The endpoint is closed"));
        }
        return {};
    }

    /** @brief eAmbiguousWrite once a step write was unresolved, eInternalError once the epoch is terminal. */
    interfaces::Result<void> checkResolved() const
    {
        switch (terminal)
        {
        case Terminal::eUnresolved:
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eAmbiguousWrite, "The outcome of an earlier step write is unresolved"));
        case Terminal::eWorldState:
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError, "The host's World State epoch is terminal"));
        case Terminal::eNone:
            break;
        }
        return {};
    }

    /** @brief Discard the staged outputs and their columns. Caller holds mutex. */
    void clearStaged()
    {
        staged.clear();
        stagedColumns.clear();
    }

    /** @brief Latch the terminal answer of a finished call, if it carries one. Caller holds mutex. */
    void latchTerminal(const protocol::IClientCall& call, const protocol::CallStatus& status)
    {
        if (terminal == Terminal::eNone)
        {
            terminal = terminalOf(call, status);
        }
        if (terminal != Terminal::eNone)
        {
            clearStaged();
            dispatched.reset();
        }
    }

    /** @brief The time a call reads at and a step write ends: the open activation's, or the initialization's. */
    interfaces::Timestamp activationTime() const
    {
        return activated ? current.load() : progression::g_kInitializationTimeNs;
    }

    /**
     * @brief Read attributes of explicit prims as the open activation's input, in one participant-route read.
     * @param[in] paths Prims to read, at least one.
     * @param[in] attributes Attribute names, at least one, none `usd-path`.
     * @param[out] response The service's answer.
     * @return The time of the input read, or the failure.
     */
    interfaces::Result<interfaces::Timestamp> readInput(const std::vector<std::string>& paths,
                                                        const std::vector<std::string>& attributes,
                                                        wire::ReadWorldStateResponse& response)
    {
        if (auto usable = checkOpen(); !usable)
        {
            return interfaces::Unexpected(std::move(usable.getError()));
        }
        if (paths.empty() || attributes.empty())
        {
            return interfaces::Unexpected(failure(
                interfaces::StatusCode::eInvalidArgument, "A remote read selects at least one prim and one attribute"));
        }
        for (const auto& attribute : attributes)
        {
            if (attribute.empty() || attribute == protocol::g_kPathAttribute)
            {
                return interfaces::Unexpected(
                    failure(interfaces::StatusCode::eInvalidArgument,
                            "A remote read selects attributes by name, not '" + attribute + "'"));
            }
        }
        auto request = readRequest(attributes, paths, 0);
        interfaces::Timestamp time = 0;
        {
            std::lock_guard<std::mutex> lock(mutex);
            time = activationTime();
        }
        request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(time);
        std::unique_ptr<protocol::IClientCall> answered;
        const auto status = call([&](protocol::IClientCall& client)
                                 { return config.connection->readWorldState(client, request, response); },
                                 {}, std::chrono::milliseconds(0), answered);
        if (!status.ok())
        {
            return interfaces::Unexpected(failed(answered.get(), status));
        }
        return time;
    }

    /** @brief Milliseconds one long poll may wait within a call's budget. */
    int64_t pollWait(const interfaces::details::ExecutionCallContext& context) const
    {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(context.deadline - std::chrono::steady_clock::now());
        return std::max<int64_t>(0, std::min(remaining, config.pollInterval).count());
    }

    /**
     * @brief Send a call until the service answers, resending it unchanged while the service cannot be reached.
     * @param[in] send Sends a prepared call on the connection and returns its status.
     * @param[in] metadata Request metadata besides the participant identity and the access token.
     * @param[in] wait How long the service may wait before it answers.
     * @param[out] answered Receives the last call sent, for its trailers.
     */
    template <class Send>
    protocol::CallStatus call(Send&& send,
                              const protocol::Metadata& metadata,
                              std::chrono::milliseconds wait,
                              std::unique_ptr<protocol::IClientCall>& answered)
    {
        const auto giveUp = std::chrono::steady_clock::now() + config.deadline;
        auto backoff = std::chrono::milliseconds(10);
        for (;;)
        {
            protocol::CallOptions options;
            options.deadline = std::chrono::system_clock::now() + wait + config.deadline;
            options.metadata.reserve(metadata.size() + 2);
            options.metadata.emplace_back(std::string(protocol::g_kParticipantIdMetadata), config.participantId);
            if (!config.accessToken.empty())
            {
                options.metadata.emplace_back(std::string(protocol::g_kAccessTokenMetadata), config.accessToken);
            }
            options.metadata.insert(options.metadata.end(), metadata.begin(), metadata.end());
            auto prepared = config.connection->prepareCall(std::move(options));
            {
                std::lock_guard<std::mutex> lock(callsMutex);
                if (closed.load())
                {
                    return protocol::CallStatus{ protocol::CallCode::eCancelled, "The endpoint is closed", {}, false };
                }
                calls.insert(prepared.get());
            }
            auto status = [&]
            {
                ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
                ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteExecutionEndpoint.rpc");
                return send(*prepared);
            }();
            {
                std::lock_guard<std::mutex> lock(callsMutex);
                calls.erase(prepared.get());
            }
            answered = std::move(prepared);
            if (status.ok() || !details::isTransient(*answered, status) || closed.load() ||
                std::chrono::steady_clock::now() + backoff >= giveUp)
            {
                return status;
            }
            std::this_thread::sleep_for(backoff);
            backoff = std::min(backoff * 2, std::chrono::milliseconds(500));
        }
    }

    /** @brief The failure of a call that did not succeed, or eUnavailable once the endpoint was closed. */
    interfaces::Status failed(const protocol::IClientCall* call, const protocol::CallStatus& status) const
    {
        if (closed.load())
        {
            return failure(interfaces::StatusCode::eUnavailable, "The endpoint is closed");
        }
        return call ? failureOf(*call, status) : protocol::fromCallStatus(status, std::nullopt);
    }

    wire::ReadWorldStateRequest readRequest(const std::vector<std::string>& select,
                                            const std::vector<std::string>& paths,
                                            int64_t maxWaitMs) const
    {
        wire::ReadWorldStateRequest request;
        request.set_simulation_id(config.simulationId);
        auto* read = request.mutable_read();
        for (const auto& name : select)
        {
            read->add_select(name);
        }
        if (!paths.empty())
        {
            // A path list always encodes.
            (void)protocol::encodeQuery(interfaces::Query(paths), *read->mutable_filter());
        }
        request.set_max_wait_ms(maxWaitMs);
        return request;
    }
};

RemoteExecutionEndpoint::RemoteExecutionEndpoint(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

RemoteExecutionEndpoint::~RemoteExecutionEndpoint()
{
    close();
}

interfaces::Result<std::shared_ptr<RemoteExecutionEndpoint>> RemoteExecutionEndpoint::connect(
    RemoteExecutionEndpointConfig config)
{
    if (config.participantId.empty() || config.participantId.size() > protocol::g_kMaximumParticipantIdBytes ||
        config.pollInterval.count() <= 0)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInvalidArgument,
                                              "The participant identifier must not be empty and must be at most " +
                                                  std::to_string(protocol::g_kMaximumParticipantIdBytes) +
                                                  " bytes, and the poll interval must be positive"));
    }
    if (auto invalid =
            details::checkClientConfig(config.connection, config.simulationId, config.accessToken, config.deadline))
    {
        return interfaces::Unexpected(std::move(*invalid));
    }
    auto impl = std::make_unique<Impl>();
    impl->ownPath = std::string(progression::g_kEndpointPrimPathPrefix) + config.participantId;
    impl->config = std::move(config);
    return std::shared_ptr<RemoteExecutionEndpoint>(new RemoteExecutionEndpoint(std::move(impl)));
}

interfaces::Result<bool> RemoteExecutionEndpoint::open(const interfaces::details::ExecutionCallContext& context)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return interfaces::Unexpected(std::move(usable.getError()));
    }
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        if (m_impl->binding)
        {
            return true;
        }
    }
    using progression::Attribute;
    const std::vector<std::string> select{ std::string(protocol::g_kPathAttribute),
                                           attributeName(Attribute::ePosition),
                                           attributeName(Attribute::eReactive),
                                           attributeName(Attribute::eLatencyMinNs),
                                           attributeName(Attribute::eLatencyMinDivisor),
                                           attributeName(Attribute::eInitOrdinal),
                                           attributeName(Attribute::eRateNumerator),
                                           attributeName(Attribute::eRateDenominator),
                                           attributeName(Attribute::eOutputRateNumerator),
                                           attributeName(Attribute::eOutputRateDenominator),
                                           attributeName(Attribute::eInputs) };
    const auto wait = m_impl->pollWait(context);
    const auto request = m_impl->readRequest(select, { m_impl->ownPath }, wait);
    wire::ReadWorldStateResponse response;
    std::unique_ptr<protocol::IClientCall> answered;
    const auto status = m_impl->call(
        [&](protocol::IClientCall& call) { return m_impl->config.connection->readWorldState(call, request, response); },
        { { std::string(protocol::g_kRunBarrierMetadata), "1" } }, std::chrono::milliseconds(wait), answered);
    if (!status.ok())
    {
        if (!m_impl->closed.load() && answered && status.code == protocol::CallCode::eDeadlineExceeded &&
            answered->getTrailer(protocol::g_kLongPollIdleMetadata))
        {
            return false;
        }
        // The barrier reads the run's mapping through the host's context, so its refusal names why, such as
        // run_retired, as the plain route's do.
        auto error = m_impl->failed(answered.get(), status);
        if (answered && !m_impl->closed.load())
        {
            protocol::restoreStatusDetails(*answered, error);
        }
        return interfaces::Unexpected(std::move(error));
    }
    const auto own = std::find_if(response.result_sets().begin(), response.result_sets().end(),
                                  [&](const wire::ResultSet& set)
                                  { return pathsOf(set) == interfaces::Values::StringList{ m_impl->ownPath }; });
    if (own == response.result_sets().end())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInternalError, "The service answered no binding for the participant"));
    }
    interfaces::details::EndpointBinding binding;
    binding.identity = m_impl->config.participantId;
    if (auto position = int64Of(*own, attributeName(Attribute::ePosition)))
    {
        binding.position = static_cast<uint32_t>(*position);
    }
    if (auto reactive = valuesOf(*own, attributeName(Attribute::eReactive)))
    {
        const auto* flag = std::get_if<array::Array>(&reactive->getStorage());
        binding.reactive = flag && flag->size() == 1 && flag->dtype() == array::Dtype::Bool() &&
                           *static_cast<const bool*>(flag->data());
    }
    // The latency travels as a pair; a missing value is an incomplete binding, never a default.
    const auto latency = int64Of(*own, attributeName(Attribute::eLatencyMinNs));
    const auto divisor = int64Of(*own, attributeName(Attribute::eLatencyMinDivisor));
    if (!latency || !divisor || *divisor < 1)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eInternalError,
                                              "The service answered no valid '__sp:latencyMinNs' and "
                                              "'__sp:latencyMinDivisor' for the participant"));
    }
    if (*latency % *divisor != 0)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::eNotSupported,
                                              "A latency that is not a whole number of nanoseconds is not supported"));
    }
    binding.latencyMin = interfaces::Duration(*latency / *divisor);
    binding.initializationOrdinal = int64Of(*own, attributeName(Attribute::eInitOrdinal));
    const auto numerator = int64Of(*own, attributeName(Attribute::eRateNumerator));
    const auto denominator = int64Of(*own, attributeName(Attribute::eRateDenominator));
    if (numerator && denominator && *numerator > 0 && *denominator > 0)
    {
        binding.rate = interfaces::RationalRate{ static_cast<uint64_t>(*numerator), static_cast<uint64_t>(*denominator) };
    }
    const auto outputNumerator = int64Of(*own, attributeName(Attribute::eOutputRateNumerator));
    const auto outputDenominator = int64Of(*own, attributeName(Attribute::eOutputRateDenominator));
    if (outputNumerator || outputDenominator)
    {
        if (outputNumerator.value_or(0) <= 0 || outputDenominator.value_or(0) <= 0)
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError, "Invalid output rate in host binding"));
        }
        binding.outputRate = interfaces::RationalRate{ static_cast<uint64_t>(*outputNumerator),
                                                       static_cast<uint64_t>(*outputDenominator) };
    }
    if (auto inputs = valuesOf(*own, attributeName(Attribute::eInputs)))
    {
        if (const auto* nested = std::get_if<interfaces::Values::NestedStringList>(&inputs->getStorage());
            nested && nested->size() == 1)
        {
            const std::string_view prefix = progression::g_kEndpointPrimPathPrefix;
            for (const auto& input : nested->front())
            {
                binding.producers.push_back(input.compare(0, prefix.size(), prefix) == 0 ? input.substr(prefix.size()) :
                                                                                           input);
            }
        }
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    m_impl->binding = std::move(binding);
    return true;
}

interfaces::Result<void> RemoteExecutionEndpoint::stageWrite(const interfaces::Query& paths,
                                                             std::string_view attribute,
                                                             const interfaces::Values& values,
                                                             std::optional<interfaces::Timestamp> time)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteExecutionEndpoint.stageWrite");

    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return usable;
    }
    if (auto valid = QueryAccess::validateStructure(paths); !valid)
    {
        return valid;
    }
    // A cached key column needs no copy of the paths.
    const auto* selected = QueryAccess::pathList(paths);
    if (!selected)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eNotSupported, "This operation requires an explicit path list"));
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (auto resolved = m_impl->checkResolved(); !resolved)
    {
        return resolved;
    }
    if (!m_impl->activationOpen || m_impl->skipOutput)
    {
        return interfaces::Unexpected(failure(
            interfaces::StatusCode::ePreconditionFailed, "Writes require an activation with a scheduled output"));
    }
    if (m_impl->dispatched)
    {
        return interfaces::Unexpected(failure(interfaces::StatusCode::ePreconditionFailed,
                                              "The outcome of the last step write is unknown; step again to resend it"));
    }
    // A query's paths never change, so its key column and first repeated path are derived once.
    auto encodedPaths = std::static_pointer_cast<const EncodedPaths>(QueryAccess::cache(paths, m_impl->keysOwner));
    if (!encodedPaths)
    {
        wire::Update keyed;
        if (auto encoded = keyUpdate(keyed, *selected); !encoded)
        {
            return encoded;
        }
        auto made = std::make_shared<EncodedPaths>();
        made->keys.Swap(keyed.mutable_keys()->mutable_values());
        made->repeated = firstRepeated(*selected);
        QueryAccess::cache(paths, m_impl->keysOwner, made);
        encodedPaths = std::move(made);
    }
    // A column written twice in one activation is refused, as in process: a repeat within the list first, then one
    // of an earlier write. The host checks the step write again.
    if (encodedPaths->repeated)
    {
        const auto& path = *encodedPaths->repeated;
        return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                                          "Repeated write to '" + path + "'",
                                                          { { "path", path }, { "attribute", std::string(attribute) } } });
    }
    const auto at = time.value_or(m_impl->activationTime());
    auto& earlier = m_impl->stagedColumns[std::string(attribute)];
    if (const auto* path = earlier.queries.empty() ? nullptr : earlier.firstOverlap(*selected))
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eWriteConflict,
                                "Repeated or non-monotonic write at '" + *path + "'",
                                { { "path", *path }, { "attribute", std::string(attribute) }, { "timestamp", at } } });
    }
    // Encoding now copies the values, so later changes by the caller cannot alter them.
    wire::Update update;
    update.mutable_keys()->mutable_attribute()->set_attribute_name(std::string(protocol::g_kPathAttribute));
    *update.mutable_keys()->mutable_values() = encodedPaths->keys;
    update.set_simulation_time_ns(at);
    auto* column = update.add_values();
    column->mutable_attribute()->set_attribute_name(std::string(attribute));
    // Encoded as direct writes encode them, but untyped values of rank three are refused, as a name could fail the run.
    if (auto encoded = details::encodeWrittenValues(values, *column->mutable_values(), true); !encoded)
    {
        return encoded;
    }
    earlier.queries.push_back(paths);
    m_impl->staged.push_back(std::move(update));
    return {};
}

interfaces::Result<void> RemoteExecutionEndpoint::stageStructure(const std::vector<std::string>& /*paths*/,
                                                                 const std::string& /*source*/)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return usable;
    }
    return interfaces::Unexpected(
        failure(interfaces::StatusCode::eNotSupported, "The participant route carries no prim edits"));
}

interfaces::Result<void> RemoteExecutionEndpoint::write(const interfaces::details::StepWrite& step,
                                                        const interfaces::details::ExecutionCallContext& /*context*/)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return usable;
    }
    wire::WriteWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    uint32_t attempt = 0;
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        if (auto resolved = m_impl->checkResolved(); !resolved)
        {
            return resolved;
        }
        // A step write after an accepted one, or after one whose outcome is unknown, is that one again: a payload of
        // its own would be lost, so it is refused, as an execution refuses a second step write.
        if ((m_impl->accepted || m_impl->dispatched) && !step.payload.empty())
        {
            return interfaces::Unexpected(failure(
                interfaces::StatusCode::ePreconditionFailed, "The previous step write still waits for its activation"));
        }
        // After an accepted one, as when the wait for its activation failed, it was already sent.
        if (m_impl->accepted)
        {
            return {};
        }
        if (m_impl->skipOutput && !step.payload.empty())
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::ePreconditionFailed, "This activation has no scheduled output"));
        }
        const auto time = m_impl->activationTime();
        // A step write whose outcome is unknown is sent again unchanged, which the service answers once.
        if (m_impl->dispatched)
        {
            request = m_impl->dispatched->first;
            attempt = m_impl->dispatched->second;
        }
        else
        {
            // The payload is encoded first, so a column that fails to encode leaves the staged outputs in place.
            std::vector<wire::Update> payload(step.payload.size());
            for (size_t index = 0; index < step.payload.size(); ++index)
            {
                const auto& column = step.payload[index];
                auto& update = payload[index];
                if (auto keyed = keyUpdate(update, column.paths); !keyed)
                {
                    return keyed;
                }
                update.set_simulation_time_ns(column.time.value_or(time));
                auto* value = update.add_values();
                value->mutable_attribute()->set_attribute_name(column.attribute);
                if (auto encoded = details::encodeWrittenValues(column.values, *value->mutable_values(), true); !encoded)
                {
                    return encoded;
                }
            }
            // The last update ends the activation: keyed by the participant's own prim, at the activation's time.
            wire::Update ending;
            if (auto keyed = keyUpdate(ending, { m_impl->ownPath }); !keyed)
            {
                return keyed;
            }
            ending.set_simulation_time_ns(time);
            auto* deadline = ending.add_values();
            deadline->mutable_attribute()->set_attribute_name(attributeName(progression::Attribute::eDeadlineNs));
            (void)protocol::encodeValues(interfaces::Values(array::Array(std::vector<int64_t>{
                                             step.deadline.value_or(progression::g_kNoDeadlineNs) })),
                                         *deadline->mutable_values());
            if (step.latencyMin)
            {
                auto* latency = ending.add_values();
                latency->mutable_attribute()->set_attribute_name(attributeName(progression::Attribute::eLatencyMinNs));
                (void)protocol::encodeValues(
                    interfaces::Values(array::Array(std::vector<int64_t>{ step.latencyMin->count() })),
                    *latency->mutable_values());
                // The latency is a whole number of nanoseconds, so its divisor is 1.
                auto* divisor = ending.add_values();
                divisor->mutable_attribute()->set_attribute_name(
                    attributeName(progression::Attribute::eLatencyMinDivisor));
                (void)protocol::encodeValues(
                    interfaces::Values(array::Array(std::vector<int64_t>{ 1 })), *divisor->mutable_values());
            }
            // The staged outputs move into the request: from here on the request, or its resend, carries them.
            for (auto& update : m_impl->staged)
            {
                request.add_write()->mutable_update()->Swap(&update);
            }
            m_impl->clearStaged();
            for (auto& update : payload)
            {
                request.add_write()->mutable_update()->Swap(&update);
            }
            request.add_write()->mutable_update()->Swap(&ending);
            attempt = ++m_impl->attempts;
        }
    }
    // Resends of this attempt, while the service cannot be reached, are answered once.
    wire::WriteWorldStateResponse response;
    std::unique_ptr<protocol::IClientCall> answered;
    const auto status = m_impl->call([&](protocol::IClientCall& call)
                                     { return m_impl->config.connection->writeWorldState(call, request, response); },
                                     { { std::string(protocol::g_kStepAttemptMetadata), std::to_string(attempt) } },
                                     std::chrono::milliseconds(0), answered);
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (status.ok())
    {
        m_impl->clearStaged();
        m_impl->dispatched.reset();
        m_impl->activationOpen = false;
        m_impl->accepted = true;
        return {};
    }
    if (answered && terminalOf(*answered, status) != Terminal::eNone)
    {
        // The host could not tell whether it applied the step write, or its epoch is terminal, so no attempt may
        // follow it.
        m_impl->latchTerminal(*answered, status);
    }
    else if (!m_impl->closed.load() && answered && details::isOutcomeUnknown(*answered, status))
    {
        // The service may have applied it; the next write() resends it unchanged.
        m_impl->dispatched.emplace(std::move(request), attempt);
    }
    else
    {
        // A rejected step write keeps the activation open but discards its outputs, as the service applied none of
        // them; a corrected attempt stages them again.
        m_impl->clearStaged();
        m_impl->dispatched.reset();
    }
    return interfaces::Unexpected(m_impl->failed(answered.get(), status));
}

interfaces::Result<ActivationReply> RemoteExecutionEndpoint::waitForActivation(
    const interfaces::details::ExecutionCallContext& context)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return interfaces::Unexpected(std::move(usable.getError()));
    }
    const auto wait = m_impl->pollWait(context);
    const auto request = m_impl->readRequest({}, {}, wait);
    protocol::Metadata metadata{ { std::string(protocol::g_kActivationReadMetadata), "1" } };
    {
        // A terminal view names its terminal answer, so the host answers the run's end or that answer at once.
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        if (m_impl->terminal != Terminal::eNone)
        {
            metadata.emplace_back(
                std::string(protocol::g_kViewTerminalMetadata),
                std::string(m_impl->terminal == Terminal::eUnresolved ? protocol::g_kWriteOutcomeUnresolved :
                                                                        protocol::g_kWriteOutcomeTerminal));
        }
    }
    wire::ReadWorldStateResponse response;
    std::unique_ptr<protocol::IClientCall> answered;
    const auto status = m_impl->call([&](protocol::IClientCall& call)
                                     { return m_impl->config.connection->readWorldState(call, request, response); },
                                     metadata, std::chrono::milliseconds(wait), answered);
    if (!status.ok())
    {
        if (answered && terminalOf(*answered, status) != Terminal::eNone)
        {
            // The host's terminal answer can first arrive on an activation read.
            std::lock_guard<std::mutex> lock(m_impl->mutex);
            m_impl->latchTerminal(*answered, status);
        }
        if (!m_impl->closed.load() && answered && status.code == protocol::CallCode::eDeadlineExceeded &&
            answered->getTrailer(protocol::g_kLongPollIdleMetadata))
        {
            return ActivationReply{ ActivationOutcome::eNotReady, m_impl->current.load(), 0 };
        }
        return interfaces::Unexpected(m_impl->failed(answered.get(), status));
    }
    if (answered->getTrailer(protocol::g_kRunStateMetadata) == "stopped")
    {
        return ActivationReply{ ActivationOutcome::eStopped, m_impl->current.load(), 0 };
    }
    const auto text = answered->getTrailer(protocol::g_kActivationTimeMetadata);
    const auto noTime = [&]
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInternalError, "The service answered an activation without its time"));
    };
    if (!text)
    {
        return noTime();
    }
    interfaces::Timestamp time = 0;
    const auto* end = text->data() + text->size();
    if (const auto parsed = std::from_chars(text->data(), end, time); parsed.ec != std::errc{} || parsed.ptr != end)
    {
        return noTime();
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (!m_impl->activationOpen || !m_impl->activated || m_impl->current.load() != time)
    {
        // A new activation: the last step write was applied.
        m_impl->attempts = 0;
        m_impl->dispatched.reset();
        m_impl->clearStaged();
        m_impl->accepted = false;
    }
    m_impl->skipOutput = answered->getTrailer(protocol::g_kSkipOutputMetadata) == "1";
    m_impl->current = time;
    m_impl->activated = true;
    m_impl->activationOpen = true;
    return ActivationReply{ ActivationOutcome::eActivation, time, 0 };
}

interfaces::Result<interfaces::Values> RemoteExecutionEndpoint::read(const interfaces::Query& paths,
                                                                     std::string_view attribute,
                                                                     std::optional<interfaces::Timestamp> time)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return interfaces::Unexpected(std::move(usable.getError()));
    }
    if (time || attribute == protocol::g_kPathAttribute)
    {
        return interfaces::Unexpected(failure(
            interfaces::StatusCode::eNotSupported, "A remote participant reads attributes of its activation's input"));
    }
    auto selected = QueryAccess::requirePathList(paths);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    if (selected.getValue().empty())
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::eInvalidArgument, "A remote read selects at least one prim"));
    }
    auto read = readAttributes(selected.getValue(), { std::string(attribute) });
    if (!read)
    {
        return interfaces::Unexpected(std::move(read.getError()));
    }
    return std::move(read.getValue().front());
}

interfaces::Result<std::vector<interfaces::Values>> RemoteExecutionEndpoint::readAttributes(
    const std::vector<std::string>& paths, const std::vector<std::string>& attributes)
{
    auto answered = readAttributesPresent(paths, attributes);
    if (!answered)
    {
        return interfaces::Unexpected(std::move(answered.getError()));
    }
    std::vector<interfaces::Values> read;
    read.reserve(attributes.size());
    for (size_t index = 0; index < attributes.size(); ++index)
    {
        auto& answer = answered.getValue()[index];
        if (!answer.absent.empty())
        {
            const auto& missing = answer.absent.front();
            return interfaces::Unexpected(interfaces::details::makeAbsent(
                missing, interfaces::details::Absence::eAttribute,
                "A selected prim has no attribute '" + attributes[index] + "': '" + missing + "'"));
        }
        read.push_back(std::move(answer.values));
    }
    return read;
}

interfaces::Result<interfaces::AttributeTable> RemoteExecutionEndpoint::readAttributes(
    const interfaces::Query& paths, const std::vector<std::string>& attributes, std::optional<interfaces::Timestamp> time)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return interfaces::Unexpected(std::move(usable.getError()));
    }
    if (time)
    {
        return interfaces::Unexpected(failure(
            interfaces::StatusCode::eNotSupported, "A remote participant reads attributes of its activation's input"));
    }
    auto selected = QueryAccess::requirePathList(paths);
    if (!selected)
    {
        return interfaces::Unexpected(std::move(selected.getError()));
    }
    std::set<std::string_view> uniquePaths;
    for (const auto& path : selected.getValue())
    {
        if (!uniquePaths.insert(path).second)
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInvalidArgument, "A read names prim '" + path + "' more than once"));
        }
    }
    std::set<std::string> unique;
    for (const auto& attribute : attributes)
    {
        if (!unique.insert(attribute).second)
        {
            return interfaces::Unexpected(failure(
                interfaces::StatusCode::eInvalidArgument, "A read names attribute '" + attribute + "' more than once"));
        }
    }
    interfaces::AttributeTable table;
    table.paths = selected.getValue();
    {
        std::lock_guard<std::mutex> lock(m_impl->mutex);
        table.time = m_impl->activationTime();
    }
    table.columns.reserve(attributes.size());
    for (const auto& attribute : attributes)
    {
        table.columns.push_back(interfaces::AttributeColumn{
            attribute, std::vector<std::optional<common::array::Array>>(table.paths.size()), std::nullopt });
    }
    if (table.paths.empty() || attributes.empty())
    {
        return table;
    }
    wire::ReadWorldStateResponse response;
    auto read = m_impl->readInput(table.paths, attributes, response);
    if (!read)
    {
        return interfaces::Unexpected(std::move(read.getError()));
    }
    // The table's time is the one the read asked for, not a second reading of the activation.
    table.time = read.getValue();
    // The service answers each attribute in sets of the prims that hold it, one set per value type, each with its
    // prims' paths. Place every set's rows by path; prims in no set have no row.
    std::map<std::string_view, size_t> rowOf;
    for (size_t row = 0; row < table.paths.size(); ++row)
    {
        rowOf.emplace(table.paths[row], row);
    }
    std::map<std::string_view, size_t> columnOf;
    for (size_t index = 0; index < attributes.size(); ++index)
    {
        columnOf.emplace(attributes[index], index);
    }
    std::vector<bool> typed(attributes.size(), false); // whether a set gave the column its type yet
    for (const auto& set : response.result_sets())
    {
        const auto present = pathsOf(set);
        for (int index = 0; index < set.attributes_size() && index < set.columns_size(); ++index)
        {
            const auto found = columnOf.find(set.attributes(index));
            if (found == columnOf.end())
            {
                continue; // the path column
            }
            auto decoded = protocol::decodeRows(set.columns(index));
            if (!decoded)
            {
                return interfaces::Unexpected(std::move(decoded.getError()));
            }
            if (decoded.getValue().size() != present.size())
            {
                return interfaces::Unexpected(failure(interfaces::StatusCode::eInternalError,
                                                      "The service answered '" + set.attributes(index) + "' with " +
                                                          std::to_string(decoded.getValue().size()) + " rows for " +
                                                          std::to_string(present.size()) + " prims"));
            }
            auto& column = table.columns[found->second];
            // A declared type is shared only when every set of the attribute declares it.
            const std::optional<std::string> declared = set.columns(index).has_type_name() ?
                                                            std::optional<std::string>(set.columns(index).type_name()) :
                                                            std::nullopt;
            if (!typed[found->second])
            {
                column.typeName = declared;
                typed[found->second] = true;
            }
            else if (column.typeName != declared)
            {
                column.typeName.reset();
            }
            for (size_t row = 0; row < present.size(); ++row)
            {
                const auto prim = rowOf.find(present[row]);
                if (prim == rowOf.end() || column.rows[prim->second])
                {
                    return interfaces::Unexpected(failure(
                        interfaces::StatusCode::eInternalError,
                        "The service answered '" + set.attributes(index) + "' for prims other than those read"));
                }
                column.rows[prim->second] = std::move(decoded.getValue()[row]);
            }
        }
    }
    return table;
}

interfaces::Result<std::vector<PresentValues>> RemoteExecutionEndpoint::readAttributesPresent(
    const std::vector<std::string>& paths, const std::vector<std::string>& attributes)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.remote");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "RemoteExecutionEndpoint.readAttributesPresent");

    wire::ReadWorldStateResponse response;
    if (auto read = m_impl->readInput(paths, attributes, response); !read)
    {
        return interfaces::Unexpected(std::move(read.getError()));
    }

    // The service answers each attribute in its own sets, one per value type, of the prims that hold it, in the order
    // read. Locate each attribute's column and its set's path column by name; decode each once.
    struct Located
    {
        const wire::ResultSet* set = nullptr;
        const wire::ValueColumn* column = nullptr;
        bool ambiguous = false;
    };
    std::map<std::string, Located> located;
    for (const auto& attribute : attributes)
    {
        located.emplace(attribute, Located{});
    }
    for (const auto& set : response.result_sets())
    {
        for (int column = 0; column < set.attributes_size() && column < set.columns_size(); ++column)
        {
            const auto found = located.find(set.attributes(column));
            if (found == located.end())
            {
                continue;
            }
            found->second.ambiguous = found->second.set != nullptr;
            found->second.set = &set;
            found->second.column = &set.columns(column);
        }
    }
    std::map<const wire::ResultSet*, interfaces::Values::StringList> pathsBySet;
    std::map<std::string, PresentValues> byAttribute;
    for (const auto& attribute : attributes)
    {
        if (byAttribute.count(attribute) != 0)
        {
            continue;
        }
        const auto& where = located.at(attribute);
        if (where.ambiguous)
        {
            auto status = failure(interfaces::StatusCode::eInvalidArgument,
                                  "Prims hold '" + attribute + "' with different types; read them separately");
            status.details.insert_or_assign(std::string(g_kMixedTypesDetail), attribute);
            return interfaces::Unexpected(std::move(status));
        }
        PresentValues answer;
        if (!where.set)
        {
            answer.absent = paths;
            byAttribute.emplace(attribute, std::move(answer));
            continue;
        }
        auto known = pathsBySet.find(where.set);
        if (known == pathsBySet.end())
        {
            known = pathsBySet.emplace(where.set, pathsOf(*where.set)).first;
        }
        const auto& present = known->second;
        // The holders are the prims read, in order, without those that lack the attribute.
        size_t next = 0;
        for (const auto& path : paths)
        {
            if (next < present.size() && present[next] == path)
            {
                ++next;
            }
            else
            {
                answer.absent.push_back(path);
            }
        }
        if (next != present.size())
        {
            return interfaces::Unexpected(
                failure(interfaces::StatusCode::eInternalError,
                        "The service answered '" + attribute + "' for prims other than those read"));
        }
        if (present.empty())
        {
            byAttribute.emplace(attribute, std::move(answer));
            continue;
        }
        answer.paths = present;
        auto values = protocol::decodeValues(*where.column);
        if (!values)
        {
            return interfaces::Unexpected(failure(
                interfaces::StatusCode::eInternalError, "The service answered no values for '" + attribute + "'"));
        }
        answer.values = std::move(values.getValue());
        byAttribute.emplace(attribute, std::move(answer));
    }
    std::vector<PresentValues> read;
    read.reserve(attributes.size());
    for (auto next = attributes.begin(); next != attributes.end(); ++next)
    {
        auto& answer = byAttribute.at(*next);
        // A repeated name copies its answer until the last use.
        const bool repeated = std::find(std::next(next), attributes.end(), *next) != attributes.end();
        read.push_back(repeated ? answer : std::move(answer));
    }
    return read;
}

interfaces::Timestamp RemoteExecutionEndpoint::getCurrentTime() const
{
    return m_impl->current.load();
}

std::optional<interfaces::Timestamp> RemoteExecutionEndpoint::getOutputTime() const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    return !m_impl->activated || m_impl->skipOutput ? std::nullopt : std::optional{ m_impl->current.load() };
}

interfaces::Result<interfaces::details::EndpointBinding> RemoteExecutionEndpoint::getBinding() const
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return interfaces::Unexpected(std::move(usable.getError()));
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (!m_impl->binding)
    {
        return interfaces::Unexpected(
            failure(interfaces::StatusCode::ePreconditionFailed, "The binding is known once the endpoint is open"));
    }
    return *m_impl->binding;
}

uint64_t RemoteExecutionEndpoint::getEpoch() const
{
    return 0;
}

interfaces::Result<void> RemoteExecutionEndpoint::participantFailed(std::string_view message)
{
    if (auto usable = m_impl->checkOpen(); !usable)
    {
        return usable;
    }
    wire::WriteWorldStateRequest request;
    request.set_simulation_id(m_impl->config.simulationId);
    wire::WriteWorldStateResponse response;
    std::unique_ptr<protocol::IClientCall> answered;
    const auto status = m_impl->call([&](protocol::IClientCall& call)
                                     { return m_impl->config.connection->writeWorldState(call, request, response); },
                                     { { std::string(protocol::g_kParticipantFailureMetadata), std::string(message) } },
                                     std::chrono::milliseconds(0), answered);
    if (!status.ok())
    {
        return interfaces::Unexpected(m_impl->failed(answered.get(), status));
    }
    return {};
}

void RemoteExecutionEndpoint::close() noexcept
{
    std::lock_guard<std::mutex> lock(m_impl->callsMutex);
    if (m_impl->closed.exchange(true))
    {
        return;
    }
    for (auto* call : m_impl->calls)
    {
        call->cancel();
    }
}

} // namespace remote
} // namespace context
} // namespace isaacsim
