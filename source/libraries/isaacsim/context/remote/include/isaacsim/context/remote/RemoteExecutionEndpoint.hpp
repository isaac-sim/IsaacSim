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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/context/remote/Export.h>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

/**
 * @brief Settings of a RemoteExecutionEndpoint.
 */
struct RemoteExecutionEndpointConfig
{
    /**
     * @brief Connection to the World State service that hosts the simulation, such as an
     * isaacsim::transport::grpc::GrpcConnection. Must not be null, and must carry every capability the protocol needs.
     * @details Endpoints and other clients may share one connection; the endpoint keeps it while it lives.
     */
    std::shared_ptr<protocol::ovsim::IWorldStateConnection> connection;

    /**
     * @brief Identifier of the simulation.
     */
    std::string simulationId;

    /**
     * @brief Identity of the participant, as the host attached it; at most 1024 bytes.
     */
    std::string participantId;

    /**
     * @brief Access token sent with every request, exactly 32 bytes, or empty to send none.
     */
    std::string accessToken;

    /**
     * @brief Longest a call that does not wait for the run may take, including retries while the service cannot be
     * reached, before it fails. Must be positive.
     */
    std::chrono::milliseconds deadline{ 10000 };

    /**
     * @brief Longest one request waits on the service for the run, after which the client asks again; a call's own
     * budget still bounds the whole wait. Must be positive.
     */
    std::chrono::milliseconds pollInterval{ 1000 };
};

/**
 * @brief Status detail naming the attribute that a read of RemoteExecutionEndpoint found held with different types
 * by the prims it read, as the service answered each type in a set of its own.
 */
constexpr std::string_view g_kMixedTypesDetail = "mixed_types";

/**
 * @brief One attribute's values, as RemoteExecutionEndpoint::readAttributesPresent() answers them: the read prims that
 * hold it, and those that do not.
 */
struct PresentValues
{
    /** @brief The read prims that hold the attribute, in the order read, a repeated prim repeated. */
    std::vector<std::string> paths;
    /** @brief Values, one row per entry of @ref paths; an empty text list when no prim holds the attribute. */
    common::interfaces::Values values{ common::interfaces::Values::StringList{} };
    /** @brief The read prims without the attribute, missing prims included, in the order read. */
    std::vector<std::string> absent;
};

/**
 * @class RemoteExecutionEndpoint
 * @brief The execution endpoint of a participant whose simulation runs in another process, reached over the
 * progression protocol's participant route of a World State service, such as a SimulationServer with
 * SimulationServerConfig::bindParticipant set.
 * @details The host decides the participant's binding, which open() receives: its position, activation mode,
 * producers, rate, latency and initialization ordinal. The binding must carry `__sp:latencyMinNs` and
 * `__sp:latencyMinDivisor`; open() fails with StatusCode::eInternalError when either is missing or the divisor is below
 * 1, and with StatusCode::eNotSupported for a latency that is not a whole number of nanoseconds. A step write that
 * carries a latency also carries the divisor 1. A participant with an initialization ordinal waits for its
 * initialization activation, at -1, before its first step write, which ends it. Staging a column, a path and
 * attribute, already staged in the open activation, or repeated in one path list, fails with
 * StatusCode::eWriteConflict and stages nothing; the conflict's `timestamp` detail is the participant's time. Staged
 * outputs travel with the step write that ends their activation, which the host applies whole or not at all, so the
 * host checks them otherwise only then: a rejected step write keeps the activation open but discards its outputs, and
 * the next step write sends what is staged again. A step write the service may or may not have applied, because it
 * could not be reached, is sent again unchanged by the next write(), with the same attempt number, which the service
 * answers once; until then staging fails with StatusCode::ePreconditionFailed. A step write after an accepted one,
 * before its activation opens, as when the wait for that activation failed, succeeds without sending anything, so the
 * participant waits again. Either way the step write is the earlier one, so a StepWrite::payload of its own fails with
 * StatusCode::ePreconditionFailed. A step write the host itself could not tell the outcome of is unresolved: it fails
 * with StatusCode::eAmbiguousWrite, and so do later step writes and staging, as the host fails the participant; waits
 * and reads still reach the host, which answers the run's failure once it takes up the participant's. Calls are resent
 * while the service cannot be reached or is busy, up to RemoteExecutionEndpointConfig::deadline, then fail with
 * StatusCode::eUnavailable, or StatusCode::eTimeout once the deadline passes; a failure the service reports is returned
 * at once. Reads read the open activation's input, or the initialization's before the first activation; reads at
 * another time, reads of `usd-path` and prim edits are not supported. readAttributes() reads explicit prims, each once,
 * not filters: a filter fails with StatusCode::eNotSupported, as in read(), a repeated prim with
 * StatusCode::eInvalidArgument, and a time with StatusCode::eNotSupported. Calls refused because the run ended fail
 * with StatusCode::eStopped, or with the run's failure carrying g_kRunFailedDetail. An open() whose run barrier an
 * Isaac Sim host refuses at its check of the run it served, because that run retired, as when its context left the
 * run's stage, fails with StatusCode::ePreconditionFailed and the `run_retired` status detail. A barrier refused before
 * that check carries no `run_retired`: a binding the host refuses fails as the host's binder answers it, such as
 * StatusCode::ePreconditionFailed once the host's simulation has ended, as after its close(), and a run that ended
 * fails as above. getEpoch() is always zero, as the participant route does not report timeline moves. After close(),
 * waiting calls end and later calls fail with StatusCode::eUnavailable. Methods may be called from any thread, but one
 * participant steps from one thread at a time.
 *
 * Staged outputs, and those of a step write's payload, are encoded alike, as RemoteSimulationData::write() sends
 * values, except that untyped values of rank three or more fail with StatusCode::eInvalidArgument: a name for them
 * could differ from the stored type, which the host would refuse at the step write. Flatten each prim's values to (N, L
 * * k).
 */
class ISAACSIM_CONTEXT_REMOTE_API RemoteExecutionEndpoint final : public common::interfaces::details::IExecutionEndpoint
{
public:
    /**
     * @brief Create the endpoint of a participant of a remote simulation, over the connection of its settings.
     * @details Nothing is sent before the first request, so a service that is not running yet is not an error here.
     * @param[in] config Endpoint settings.
     * @return The endpoint; StatusCode::eInvalidArgument for a null connection, an empty simulation or participant
     * identifier, a participant identifier longer than 1024 bytes, an access token that is not 32 bytes, or a
     * deadline or poll interval that is not positive; or StatusCode::eNotSupported for a connection that lacks a
     * capability the protocol needs.
     */
    static common::interfaces::Result<std::shared_ptr<RemoteExecutionEndpoint>> connect(RemoteExecutionEndpointConfig config);

    /** @brief Close the endpoint; the connection stays open while others share it. */
    ~RemoteExecutionEndpoint() override;

    RemoteExecutionEndpoint(const RemoteExecutionEndpoint&) = delete;
    RemoteExecutionEndpoint& operator=(const RemoteExecutionEndpoint&) = delete;

    /// @cond INTERNAL
    // Documented on IExecutionEndpoint and in the class description.
    common::interfaces::Result<bool> open(const common::interfaces::details::ExecutionCallContext& context) override;
    common::interfaces::Result<void> stageWrite(const common::interfaces::Query& paths,
                                                std::string_view attribute,
                                                const common::interfaces::Values& values,
                                                std::optional<common::interfaces::Timestamp> time) override;
    common::interfaces::Result<void> stageStructure(const std::vector<std::string>& paths,
                                                    const std::string& source) override;
    common::interfaces::Result<void> write(const common::interfaces::details::StepWrite& step,
                                           const common::interfaces::details::ExecutionCallContext& context) override;
    common::interfaces::Result<common::interfaces::details::ActivationReply> waitForActivation(
        const common::interfaces::details::ExecutionCallContext& context) override;
    common::interfaces::Result<common::interfaces::Values> read(const common::interfaces::Query& paths,
                                                                std::string_view attribute,
                                                                std::optional<common::interfaces::Timestamp> time) override;
    common::interfaces::Result<common::interfaces::AttributeTable> readAttributes(
        const common::interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<common::interfaces::Timestamp> time) override;
    common::interfaces::Timestamp getCurrentTime() const override;

    /** @copydoc common::interfaces::details::IExecutionEndpoint::getOutputTime */
    std::optional<common::interfaces::Timestamp> getOutputTime() const override;
    common::interfaces::Result<common::interfaces::details::EndpointBinding> getBinding() const override;
    uint64_t getEpoch() const override;
    common::interfaces::Result<void> participantFailed(std::string_view message) override;
    void close() noexcept override;
    /// @endcond

    /**
     * @brief Read several attributes of explicit prims as the open activation's input, in one participant-route read.
     * @details As read() for each attribute, which the participant route answers together: rows follow @p paths, one
     * Values per attribute in @p attributes order. A prim without one of the attributes fails the read as absent, with
     * StatusCode::eInvalidArgument and the absence detail naming the prim; prims holding an attribute with different
     * types fail it with StatusCode::eInvalidArgument. On OVStage, a read that selects prims storing the attribute
     * together with prims that show an unauthored schema fallback of another type can return the fallback's bytes read
     * as the stored type, or read that prim as if it had no value. Read such prims separately.
     * @param[in] paths Prims to read, at least one.
     * @param[in] attributes Attribute names, at least one, none `usd-path`.
     * @return The values, or the failure.
     */
    common::interfaces::Result<std::vector<common::interfaces::Values>> readAttributes(
        const std::vector<std::string>& paths, const std::vector<std::string>& attributes);

    /**
     * @brief Read several attributes of explicit prims as the open activation's input, in one participant-route read,
     * keeping the rows of the prims that hold each attribute.
     * @details As readAttributes(), except that prims without an attribute, or that do not exist, do not fail the
     * read: each attribute's answer names the prims that hold it, with their rows, and those that do not. Above 1024
     * prims, the most the service reads one at a time, it finds the prims that lack an attribute only when its
     * simulation can list the prims that hold it; otherwise such prims fail the read with
     * StatusCode::eInvalidArgument, without the absence detail. That listing reflects the simulation's latest
     * content, not the read's time, so a prim that gains the attribute after that time can fail the read as absent.
     * Prims holding
     * an attribute with different types still fail the read with StatusCode::eInvalidArgument: with the detail
     * g_kMixedTypesDetail naming the attribute when the service answers each type apart, or with the service's own
     * failure when it refuses the read. On OVStage, a read that selects prims storing the attribute together with prims
     * that show an unauthored schema fallback of another type can return the fallback's bytes read as the stored type,
     * or read that prim as if it had no value. Read such prims separately.
     * @param[in] paths Prims to read, at least one.
     * @param[in] attributes Attribute names, at least one, none `usd-path`.
     * @return One answer per attribute in @p attributes order, or the failure.
     */
    common::interfaces::Result<std::vector<PresentValues>> readAttributesPresent(
        const std::vector<std::string>& paths, const std::vector<std::string>& attributes);

private:
    struct Impl;

    explicit RemoteExecutionEndpoint(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> m_impl;
};

} // namespace remote
} // namespace context
} // namespace isaacsim
