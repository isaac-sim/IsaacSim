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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>

#include <atomic>
#include <chrono>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @class ParticipantRouter
 * @brief Serves the progression protocol's participant route: the endpoint calls of participants that run in other
 * processes, carried on ReadWorldState and WriteWorldState requests that name a participant.
 * @details Request metadata selects the call:
 *
 * - A read with g_kRunBarrierMetadata opens the endpoint, and once the run has a time-to-ordinal mapping answers the
 *   participant's binding: `__sp:timeZeroOrdinal` and `__sp:roleCount` on `/__sp`, and `__sp:position`,
 *   `__sp:reactive`, `__sp:latencyMinNs`, `__sp:latencyMinDivisor` (always 1), `__sp:initOrdinal`,
 *   `__sp:rateNumerator`, `__sp:rateDenominator`, `__sp:outputRateNumerator`, `__sp:outputRateDenominator` and
 *   `__sp:inputs` on `/__sp/<participant>`, as selected and as the binding has them. The trailing-output attribute
 *   is never served.
 * - A read with g_kActivationReadMetadata waits for the requested activation and answers the selected values as its
 *   input, with its time in g_kActivationTimeMetadata and g_kSkipOutputMetadata set to 1 when it skips output. A
 *   stopped run answers an empty response with `stopped` in g_kRunStateMetadata.
 * - Another read reads the selected values of a path list at -1 during the participant's initialization, before its
 *   first activation, and at the open activation's time after, in nanoseconds on the participant's timeline.
 * - A write with g_kParticipantFailureMetadata and no operations reports a permanent failure.
 * - Another write is a step write: payload updates, then a last update keyed by `/__sp/<participant>` at the time of
 *   the activation it ends, carrying `__sp:deadlineNs` and optionally `__sp:latencyMinNs` with an optional
 *   `__sp:latencyMinDivisor` of at least 1; a latency that is not a whole number of nanoseconds is refused with
 *   StatusCode::eNotSupported. An identical resend of the
 *   last accepted attempt, named by that time and the g_kStepAttemptMetadata number, is answered without applying it.
 *   A step write whose outcome the endpoint cannot tell, because it threw or answered StatusCode::eAmbiguousWrite, is
 *   unresolved: the router reports the participant's failure to the endpoint, and answers it and every later step
 *   write of the participant UNKNOWN with `unresolved` in g_kWriteOutcomeMetadata, so it is never applied twice.
 *
 * - An activation read with g_kViewTerminalMetadata, from a view that latched a terminal answer, never waits: it
 *   answers the run's end once the run ended, and the named terminal answer otherwise.
 * - A write with g_kAdvanceOutputTimeMetadata and no operations advances the participant's output time: a no-op at or
 *   below the open activation's time, and StatusCode::eNotSupported above it, as participants have no output latency.
 *
 * A bind that fails with StatusCode::eInvalidArgument is the endpoint's configuration error: FAILED_PRECONDITION with
 * g_kEndpointErrorInvalidConfiguration in g_kEndpointErrorMetadata. The host fails the run when its store fails, so
 * the router answers the run's end where a reference router answers g_kWriteOutcomeTerminal.
 *
 * A wait that ends within its budget answers DEADLINE_EXCEEDED with g_kLongPollIdleMetadata, and one that reaches
 * the call's deadline first answers DEADLINE_EXCEEDED without it. A call refused because the run stopped answers
 * FAILED_PRECONDITION with `stopped` in g_kRunStateMetadata, and one refused because it failed answers
 * FAILED_PRECONDITION with `failed` and the failure message in g_kSimulationFailureMetadata.
 *
 * Input reads answer, per selected attribute, one result set for each value type of the selected prims that have it.
 *
 * Step writes of one participant are served one at a time. A step write names the time of the activation it ends:
 * the open activation's, or -1 for the initialization before the first; another time is stale and answers
 * FAILED_PRECONDITION with nothing applied. Reads at -1 and
 * output with the initialization's step write need an initialization activation, which a participant whose binding
 * has EndpointBinding::initializationOrdinal waits for with its first activation read, before any step write; the run
 * barrier answers that ordinal as `__sp:initOrdinal`. The endpoint refuses them otherwise. Its payload travels in
 * StepWrite::payload, so the endpoint applies the step write whole or not at all, and a rejected attempt can be sent
 * again. An activation read that opens a new activation forgets the last accepted attempt.
 */
class ParticipantRouter
{
public:
    /**
     * @brief Create a router.
     * @param[in] bind Binds a participant by identity. Must not be empty.
     * @param[in] maximumWait Longest a call waits, however long the request allows.
     */
    ParticipantRouter(ParticipantBinder bind, std::chrono::milliseconds maximumWait);

    /**
     * @brief Reads the served run's time-to-ordinal mapping: StatusCode::eOutOfRange while it has none yet, or the
     * refusal with common::interfaces::details::g_kRunRetiredDetail once the run no longer serves the server.
     */
    using MappingReader =
        std::function<common::interfaces::Result<common::interfaces::details::progression::TimeMapping>()>;

    /**
     * @brief Serve a read of a participant.
     * @details The run barrier reads the mapping again once it has the binding, so a run that retired meanwhile fails
     * the barrier with its refusal, the detail in protocol::ovsim::g_kStatusDetailsMetadata.
     * @param[in,out] call The call: its metadata, deadline and cancellation, and its trailers.
     * @param[in] readMapping Reads the served run's time-to-ordinal mapping.
     * @param[in] participantId Identity of the participant.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return The call's status.
     */
    protocol::ovsim::CallStatus read(protocol::ovsim::IServerCall& call,
                                     const MappingReader& readMapping,
                                     const std::string& participantId,
                                     const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                                     nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response);

    /**
     * @brief Serve a write of a participant.
     * @param[in,out] call The call: its metadata, deadline and cancellation, and its trailers.
     * @param[in] participantId Identity of the participant.
     * @param[in] request The request.
     * @return The call's status.
     */
    protocol::ovsim::CallStatus write(protocol::ovsim::IServerCall& call,
                                      const std::string& participantId,
                                      const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request);

    /**
     * @brief Close every bound endpoint, which ends waiting calls, and refuse later calls with UNAVAILABLE.
     */
    void close();

private:
    struct Participant;

    common::interfaces::Result<std::shared_ptr<Participant>> _participant(const std::string& participantId);

    ParticipantBinder m_bind;
    std::chrono::milliseconds m_maximumWait;
    std::mutex m_mutex;
    std::map<std::string, std::shared_ptr<Participant>, std::less<>> m_participants;
    std::atomic<bool> m_closed{ false };
};

} // namespace simulation
} // namespace server
} // namespace isaacsim
