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
 * @brief Metadata keys, limits and refusal evidence of the OV Sim World State protocol as Isaac Sim carries it.
 */

#pragma once

#include <cstddef>
#include <string_view>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Metadata key that carries the 32-byte World State access token on every request.
 */
inline constexpr std::string_view g_kAccessTokenMetadata = "isaac-world-state-access-token-bin";

/**
 * @brief Trailing metadata key in which an Isaac Sim server reports the StatusCode of a failure, as a decimal number.
 * @details A call code alone cannot tell every StatusCode apart, so an Isaac Sim client restores the exact
 * code from this key when the server sets it.
 */
inline constexpr std::string_view g_kStatusCodeMetadata = "isaacsim-status-code";

/**
 * @brief Request metadata, set to g_kHostContextRequest, with which an Isaac Sim client opts a plain-route call in to
 * being served by the host's context; trailing metadata with which an Isaac Sim server acknowledges it.
 * @details An Isaac Sim server (isaacsim::server::simulation::SimulationServer), which serves the host's context,
 * serves an opted-in call of a form it supports from that context, and acknowledges it on every reply after the access
 * token check, failures included, with the forms it supports as a comma-separated list, such as
 * g_kHostContextRowsForm. A client matches whole names in that list and ignores the names it does not know. A call of a
 * form the server does not serve this way is served as one without the key and carries no acknowledgment, so a client
 * that finds none on a reply reads that reply as it reads one to a call without the key; the server serves plain-route
 * reads without the key from that context too, with other semantics than the opted-in form. One convention applies to
 * such a plain read that carries the key: the server names the type of values that keep a unit component axis, and
 * carries untyped numbers of rank three as the tuple array of their shape, which a decoder reads as any structural type
 * name. Servers that do not know the key ignore it.
 */
inline constexpr std::string_view g_kHostContextMetadata = "isaacsim-host-context";

/** @brief The g_kHostContextMetadata value of an opted-in request. */
inline constexpr std::string_view g_kHostContextRequest = "1";

/**
 * @brief The form name, in a g_kHostContextMetadata acknowledgment, of a plain-route read that asks for rows
 * (g_kReadRowsMetadata).
 */
inline constexpr std::string_view g_kHostContextRowsForm = "rows";

/**
 * @brief Request metadata, set to g_kReadRowsRequest, with which an opted-in plain-route read (g_kHostContextMetadata)
 * asks for the table that the host's context reads, with interfaces::IData::readAttributes(), in one call.
 * @details The selection, a path list or a predicate, is resolved inside that call. The reply holds a result set of
 * the table's prims, in its order, followed by, for each selected attribute, result sets of `usd-path` and the rows of
 * the prims that hold a value, one per value encoding; the trailer g_kTableTimeMetadata reports the table's time.
 * Only reads of the latest values, without publication times or a start, take this form.
 */
inline constexpr std::string_view g_kReadRowsMetadata = "isaacsim-read-rows";

/** @brief The g_kReadRowsMetadata value of a read that asks for the table. */
inline constexpr std::string_view g_kReadRowsRequest = "1";

/**
 * @brief Trailing metadata of an acknowledged rows read (g_kReadRowsMetadata): the time of the state the table
 * describes, as the host's context reported it, in decimal nanoseconds.
 * @details During a run it is the time of the one published state the table was read from. While nothing runs it is
 * the latest completed time, which bounds the data from below, as the attributes are read live.
 */
inline constexpr std::string_view g_kTableTimeMetadata = "isaacsim-table-time";

/**
 * @brief Trailing metadata of an acknowledged failure (g_kHostContextMetadata): the failure's details of
 * statusDetailNames() that are set to true, as comma-separated names.
 * @details An Isaac Sim client restores them (restoreStatusDetails()), so a remote caller can tell, for example, a
 * refusal while a simulation runs from another failed precondition.
 */
inline constexpr std::string_view g_kStatusDetailsMetadata = "isaacsim-status-details";

/**
 * @brief Metadata key that names the calling participant on the participant route of the progression protocol.
 * @details Requests that carry it address time in nanoseconds on the participant's timeline. Requests without it,
 * the plain route, address time by the ordinals of the run's time-to-ordinal mapping on `/__sp`.
 */
inline constexpr std::string_view g_kParticipantIdMetadata = "participant_id";

/** @brief Attribute that names prims: the key of writes and the selector of prim paths in reads. */
inline constexpr std::string_view g_kPathAttribute = "usd-path";

/** @brief Most prims a request may read one at a time, when the simulation cannot read them together. */
inline constexpr size_t g_kMaximumPrimByPrim = 1024;

/** @brief Longest participant identity the participant route accepts, in bytes. */
inline constexpr size_t g_kMaximumParticipantIdBytes = 1024;

/** @brief Request metadata, set to `1`, that makes a participant-route read the run barrier: the endpoint's open. */
inline constexpr std::string_view g_kRunBarrierMetadata = "isaac-component-run-barrier";

/** @brief Request metadata, set to `1`, that makes a participant-route read the wait for the next activation. */
inline constexpr std::string_view g_kActivationReadMetadata = "isaac-component-activation-read";

/** @brief Request metadata that carries a step write's attempt number, in decimal; one when absent. */
inline constexpr std::string_view g_kStepAttemptMetadata = "participant-step-attempt";

/** @brief Request metadata whose text reports a participant's permanent failure, on a write without updates. */
inline constexpr std::string_view g_kParticipantFailureMetadata = "isaac-component-participant-failure-bin";

/** @brief Trailing metadata of an opened activation: its time on the participant's timeline, in decimal. */
inline constexpr std::string_view g_kActivationTimeMetadata = "isaac-component-activation-time-ns";

/** @brief Present when the open activation has no scheduled output. */
inline constexpr std::string_view g_kSkipOutputMetadata = "isaac-component-skip-output";

/** @brief Trailing metadata, set to `1`, of a long-poll read whose wait ended without a result. */
inline constexpr std::string_view g_kLongPollIdleMetadata = "long-poll-idle";

/** @brief Trailing metadata that names how the run ended: `stopped` or `failed`. */
inline constexpr std::string_view g_kRunStateMetadata = "isaac-component-run-state";

/** @brief Trailing metadata of a call refused because the run failed: the run's failure message. */
inline constexpr std::string_view g_kSimulationFailureMetadata = "isaac-simulation-failure-bin";

/**
 * @brief Request metadata of a change-wait read on the control participant's route: the change version the caller
 * saw last, in signed decimal; `INT64_MAX` answers at once.
 */
inline constexpr std::string_view g_kChangeWaitMetadata = "isaac-component-change-wait";

/** @brief Trailing metadata of a change-wait reply: the version of the values it answers, in signed decimal. */
inline constexpr std::string_view g_kChangeVersionMetadata = "isaac-component-change-version";

/**
 * @brief Trailing metadata of an endpoint's terminal answer to a step write: g_kWriteOutcomeUnresolved with UNKNOWN,
 * or g_kWriteOutcomeTerminal with the World State terminal status. A status without it is not a terminal answer.
 */
inline constexpr std::string_view g_kWriteOutcomeMetadata = "isaac-component-write-outcome";

/** @brief The g_kWriteOutcomeMetadata value of a step write whose outcome could not be proven. */
inline constexpr std::string_view g_kWriteOutcomeUnresolved = "unresolved";

/** @brief The g_kWriteOutcomeMetadata value of a step write answered after the World State epoch became terminal. */
inline constexpr std::string_view g_kWriteOutcomeTerminal = "terminal";

/**
 * @brief Request metadata of the activation read of a terminal participant view: the terminal answer it received,
 * g_kWriteOutcomeUnresolved or g_kWriteOutcomeTerminal.
 * @details The endpoint never parks this read and never opens an activation for it: it answers the run's end once
 * the run ended, and the terminal answer otherwise.
 */
inline constexpr std::string_view g_kViewTerminalMetadata = "isaac-component-view-terminal";

/**
 * @brief Request metadata of a write without operations that advances the participant's output time: the time in
 * nanoseconds, in signed decimal.
 */
inline constexpr std::string_view g_kAdvanceOutputTimeMetadata = "isaac-component-advance-output-time-ns";

/** @brief Trailing metadata of a FAILED_PRECONDITION answer that names the endpoint error code. */
inline constexpr std::string_view g_kEndpointErrorMetadata = "isaac-component-endpoint-error";

/** @brief The g_kEndpointErrorMetadata value of an endpoint configuration error. */
inline constexpr std::string_view g_kEndpointErrorInvalidConfiguration = "invalid_configuration";

/**
 * @brief Status detail that records the mutation-application evidence of a deliberately retired simulation's answer:
 * `notApplicable`, `definitelyNotApplied` or `mayHaveApplied`.
 * @details The detail stays in the process; fromCallStatus() sets it with StatusCode::eStopped.
 */
inline constexpr std::string_view g_kMutationApplicationDetail = "mutationApplication";

/** @brief What a call refused because its simulation is not running applied, in the termination detail. */
enum class MutationApplication
{
    /** @brief The call was read-only. */
    eNotApplicable,
    /** @brief The call was refused before it applied anything. */
    eDefinitelyNotApplied,
    /** @brief The call may have applied some of its writes. */
    eMayHaveApplied,
};

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
