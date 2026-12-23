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
 * @brief How OV Sim calls report failures, independent of the backend: StatusCode to CallStatus mapping, the status
 * code trailer, and the termination detail of a retired simulation.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Export.h>
#include <isaacsim/protocol/ovsim/Metadata.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @brief Encode the version-one `WorldStateTermination` detail of a simulation that is not running.
 * @details The bytes are the canonical protobuf encoding, which a receiver checks exactly.
 * @param[in] application What the refused call applied.
 * @return The detail, to carry in the error details of a FAILED_PRECONDITION status.
 */
ISAACSIM_PROTOCOL_OVSIM_API std::string encodeTermination(MutationApplication application);

/**
 * @brief Decode the `WorldStateTermination` detail of a failed call, if it carries one.
 * @details A detail is recognized by its `isaac.world_state.termination` domain within its first 128 bytes. A
 * recognized detail must be the canonical encoding of version one with reason `SIMULATION_NOT_RUNNING`, at most 128
 * bytes, on a CallCode::eFailedPrecondition status, with evidence that fits the call: a read-only call never reports
 * eMayHaveApplied and a write never eNotApplicable. A read-only call reads eDefinitelyNotApplied as eNotApplicable.
 * @param[in] status The failed call's status, with its error details.
 * @param[in] mutation Whether the call could write.
 * @return No value for a status without a recognized detail; the evidence of a valid one; or StatusCode::eDataLoss
 * for a recognized detail that is malformed or inconsistent with the call.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<std::optional<MutationApplication>> decodeTermination(
    const CallStatus& status, bool mutation);

/**
 * @brief Convert a failure to the call status of the World State protocol.
 * @param[in] status Failure to convert.
 * @return The call status with the failure's message and no details.
 */
ISAACSIM_PROTOCOL_OVSIM_API CallStatus toCallStatus(const common::interfaces::Status& status);

/**
 * @brief Convert a failed call status to a failure.
 * @details A status with a valid termination detail, see decodeTermination(), is StatusCode::eStopped with the
 * evidence in g_kMutationApplicationDetail; one with a malformed termination detail is StatusCode::eDataLoss.
 * @param[in] status Failed call status.
 * @param[in] statusCode StatusCode reported in the g_kStatusCodeMetadata trailer, if any; it takes precedence over
 * the call code when it names a known StatusCode.
 * @param[in] mutation Whether the call could write, which decides the termination evidence it accepts.
 * @return The failure, with the call's message.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Status fromCallStatus(const CallStatus& status,
                                                                      std::optional<std::string_view> statusCode,
                                                                      bool mutation = false);

/**
 * @brief Get the StatusCode a server reported in its g_kStatusCodeMetadata trailer, if any.
 * @param[in] call A finished call.
 * @return The trailer's value, which stays valid while the call lives.
 */
ISAACSIM_PROTOCOL_OVSIM_API std::optional<std::string_view> reportedStatusCode(const IClientCall& call);

/**
 * @brief Convert a finished client call to a result, restoring the StatusCode a server reports in its
 * g_kStatusCodeMetadata trailer.
 * @param[in] call The finished call, which holds the trailers.
 * @param[in] status The call's status.
 * @param[in] mutation Whether the call could write; see fromCallStatus().
 * @return Success, or the failure.
 */
ISAACSIM_PROTOCOL_OVSIM_API common::interfaces::Result<void> finishCall(const IClientCall& call,
                                                                        const CallStatus& status,
                                                                        bool mutation = false);

/**
 * @brief The failure details that the g_kStatusDetailsMetadata trailer carries, each when set to true:
 * `simulation_running`, `unpublished`, `scalar_fallback`, `incompatible_rows`, `runFailed` and `run_retired`.
 * @return The detail names, in the order the trailer lists them.
 */
ISAACSIM_PROTOCOL_OVSIM_API const std::vector<std::string_view>& statusDetailNames();

/**
 * @brief Report a failure's details of statusDetailNames() that are set to true in the g_kStatusDetailsMetadata
 * trailer, whether or not the request opted in to the host's context (g_kHostContextMetadata).
 * @param[in,out] call The call, which receives the trailer when a detail is set.
 * @param[in] status Failure whose details to report.
 */
ISAACSIM_PROTOCOL_OVSIM_API void addStatusDetails(IServerCall& call, const common::interfaces::Status& status);

/**
 * @brief Restore the details of statusDetailNames() that a server reported in the g_kStatusDetailsMetadata trailer of
 * a finished call, each set to true; other names are ignored.
 * @param[in] call The finished call, which holds the trailers.
 * @param[in,out] status The failure converted from the call, such as by finishCall(), to add the details to.
 */
ISAACSIM_PROTOCOL_OVSIM_API void restoreStatusDetails(const IClientCall& call, common::interfaces::Status& status);

/**
 * @brief Check an access token: none, or 32 bytes.
 * @param[in] accessToken Token to check.
 * @return No value when valid, or StatusCode::eInvalidArgument.
 */
ISAACSIM_PROTOCOL_OVSIM_API std::optional<common::interfaces::Status> checkAccessToken(std::string_view accessToken);

/**
 * @brief Check that a backend carries every feature the OV Sim clients and server need.
 * @param[in] capabilities The backend's capabilities.
 * @return No value when it carries them all, or StatusCode::eNotSupported naming the missing ones.
 */
ISAACSIM_PROTOCOL_OVSIM_API std::optional<common::interfaces::Status> checkCapabilities(const Capabilities& capabilities);

/**
 * @brief Answer a server call refused because its simulation is not running: CallCode::eFailedPrecondition with the
 * termination detail, and StatusCode::eStopped in the g_kStatusCodeMetadata trailer.
 * @param[in,out] call The call, which receives the trailer.
 * @param[in] application What the call applied.
 * @return The status to answer.
 */
ISAACSIM_PROTOCOL_OVSIM_API CallStatus failNotRunning(IServerCall& call, MutationApplication application);

/**
 * @brief Answer a server call with a failure, its StatusCode in the g_kStatusCodeMetadata trailer.
 * @param[in,out] call The call, which receives the trailer.
 * @param[in] status Failure to answer.
 * @return The status to answer.
 */
ISAACSIM_PROTOCOL_OVSIM_API CallStatus failServerCall(IServerCall& call, const common::interfaces::Status& status);

/**
 * @brief Answer a call on the participant or control route with a failure, with the trailers those routes define.
 * @details A call refused because the run stopped, StatusCode::eStopped, answers CallCode::eFailedPrecondition with
 * `stopped` in g_kRunStateMetadata; one refused because the run failed, marked with
 * common::interfaces::details::g_kRunFailedDetail, answers CallCode::eFailedPrecondition with `failed` and the failure
 * in g_kSimulationFailureMetadata; StatusCode::eAmbiguousWrite carries g_kWriteOutcomeUnresolved. Every failure carries
 * its StatusCode in g_kStatusCodeMetadata.
 * @param[in,out] call The call, which receives the trailers.
 * @param[in] status Failure to answer.
 * @return The status to answer.
 */
ISAACSIM_PROTOCOL_OVSIM_API CallStatus failParticipantCall(IServerCall& call, const common::interfaces::Status& status);

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
