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

#include <google/protobuf/io/coded_stream.h>
#include <google/protobuf/wire_format_lite.h>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/common/interfaces/details/SimulationRunning.hpp>
#include <isaacsim/multinode/lifecycle/v1/world_state_termination.pb.h>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

namespace
{

namespace interfaces = common::interfaces;

using Termination = isaacsim::multinode::lifecycle::v1::WorldStateTermination;
constexpr std::string_view g_kTerminationDomain = "isaac.world_state.termination";
constexpr size_t g_kMaximumTerminationBytes = 128;

/** @brief Whether bytes carry the termination domain in any field 1, read with a bounded protobuf reader. */
bool recognizesTermination(std::string_view bytes)
{
    google::protobuf::io::CodedInputStream input(
        reinterpret_cast<const uint8_t*>(bytes.data()), static_cast<int>(bytes.size()));
    input.SetTotalBytesLimit(static_cast<int>(g_kMaximumTerminationBytes));
    while (const auto tag = input.ReadTag())
    {
        // Field 1, length-delimited: the domain, including one a duplicate overwrites.
        if (tag == 10)
        {
            uint32_t length = 0;
            if (!input.ReadVarint32(&length) || length > bytes.size())
            {
                return false;
            }
            std::string domain;
            if (!input.ReadString(&domain, static_cast<int>(length)))
            {
                return false;
            }
            if (domain == g_kTerminationDomain)
            {
                return true;
            }
        }
        else if (!google::protobuf::internal::WireFormatLite::SkipField(&input, tag))
        {
            return false;
        }
    }
    return false;
}

std::string_view mutationApplicationToken(MutationApplication application)
{
    switch (application)
    {
    case MutationApplication::eNotApplicable:
        return "notApplicable";
    case MutationApplication::eDefinitelyNotApplied:
        return "definitelyNotApplied";
    case MutationApplication::eMayHaveApplied:
        return "mayHaveApplied";
    }
    return {};
}

/** @brief Report a failure's StatusCode in the g_kStatusCodeMetadata trailer. */
void addStatusCodeTrailer(IServerCall& call, interfaces::StatusCode code)
{
    call.addTrailer(g_kStatusCodeMetadata, std::to_string(static_cast<int>(code)));
}

} // namespace

std::string encodeTermination(MutationApplication application)
{
    Termination message;
    message.set_domain(std::string(g_kTerminationDomain));
    message.set_version(1);
    message.set_reason(Termination::SIMULATION_NOT_RUNNING);
    switch (application)
    {
    case MutationApplication::eNotApplicable:
        message.set_mutation_application(Termination::NOT_APPLICABLE);
        break;
    case MutationApplication::eDefinitelyNotApplied:
        message.set_mutation_application(Termination::DEFINITELY_NOT_APPLIED);
        break;
    case MutationApplication::eMayHaveApplied:
        message.set_mutation_application(Termination::MAY_HAVE_APPLIED);
        break;
    }
    return message.SerializeAsString();
}

interfaces::Result<std::optional<MutationApplication>> decodeTermination(const CallStatus& status, bool mutation)
{
    const auto invalid = []
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eDataLoss, "The service answered a malformed World State termination detail", {} });
    };
    const std::string& details = status.details;
    if (!recognizesTermination(std::string_view(details).substr(0, std::min(details.size(), g_kMaximumTerminationBytes))))
    {
        return std::optional<MutationApplication>();
    }
    if (details.size() > g_kMaximumTerminationBytes || status.code != CallCode::eFailedPrecondition)
    {
        return invalid();
    }
    Termination message;
    if (!message.ParseFromString(details) || message.domain() != g_kTerminationDomain || message.version() != 1 ||
        message.reason() != Termination::SIMULATION_NOT_RUNNING)
    {
        return invalid();
    }
    MutationApplication application = MutationApplication::eNotApplicable;
    switch (message.mutation_application())
    {
    case Termination::NOT_APPLICABLE:
        application = MutationApplication::eNotApplicable;
        break;
    case Termination::DEFINITELY_NOT_APPLIED:
        application = MutationApplication::eDefinitelyNotApplied;
        break;
    case Termination::MAY_HAVE_APPLIED:
        application = MutationApplication::eMayHaveApplied;
        break;
    default:
        return invalid();
    }
    // Only the canonical bytes are accepted, so duplicate, unknown or reordered fields fail closed.
    if (encodeTermination(application) != details || (mutation && application == MutationApplication::eNotApplicable) ||
        (!mutation && application == MutationApplication::eMayHaveApplied))
    {
        return invalid();
    }
    // A read-only call refused before admission applied nothing either way.
    return std::optional<MutationApplication>(mutation ? application : MutationApplication::eNotApplicable);
}

CallStatus toCallStatus(const interfaces::Status& status)
{
    CallCode code = CallCode::eInternal;
    switch (status.code)
    {
    case interfaces::StatusCode::eInvalidArgument:
        code = CallCode::eInvalidArgument;
        break;
    case interfaces::StatusCode::eNotFound:
        code = CallCode::eNotFound;
        break;
    case interfaces::StatusCode::eAlreadyExists:
        code = CallCode::eAlreadyExists;
        break;
    case interfaces::StatusCode::eWriteConflict:
        code = CallCode::eAborted;
        break;
    case interfaces::StatusCode::eOutOfRange:
        code = CallCode::eOutOfRange;
        break;
    case interfaces::StatusCode::ePreconditionFailed:
        code = CallCode::eFailedPrecondition;
        break;
    case interfaces::StatusCode::eTimeout:
        code = CallCode::eDeadlineExceeded;
        break;
    case interfaces::StatusCode::eNotSupported:
        code = CallCode::eUnimplemented;
        break;
    case interfaces::StatusCode::eDataLoss:
        code = CallCode::eDataLoss;
        break;
    case interfaces::StatusCode::eCancelled:
        code = CallCode::eCancelled;
        break;
    case interfaces::StatusCode::eUnavailable:
        code = CallCode::eUnavailable;
        break;
    case interfaces::StatusCode::eResourceExhausted:
        code = CallCode::eResourceExhausted;
        break;
    case interfaces::StatusCode::eAmbiguousWrite:
        // The outcome is not known, which the canonical codes call UNKNOWN.
        code = CallCode::eUnknown;
        break;
    case interfaces::StatusCode::eFenced:
    case interfaces::StatusCode::eStopped:
        code = CallCode::eFailedPrecondition;
        break;
    case interfaces::StatusCode::eInternalError:
        break;
    }
    return CallStatus{ code, status.message, {}, false };
}

interfaces::Status fromCallStatus(const CallStatus& status, std::optional<std::string_view> statusCode, bool mutation)
{
    // The typed termination detail decides first: only it establishes that the simulation is not running.
    auto termination = decodeTermination(status, mutation);
    if (!termination)
    {
        return std::move(termination.getError());
    }
    if (termination.getValue())
    {
        return interfaces::Status{ interfaces::StatusCode::eStopped,
                                   status.message,
                                   { { std::string(g_kMutationApplicationDetail),
                                       std::string(mutationApplicationToken(*termination.getValue())) } } };
    }
    if (statusCode)
    {
        int value = -1;
        const auto* end = statusCode->data() + statusCode->size();
        if (std::from_chars(statusCode->data(), end, value).ptr == end &&
            value >= static_cast<int>(interfaces::StatusCode::eInvalidArgument) &&
            value <= static_cast<int>(interfaces::StatusCode::eStopped))
        {
            return interfaces::Status{ static_cast<interfaces::StatusCode>(value), status.message, {} };
        }
    }
    interfaces::StatusCode code = interfaces::StatusCode::eInternalError;
    switch (status.code)
    {
    case CallCode::eInvalidArgument:
        code = interfaces::StatusCode::eInvalidArgument;
        break;
    case CallCode::eNotFound:
        code = interfaces::StatusCode::eNotFound;
        break;
    case CallCode::eAlreadyExists:
        code = interfaces::StatusCode::eAlreadyExists;
        break;
    case CallCode::eAborted:
        code = interfaces::StatusCode::eWriteConflict;
        break;
    case CallCode::eOutOfRange:
        code = interfaces::StatusCode::eOutOfRange;
        break;
    case CallCode::eFailedPrecondition:
    case CallCode::eUnauthenticated:
    case CallCode::ePermissionDenied:
        code = interfaces::StatusCode::ePreconditionFailed;
        break;
    case CallCode::eResourceExhausted:
        code = interfaces::StatusCode::eResourceExhausted;
        break;
    case CallCode::eUnavailable:
        code = interfaces::StatusCode::eUnavailable;
        break;
    case CallCode::eCancelled:
        code = interfaces::StatusCode::eCancelled;
        break;
    case CallCode::eDeadlineExceeded:
        code = interfaces::StatusCode::eTimeout;
        break;
    case CallCode::eUnimplemented:
        code = interfaces::StatusCode::eNotSupported;
        break;
    case CallCode::eDataLoss:
        code = interfaces::StatusCode::eDataLoss;
        break;
    default:
        break;
    }
    return interfaces::Status{ code, status.message, {} };
}

std::optional<std::string_view> reportedStatusCode(const IClientCall& call)
{
    return call.getTrailer(g_kStatusCodeMetadata);
}

interfaces::Result<void> finishCall(const IClientCall& call, const CallStatus& status, bool mutation)
{
    if (status.ok())
    {
        return {};
    }
    return interfaces::Unexpected(fromCallStatus(status, reportedStatusCode(call), mutation));
}

const std::vector<std::string_view>& statusDetailNames()
{
    static const std::vector<std::string_view> s_kNames{
        interfaces::details::g_kSimulationRunningDetail, interfaces::details::g_kUnpublishedDetail,
        interfaces::details::g_kScalarFallbackDetail,    interfaces::details::g_kIncompatibleRowsDetail,
        interfaces::details::g_kRunFailedDetail,         interfaces::details::g_kRunRetiredDetail
    };
    return s_kNames;
}

void addStatusDetails(IServerCall& call, const interfaces::Status& status)
{
    std::string names;
    for (const auto name : statusDetailNames())
    {
        const auto entry = status.details.find(std::string(name));
        if (entry != status.details.end() && entry->second == interfaces::DetailValue(true))
        {
            names += names.empty() ? "" : ",";
            names += name;
        }
    }
    if (!names.empty())
    {
        call.addTrailer(g_kStatusDetailsMetadata, names);
    }
}

void restoreStatusDetails(const IClientCall& call, interfaces::Status& status)
{
    const auto reported = call.getTrailer(g_kStatusDetailsMetadata);
    if (!reported)
    {
        return;
    }
    const auto& known = statusDetailNames();
    std::string_view rest = *reported;
    while (!rest.empty())
    {
        const auto comma = rest.find(',');
        const auto name = rest.substr(0, comma);
        if (std::find(known.begin(), known.end(), name) != known.end())
        {
            status.details.insert_or_assign(std::string(name), true);
        }
        rest = comma == std::string_view::npos ? std::string_view{} : rest.substr(comma + 1);
    }
}

std::optional<interfaces::Status> checkAccessToken(std::string_view accessToken)
{
    if (!accessToken.empty() && accessToken.size() != 32)
    {
        return interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The access token must be 32 bytes", {} };
    }
    return std::nullopt;
}

std::optional<interfaces::Status> checkCapabilities(const Capabilities& capabilities)
{
    const std::pair<bool, std::string_view> features[] = {
        { capabilities.deadlines, "deadlines" },
        { capabilities.cancellation, "cancellation" },
        { capabilities.requestMetadata, "request metadata" },
        { capabilities.trailingMetadata, "trailing metadata" },
        { capabilities.errorDetails, "error details" },
    };
    std::string missing;
    for (const auto& [carried, name] : features)
    {
        if (!carried)
        {
            missing += missing.empty() ? "" : ", ";
            missing += name;
        }
    }
    if (missing.empty())
    {
        return std::nullopt;
    }
    return interfaces::Status{ interfaces::StatusCode::eNotSupported,
                               "The backend does not carry what the OV Sim protocol needs: " + missing,
                               {} };
}

CallStatus failNotRunning(IServerCall& call, MutationApplication application)
{
    addStatusCodeTrailer(call, interfaces::StatusCode::eStopped);
    return CallStatus{ CallCode::eFailedPrecondition, "The simulation is not running", encodeTermination(application),
                       false };
}

CallStatus failServerCall(IServerCall& call, const interfaces::Status& status)
{
    addStatusCodeTrailer(call, status.code);
    return toCallStatus(status);
}

CallStatus failParticipantCall(IServerCall& call, const interfaces::Status& status)
{
    addStatusCodeTrailer(call, status.code);
    if (status.code == interfaces::StatusCode::eStopped)
    {
        call.addTrailer(g_kRunStateMetadata, "stopped");
        return CallStatus{ CallCode::eFailedPrecondition, "the simulation run stopped", {}, false };
    }
    const auto marker = status.details.find(std::string(interfaces::details::g_kRunFailedDetail));
    if (marker != status.details.end() && marker->second == interfaces::DetailValue(true))
    {
        call.addTrailer(g_kRunStateMetadata, "failed");
        call.addTrailer(g_kSimulationFailureMetadata, status.message);
        return CallStatus{ CallCode::eFailedPrecondition, "the simulation run failed", {}, false };
    }
    if (status.code == interfaces::StatusCode::eAmbiguousWrite)
    {
        call.addTrailer(g_kWriteOutcomeMetadata, g_kWriteOutcomeUnresolved);
    }
    return toCallStatus(status);
}

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
