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

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>

#include <FakeServerCall.hpp>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <ostream> // IWYU pragma: keep
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace protocol = isaacsim::protocol::ovsim;

using interfaces::StatusCode;
using isaacsim::testing::FakeServerCall;
using protocol::CallCode;
using protocol::CallStatus;

/** @brief A finished client call with the trailers a test gives it. */
class FinishedCall final : public protocol::IClientCall
{
public:
    explicit FinishedCall(std::map<std::string, std::string, std::less<>> trailers) : m_trailers(std::move(trailers))
    {
    }

    void cancel() noexcept override
    {
    }

    std::optional<std::string_view> getTrailer(std::string_view key) const override
    {
        const auto found = m_trailers.find(key);
        if (found == m_trailers.end())
        {
            return std::nullopt;
        }
        return std::string_view(found->second);
    }

private:
    std::map<std::string, std::string, std::less<>> m_trailers;
};

/** @brief A call status with a code, a message and error details. */
CallStatus callStatus(CallCode code, std::string message, std::string details = {})
{
    return CallStatus{ code, std::move(message), std::move(details), false };
}

/** @brief Every StatusCode with the call code it answers. */
const std::vector<std::pair<StatusCode, CallCode>> g_kCallCodes{
    { StatusCode::eInvalidArgument, CallCode::eInvalidArgument },
    { StatusCode::eNotFound, CallCode::eNotFound },
    { StatusCode::eAlreadyExists, CallCode::eAlreadyExists },
    { StatusCode::eWriteConflict, CallCode::eAborted },
    { StatusCode::eOutOfRange, CallCode::eOutOfRange },
    { StatusCode::ePreconditionFailed, CallCode::eFailedPrecondition },
    { StatusCode::eTimeout, CallCode::eDeadlineExceeded },
    { StatusCode::eNotSupported, CallCode::eUnimplemented },
    { StatusCode::eInternalError, CallCode::eInternal },
    { StatusCode::eDataLoss, CallCode::eDataLoss },
    { StatusCode::eCancelled, CallCode::eCancelled },
    { StatusCode::eUnavailable, CallCode::eUnavailable },
    { StatusCode::eResourceExhausted, CallCode::eResourceExhausted },
    { StatusCode::eAmbiguousWrite, CallCode::eUnknown },
    { StatusCode::eFenced, CallCode::eFailedPrecondition },
    { StatusCode::eStopped, CallCode::eFailedPrecondition },
};

} // namespace

TEST_SUITE("isaacsim.protocol.ovsim.Status")
{
    TEST_CASE("Every StatusCode maps to its call code and survives the status code trailer")
    {
        REQUIRE_EQ(g_kCallCodes.size(), static_cast<size_t>(StatusCode::eStopped) + 1);
        for (const auto& [statusCode, callCode] : g_kCallCodes)
        {
            CAPTURE(static_cast<int>(statusCode));
            const auto converted = protocol::toCallStatus(interfaces::Status{ statusCode, "message", {} });
            CHECK_EQ(converted.code, callCode);
            CHECK_EQ(converted.message, "message");
            CHECK(converted.details.empty());
            CHECK_FALSE(converted.messageTooLarge);
            const auto restored = protocol::fromCallStatus(converted, std::to_string(static_cast<int>(statusCode)));
            CHECK_EQ(restored.code, statusCode);
            CHECK_EQ(restored.message, "message");
        }
    }

    TEST_CASE("Every call code maps to a StatusCode without the trailer")
    {
        const std::vector<std::pair<CallCode, StatusCode>> expected{
            { CallCode::eOk, StatusCode::eInternalError },
            { CallCode::eCancelled, StatusCode::eCancelled },
            { CallCode::eUnknown, StatusCode::eInternalError },
            { CallCode::eInvalidArgument, StatusCode::eInvalidArgument },
            { CallCode::eDeadlineExceeded, StatusCode::eTimeout },
            { CallCode::eNotFound, StatusCode::eNotFound },
            { CallCode::eAlreadyExists, StatusCode::eAlreadyExists },
            { CallCode::ePermissionDenied, StatusCode::ePreconditionFailed },
            { CallCode::eResourceExhausted, StatusCode::eResourceExhausted },
            { CallCode::eFailedPrecondition, StatusCode::ePreconditionFailed },
            { CallCode::eAborted, StatusCode::eWriteConflict },
            { CallCode::eOutOfRange, StatusCode::eOutOfRange },
            { CallCode::eUnimplemented, StatusCode::eNotSupported },
            { CallCode::eInternal, StatusCode::eInternalError },
            { CallCode::eUnavailable, StatusCode::eUnavailable },
            { CallCode::eDataLoss, StatusCode::eDataLoss },
            { CallCode::eUnauthenticated, StatusCode::ePreconditionFailed },
            // A code outside the canonical list is kept as its number and is an internal error.
            { static_cast<CallCode>(42), StatusCode::eInternalError },
        };
        for (const auto& [callCode, statusCode] : expected)
        {
            CAPTURE(static_cast<int>(callCode));
            CHECK_EQ(protocol::fromCallStatus(CallStatus{ callCode, "text", {}, false }, std::nullopt).code, statusCode);
        }
        // A trailer that names no StatusCode is ignored.
        for (const std::string_view trailer : { "99", "-1", "x", "3x", "" })
        {
            CAPTURE(trailer);
            CHECK_EQ(protocol::fromCallStatus(CallStatus{ CallCode::eAborted, "", {}, false }, trailer).code,
                     StatusCode::eWriteConflict);
        }
    }

    TEST_CASE("The termination detail of a call status decides first")
    {
        const auto detail = protocol::encodeTermination(protocol::MutationApplication::eMayHaveApplied);
        const CallStatus refused{ CallCode::eFailedPrecondition, "The simulation is not running", detail, false };
        const auto decoded = protocol::decodeTermination(refused, true);
        REQUIRE(decoded.hasValue());
        REQUIRE(decoded.getValue().has_value());
        CHECK(*decoded.getValue() == protocol::MutationApplication::eMayHaveApplied);
        const auto converted = protocol::fromCallStatus(refused, "1", true);
        CHECK_EQ(converted.code, StatusCode::eStopped);
        CHECK(converted.details.at(std::string(protocol::g_kMutationApplicationDetail)) ==
              interfaces::DetailValue(std::string("mayHaveApplied")));
        // The detail on another code is malformed.
        const CallStatus misplaced{ CallCode::eUnavailable, "", detail, false };
        CHECK_EQ(protocol::decodeTermination(misplaced, true).getError().code, StatusCode::eDataLoss);
        CHECK_EQ(protocol::fromCallStatus(misplaced, std::nullopt, true).code, StatusCode::eDataLoss);
        // No detail, no retirement.
        const auto plain = protocol::decodeTermination(CallStatus{ CallCode::eFailedPrecondition, "", {}, false }, false);
        REQUIRE(plain.hasValue());
        CHECK_FALSE(plain.getValue().has_value());
    }

    TEST_CASE("A finished call restores the StatusCode its trailer reports")
    {
        const FinishedCall reported({ { std::string(protocol::g_kStatusCodeMetadata),
                                        std::to_string(static_cast<int>(StatusCode::eWriteConflict)) } });
        const FinishedCall silent({});
        CHECK_EQ(protocol::reportedStatusCode(reported), "3");
        CHECK_FALSE(protocol::reportedStatusCode(silent));
        CHECK(protocol::finishCall(silent, CallStatus{}).hasValue());
        CHECK(protocol::finishCall(reported, CallStatus{}).hasValue());
        const CallStatus failed{ CallCode::eFailedPrecondition, "refused", {}, false };
        const auto restored = protocol::finishCall(reported, failed);
        REQUIRE_FALSE(restored.hasValue());
        CHECK_EQ(restored.getError().code, StatusCode::eWriteConflict);
        CHECK_EQ(restored.getError().message, "refused");
        CHECK_EQ(protocol::finishCall(silent, failed).getError().code, StatusCode::ePreconditionFailed);
        // A write reads its termination evidence as a write.
        const CallStatus retired{ CallCode::eFailedPrecondition, "",
                                  protocol::encodeTermination(protocol::MutationApplication::eMayHaveApplied), false };
        CHECK_EQ(protocol::finishCall(silent, retired, true).getError().code, StatusCode::eStopped);
        CHECK_EQ(protocol::finishCall(silent, retired, false).getError().code, StatusCode::eDataLoss);
    }

    TEST_CASE("A server call refused because the simulation is not running carries the detail and eStopped")
    {
        FakeServerCall call;
        const auto answered = protocol::failNotRunning(call, protocol::MutationApplication::eDefinitelyNotApplied);
        CHECK_EQ(answered.code, CallCode::eFailedPrecondition);
        CHECK_EQ(answered.message, "The simulation is not running");
        CHECK_EQ(answered.details, protocol::encodeTermination(protocol::MutationApplication::eDefinitelyNotApplied));
        REQUIRE_EQ(call.getTrailers().size(), 1);
        CHECK_EQ(
            call.getTrailer(protocol::g_kStatusCodeMetadata), std::to_string(static_cast<int>(StatusCode::eStopped)));
    }

    TEST_CASE("A failed server call carries its StatusCode in the trailer")
    {
        for (const auto& [statusCode, callCode] : g_kCallCodes)
        {
            CAPTURE(static_cast<int>(statusCode));
            FakeServerCall call;
            const auto answered = protocol::failServerCall(call, interfaces::Status{ statusCode, "message", {} });
            CHECK_EQ(answered.code, callCode);
            CHECK_EQ(answered.message, "message");
            CHECK(answered.details.empty());
            REQUIRE_EQ(call.getTrailers().size(), 1);
            CHECK_EQ(call.getTrailer(protocol::g_kStatusCodeMetadata), std::to_string(static_cast<int>(statusCode)));
        }
    }

    TEST_CASE("A failed participant call carries the trailers of the run's end and of an unresolved write")
    {
        const auto statusCodeOf = [](StatusCode code) { return std::to_string(static_cast<int>(code)); };
        {
            FakeServerCall call;
            const auto answered =
                protocol::failParticipantCall(call, interfaces::Status{ StatusCode::eStopped, "ignored", {} });
            CHECK_EQ(answered.code, CallCode::eFailedPrecondition);
            CHECK_EQ(answered.message, "the simulation run stopped");
            CHECK_EQ(call.getTrailer(protocol::g_kStatusCodeMetadata), statusCodeOf(StatusCode::eStopped));
            CHECK_EQ(call.getTrailer(protocol::g_kRunStateMetadata), "stopped");
            CHECK_EQ(call.getTrailers().size(), 2);
        }
        {
            FakeServerCall call;
            interfaces::Status failed{ StatusCode::eInternalError, "the solver diverged", {} };
            failed.details[std::string(interfaces::details::g_kRunFailedDetail)] = true;
            const auto answered = protocol::failParticipantCall(call, failed);
            CHECK_EQ(answered.code, CallCode::eFailedPrecondition);
            CHECK_EQ(answered.message, "the simulation run failed");
            CHECK_EQ(call.getTrailer(protocol::g_kStatusCodeMetadata), statusCodeOf(StatusCode::eInternalError));
            CHECK_EQ(call.getTrailer(protocol::g_kRunStateMetadata), "failed");
            CHECK_EQ(call.getTrailer(protocol::g_kSimulationFailureMetadata), "the solver diverged");
            CHECK_EQ(call.getTrailers().size(), 3);
        }
        {
            FakeServerCall call;
            const auto answered =
                protocol::failParticipantCall(call, interfaces::Status{ StatusCode::eAmbiguousWrite, "unknown", {} });
            CHECK_EQ(answered.code, CallCode::eUnknown);
            CHECK_EQ(answered.message, "unknown");
            CHECK_EQ(call.getTrailer(protocol::g_kWriteOutcomeMetadata), protocol::g_kWriteOutcomeUnresolved);
            CHECK_EQ(call.getTrailers().size(), 2);
        }
        {
            // A run-failed marker set to false is no marker.
            FakeServerCall call;
            interfaces::Status plain{ StatusCode::eNotFound, "missing", {} };
            plain.details[std::string(interfaces::details::g_kRunFailedDetail)] = false;
            const auto answered = protocol::failParticipantCall(call, plain);
            CHECK_EQ(answered.code, CallCode::eNotFound);
            CHECK_EQ(answered.message, "missing");
            CHECK_EQ(call.getTrailer(protocol::g_kStatusCodeMetadata), statusCodeOf(StatusCode::eNotFound));
            CHECK_EQ(call.getTrailers().size(), 1);
        }
    }

    TEST_CASE("An access token is either absent or exactly 32 bytes")
    {
        CHECK_FALSE(protocol::checkAccessToken(""));
        CHECK_FALSE(protocol::checkAccessToken(std::string(32, 'k')));
        for (const size_t size : { size_t{ 1 }, size_t{ 31 }, size_t{ 33 } })
        {
            const auto refused = protocol::checkAccessToken(std::string(size, 'k'));
            REQUIRE(refused);
            CHECK_EQ(refused->code, StatusCode::eInvalidArgument);
        }
    }

    TEST_CASE("A backend must carry every capability the protocol needs")
    {
        const protocol::Capabilities all{ true, true, true, true, true };
        CHECK_FALSE(protocol::checkCapabilities(all));
        auto partial = all;
        partial.cancellation = false;
        partial.errorDetails = false;
        const auto refused = protocol::checkCapabilities(partial);
        REQUIRE(refused);
        CHECK_EQ(refused->code, StatusCode::eNotSupported);
        CHECK_NE(refused->message.find("cancellation, error details"), std::string::npos);
        const auto none = protocol::checkCapabilities(protocol::Capabilities{});
        REQUIRE(none);
        CHECK_NE(none->message.find("deadlines, cancellation, request metadata, trailing metadata, error details"),
                 std::string::npos);
    }

    // The termination cases port the reference codec's tests: only canonical recognized evidence is accepted.
    TEST_CASE("The termination detail round-trips its canonical bytes and its application evidence")
    {
        using protocol::MutationApplication;
        for (const auto application : { MutationApplication::eNotApplicable, MutationApplication::eDefinitelyNotApplied,
                                        MutationApplication::eMayHaveApplied })
        {
            const auto encoded = protocol::encodeTermination(application);
            std::string expected(
                "\x0a\x1d"
                "isaac.world_state.termination");
            expected.append("\x10\x01\x18\x01\x20", 5);
            expected.push_back(application == MutationApplication::eNotApplicable        ? '\x01' :
                               application == MutationApplication::eDefinitelyNotApplied ? '\x02' :
                                                                                           '\x03');
            CHECK_EQ(encoded, expected);
            const auto decoded = protocol::decodeTermination(callStatus(CallCode::eFailedPrecondition, "", encoded),
                                                             application != MutationApplication::eNotApplicable);
            REQUIRE(decoded.hasValue());
            REQUIRE(decoded.getValue().has_value());
            CHECK(*decoded.getValue() == application);
        }
    }

    TEST_CASE("A read-only call reads a refusal before admission as not applicable")
    {
        const auto encoded = protocol::encodeTermination(protocol::MutationApplication::eDefinitelyNotApplied);
        const auto decoded = protocol::decodeTermination(callStatus(CallCode::eFailedPrecondition, "", encoded), false);
        REQUIRE(decoded.hasValue());
        REQUIRE(decoded.getValue().has_value());
        CHECK(*decoded.getValue() == protocol::MutationApplication::eNotApplicable);
    }

    TEST_CASE("Unrelated and absent details do not establish retirement")
    {
        for (const auto code : { CallCode::eFailedPrecondition, CallCode::eCancelled, CallCode::eUnavailable,
                                 CallCode::eDeadlineExceeded })
        {
            for (const std::string& details :
                 { std::string(), std::string("not running"), std::string("\x0a\x05other"), std::string(4096, 'X'),
                   std::string("\x0a\x03"
                               "ab") })
            {
                const auto decoded = protocol::decodeTermination(callStatus(code, "not running", details), false);
                REQUIRE(decoded.hasValue());
                CHECK_FALSE(decoded.getValue().has_value());
            }
        }
        // Without the detail, a FAILED_PRECONDITION is an ordinary precondition failure.
        CHECK_EQ(protocol::fromCallStatus(callStatus(CallCode::eFailedPrecondition, "not running"), std::nullopt).code,
                 StatusCode::ePreconditionFailed);
    }

    TEST_CASE("A recognized malformed termination detail is an integrity failure")
    {
        const auto encoded = protocol::encodeTermination(protocol::MutationApplication::eDefinitelyNotApplied);
        const auto reordered = encoded.substr(encoded.size() - 6) + encoded.substr(0, encoded.size() - 6);
        auto unknownVersion = encoded;
        unknownVersion[unknownVersion.size() - 5] = '\x02';
        auto unknownReason = encoded;
        unknownReason[unknownReason.size() - 3] = '\x02';
        auto invalidApplication = encoded;
        invalidApplication.back() = '\x00';
        auto overlong = encoded;
        overlong.back() = '\x82';
        overlong.push_back('\x00');
        for (const auto& details :
             { encoded.substr(0, encoded.size() - 1), encoded + "\x10\x01", encoded + "\x28\x01", reordered,
               unknownVersion, unknownReason, invalidApplication, overlong, encoded + std::string(129, 'X') })
        {
            CAPTURE(details.size());
            const auto status = callStatus(CallCode::eFailedPrecondition, "", details);
            const auto decoded = protocol::decodeTermination(status, true);
            REQUIRE_FALSE(decoded.hasValue());
            CHECK_EQ(decoded.getError().code, StatusCode::eDataLoss);
            CHECK_EQ(protocol::fromCallStatus(status, "3", true).code, StatusCode::eDataLoss);
        }
    }

    TEST_CASE("Termination evidence that does not fit the status or the call is an integrity failure")
    {
        const auto readOnly = protocol::encodeTermination(protocol::MutationApplication::eNotApplicable);
        const auto ambiguous = protocol::encodeTermination(protocol::MutationApplication::eMayHaveApplied);
        CHECK_FALSE(protocol::decodeTermination(callStatus(CallCode::eFailedPrecondition, "", readOnly), true).hasValue());
        CHECK_FALSE(
            protocol::decodeTermination(callStatus(CallCode::eFailedPrecondition, "", ambiguous), false).hasValue());
        for (int code = 1; code <= 16; ++code)
        {
            if (static_cast<CallCode>(code) != CallCode::eFailedPrecondition)
            {
                CAPTURE(code);
                CHECK_FALSE(
                    protocol::decodeTermination(callStatus(static_cast<CallCode>(code), "", readOnly), false).hasValue());
            }
        }
    }

    TEST_CASE("A valid termination detail is eStopped with its evidence, whatever the status code trailer says")
    {
        const auto status = callStatus(CallCode::eFailedPrecondition, "The simulation is not running",
                                       protocol::encodeTermination(protocol::MutationApplication::eMayHaveApplied));
        const auto converted = protocol::fromCallStatus(status, "1", true);
        CHECK_EQ(converted.code, StatusCode::eStopped);
        CHECK_EQ(converted.message, "The simulation is not running");
        CHECK(converted.details.at(std::string(protocol::g_kMutationApplicationDetail)) ==
              interfaces::DetailValue(std::string("mayHaveApplied")));
        const auto refused = protocol::fromCallStatus(
            callStatus(CallCode::eFailedPrecondition, "",
                       protocol::encodeTermination(protocol::MutationApplication::eDefinitelyNotApplied)),
            std::nullopt, true);
        CHECK_EQ(refused.code, StatusCode::eStopped);
        CHECK(refused.details.at(std::string(protocol::g_kMutationApplicationDetail)) ==
              interfaces::DetailValue(std::string("definitelyNotApplied")));
        const auto read = protocol::fromCallStatus(
            callStatus(CallCode::eFailedPrecondition, "",
                       protocol::encodeTermination(protocol::MutationApplication::eDefinitelyNotApplied)),
            std::nullopt);
        CHECK_EQ(read.code, StatusCode::eStopped);
        CHECK(read.details.at(std::string(protocol::g_kMutationApplicationDetail)) ==
              interfaces::DetailValue(std::string("notApplicable")));
    }

    TEST_CASE("The status details are the six booleans an opted-in reply carries")
    {
        const std::vector<std::string_view> expected{ "simulation_running", "unpublished", "scalar_fallback",
                                                      "incompatible_rows",  "runFailed",   "run_retired" };
        CHECK(protocol::statusDetailNames() == expected);
    }

    TEST_CASE("A failure's details set to true travel in the status details trailer, in their order")
    {
        SUBCASE("set details, in the order of the names, whatever the order they were set in")
        {
            FakeServerCall call;
            interfaces::Status status{ StatusCode::ePreconditionFailed, "refused", {} };
            status.details["run_retired"] = true;
            status.details["simulation_running"] = true;
            status.details["unpublished"] = true;
            protocol::addStatusDetails(call, status);
            REQUIRE_EQ(call.getTrailers().size(), 1);
            CHECK_EQ(call.getTrailer(protocol::g_kStatusDetailsMetadata), "simulation_running,unpublished,run_retired");
        }
        SUBCASE("every name travels on its own")
        {
            for (const auto name : protocol::statusDetailNames())
            {
                CAPTURE(name);
                FakeServerCall call;
                interfaces::Status status{ StatusCode::eInvalidArgument, "refused", {} };
                status.details[std::string(name)] = true;
                protocol::addStatusDetails(call, status);
                CHECK_EQ(call.getTrailer(protocol::g_kStatusDetailsMetadata), std::string(name));
            }
        }
        SUBCASE("details that are not set to true, or not listed, add no trailer")
        {
            FakeServerCall call;
            interfaces::Status status{ StatusCode::ePreconditionFailed, "refused", {} };
            status.details["simulation_running"] = false;
            status.details["scalar_fallback"] = std::string("true");
            status.details["incompatible_rows"] = int64_t{ 1 };
            status.details["physics_precondition"] = true;
            status.details["absent"] = true;
            protocol::addStatusDetails(call, status);
            CHECK(call.getTrailers().empty());
        }
    }

    TEST_CASE("Restoring the status details sets the names a server reported, and ignores others")
    {
        SUBCASE("each listed name, as true; unknown, empty and partial names are ignored")
        {
            const FinishedCall call({ { std::string(protocol::g_kStatusDetailsMetadata),
                                        "simulation_running,,absent,run_retired,unpublishedx,runFailed" } });
            interfaces::Status status{ StatusCode::ePreconditionFailed, "refused", {} };
            status.details["runFailed"] = false;
            protocol::restoreStatusDetails(call, status);
            CHECK_EQ(status.details.size(), 3);
            CHECK(status.details.at("simulation_running") == interfaces::DetailValue(true));
            CHECK(status.details.at("run_retired") == interfaces::DetailValue(true));
            CHECK(status.details.at("runFailed") == interfaces::DetailValue(true));
        }
        SUBCASE("a call without the trailer leaves the status as it is")
        {
            const FinishedCall call({ { std::string(protocol::g_kStatusCodeMetadata), "6" } });
            interfaces::Status status{ StatusCode::ePreconditionFailed, "refused", { { "absent", true } } };
            protocol::restoreStatusDetails(call, status);
            CHECK_EQ(status.details.size(), 1);
        }
        SUBCASE("what the writer reports is what the reader restores")
        {
            interfaces::Status sent{ StatusCode::eInvalidArgument, "refused", {} };
            for (const auto name : protocol::statusDetailNames())
            {
                sent.details[std::string(name)] = true;
            }
            FakeServerCall server;
            protocol::addStatusDetails(server, sent);
            const FinishedCall call({ { std::string(protocol::g_kStatusDetailsMetadata),
                                        *server.getTrailer(protocol::g_kStatusDetailsMetadata) } });
            interfaces::Status restored{ StatusCode::eInvalidArgument, "refused", {} };
            protocol::restoreStatusDetails(call, restored);
            CHECK(restored.details == sent.details);
        }
    }

    TEST_CASE("Failing a server or participant call adds no status details trailer")
    {
        interfaces::Status status{ StatusCode::ePreconditionFailed, "refused", {} };
        for (const auto name : protocol::statusDetailNames())
        {
            status.details[std::string(name)] = true;
        }
        FakeServerCall server;
        protocol::failServerCall(server, status);
        CHECK_FALSE(server.getTrailer(protocol::g_kStatusDetailsMetadata));
        FakeServerCall participant;
        protocol::failParticipantCall(participant, status);
        CHECK_FALSE(participant.getTrailer(protocol::g_kStatusDetailsMetadata));
        const FinishedCall finished({ { std::string(protocol::g_kStatusDetailsMetadata), "simulation_running" } });
        const auto restored = protocol::finishCall(finished, protocol::toCallStatus(status));
        REQUIRE_FALSE(restored.hasValue());
        CHECK(restored.getError().details.empty());
    }
}
