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
#include <grpcpp/support/status.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/transport/grpc/GrpcCall.hpp>

#include <chrono>
#include <optional>
#include <string>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace protocol = isaacsim::protocol::ovsim;
namespace transport = isaacsim::transport::grpc;

using interfaces::StatusCode;
using protocol::CallCode;
using protocol::CallStatus;

} // namespace

TEST_SUITE("isaacsim.transport.grpc.GrpcCall")
{
    TEST_CASE("Every call code translates to the gRPC code of its number and back, with message and details")
    {
        for (int value = static_cast<int>(CallCode::eOk); value <= static_cast<int>(CallCode::eUnauthenticated); ++value)
        {
            CAPTURE(value);
            const CallStatus status{ static_cast<CallCode>(value), "message " + std::to_string(value),
                                     std::string("\x00\x01 details", 10), false };
            const auto translated = transport::toGrpcStatus(status);
            CHECK_EQ(static_cast<int>(translated.error_code()), value);
            CHECK_EQ(translated.error_message(), status.message);
            CHECK_EQ(translated.error_details(), status.details);
            const auto back = transport::toCallStatus(translated);
            CHECK_EQ(back.code, status.code);
            CHECK_EQ(back.message, status.message);
            CHECK_EQ(back.details, status.details);
            CHECK_FALSE(back.messageTooLarge);
        }
        CHECK(transport::toGrpcStatus(CallStatus{}).ok());
        CHECK(transport::toCallStatus(::grpc::Status::OK).ok());
    }

    TEST_CASE("A call code gRPC does not define translates to UNKNOWN, with message and details")
    {
        for (const int value : { -1, static_cast<int>(CallCode::eUnauthenticated) + 1, 1000 })
        {
            CAPTURE(value);
            const CallStatus status{ static_cast<CallCode>(value), "message", "details", false };
            const auto translated = transport::toGrpcStatus(status);
            CHECK_EQ(translated.error_code(), ::grpc::StatusCode::UNKNOWN);
            CHECK_EQ(translated.error_message(), "message");
            CHECK_EQ(translated.error_details(), "details");
        }
    }

    TEST_CASE("Only a message gRPC refuses over its size limit is too large")
    {
        const auto tooLarge = transport::toCallStatus(
            ::grpc::Status(::grpc::StatusCode::RESOURCE_EXHAUSTED, "Received message larger than max (9 vs. 4)"));
        CHECK_EQ(tooLarge.code, CallCode::eResourceExhausted);
        CHECK(tooLarge.messageTooLarge);
        // A busy server is exhausted too, but a resend can succeed.
        CHECK_FALSE(transport::toCallStatus(::grpc::Status(::grpc::StatusCode::RESOURCE_EXHAUSTED, "Too many requests"))
                        .messageTooLarge);
        CHECK_FALSE(
            transport::toCallStatus(::grpc::Status(::grpc::StatusCode::INTERNAL, "larger than max")).messageTooLarge);
    }

    TEST_CASE("Every StatusCode survives the trailer, and gRPC codes map without one")
    {
        for (int value = static_cast<int>(StatusCode::eInvalidArgument);
             value <= static_cast<int>(StatusCode::eStopped); ++value)
        {
            const interfaces::Status status{ static_cast<StatusCode>(value), "message", {} };
            const auto grpcStatus = transport::toGrpcStatus(protocol::toCallStatus(status));
            CHECK_FALSE(grpcStatus.ok());
            const auto code = std::to_string(value);
            const auto restored = protocol::fromCallStatus(transport::toCallStatus(grpcStatus), code);
            CHECK_EQ(restored.code, status.code);
            CHECK_EQ(restored.message, "message");
            // Codes with a gRPC code of their own map back without the trailer too; the others share one.
            const auto shared = status.code == StatusCode::eAmbiguousWrite || status.code == StatusCode::eFenced ||
                                status.code == StatusCode::eStopped;
            if (!shared)
            {
                CHECK_EQ(protocol::fromCallStatus(transport::toCallStatus(grpcStatus), std::nullopt).code, status.code);
            }
        }
        CHECK_EQ(protocol::fromCallStatus(CallStatus{ CallCode::eUnavailable, "", {}, false }, std::nullopt).code,
                 StatusCode::eUnavailable);
        CHECK_EQ(transport::toGrpcStatus(protocol::toCallStatus({ StatusCode::eAmbiguousWrite, "", {} })).error_code(),
                 ::grpc::StatusCode::UNKNOWN);
        CHECK_EQ(transport::toGrpcStatus(protocol::toCallStatus({ StatusCode::eFenced, "", {} })).error_code(),
                 ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(transport::toGrpcStatus(protocol::toCallStatus({ StatusCode::eStopped, "", {} })).error_code(),
                 ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(protocol::fromCallStatus(CallStatus{ CallCode::eUnknown, "", {}, false }, std::nullopt).code,
                 StatusCode::eInternalError);
        // A trailer that names no StatusCode is ignored.
        CHECK_EQ(protocol::fromCallStatus(CallStatus{ CallCode::eAborted, "", {}, false }, "99").code,
                 StatusCode::eWriteConflict);
        CHECK_EQ(protocol::fromCallStatus(CallStatus{ CallCode::eAborted, "", {}, false }, "x").code,
                 StatusCode::eWriteConflict);
    }

    TEST_CASE("A client call takes its deadline and metadata, and has no trailers before it is sent")
    {
        const auto deadline = std::chrono::system_clock::now() + std::chrono::seconds(5);
        // No connection has identity 0, so no connection sends these calls.
        transport::GrpcClientCall timed(protocol::CallOptions{ deadline, { { "a", "1" }, { "a", "2" } } }, 0);
        // gRPC keeps the deadline at its clock resolution.
        CHECK_LE(std::chrono::abs(timed.getContext().deadline() - deadline), std::chrono::milliseconds(1));
        CHECK_FALSE(timed.getTrailer("a"));

        transport::GrpcClientCall untimed(protocol::CallOptions{}, 0);
        CHECK_EQ(untimed.getContext().deadline(), std::chrono::system_clock::time_point::max());
        // Cancelling a call before it is sent is allowed, and harmless to repeat.
        untimed.cancel();
        untimed.cancel();
    }
}
