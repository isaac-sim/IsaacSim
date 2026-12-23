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

#include <grpcpp/client_context.h>
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <grpcpp/support/string_ref.h>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/transport/grpc/GrpcCall.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string>
#include <string_view>

namespace isaacsim
{
namespace transport
{
namespace grpc
{

namespace ovsim = protocol::ovsim;

namespace
{

/** @brief Whether a gRPC code and a call code have the same number. */
constexpr bool sameNumber(::grpc::StatusCode grpcCode, ovsim::CallCode callCode)
{
    return static_cast<int>(grpcCode) == static_cast<int>(callCode);
}

// The canonical codes are gRPC's, so a code translates by its number in both directions.
static_assert(sameNumber(::grpc::StatusCode::OK, ovsim::CallCode::eOk));
static_assert(sameNumber(::grpc::StatusCode::CANCELLED, ovsim::CallCode::eCancelled));
static_assert(sameNumber(::grpc::StatusCode::UNKNOWN, ovsim::CallCode::eUnknown));
static_assert(sameNumber(::grpc::StatusCode::INVALID_ARGUMENT, ovsim::CallCode::eInvalidArgument));
static_assert(sameNumber(::grpc::StatusCode::DEADLINE_EXCEEDED, ovsim::CallCode::eDeadlineExceeded));
static_assert(sameNumber(::grpc::StatusCode::NOT_FOUND, ovsim::CallCode::eNotFound));
static_assert(sameNumber(::grpc::StatusCode::ALREADY_EXISTS, ovsim::CallCode::eAlreadyExists));
static_assert(sameNumber(::grpc::StatusCode::PERMISSION_DENIED, ovsim::CallCode::ePermissionDenied));
static_assert(sameNumber(::grpc::StatusCode::RESOURCE_EXHAUSTED, ovsim::CallCode::eResourceExhausted));
static_assert(sameNumber(::grpc::StatusCode::FAILED_PRECONDITION, ovsim::CallCode::eFailedPrecondition));
static_assert(sameNumber(::grpc::StatusCode::ABORTED, ovsim::CallCode::eAborted));
static_assert(sameNumber(::grpc::StatusCode::OUT_OF_RANGE, ovsim::CallCode::eOutOfRange));
static_assert(sameNumber(::grpc::StatusCode::UNIMPLEMENTED, ovsim::CallCode::eUnimplemented));
static_assert(sameNumber(::grpc::StatusCode::INTERNAL, ovsim::CallCode::eInternal));
static_assert(sameNumber(::grpc::StatusCode::UNAVAILABLE, ovsim::CallCode::eUnavailable));
static_assert(sameNumber(::grpc::StatusCode::DATA_LOSS, ovsim::CallCode::eDataLoss));
static_assert(sameNumber(::grpc::StatusCode::UNAUTHENTICATED, ovsim::CallCode::eUnauthenticated));

::grpc::string_ref toStringRef(std::string_view text)
{
    return ::grpc::string_ref(text.data(), text.size());
}

std::string_view toStringView(const ::grpc::string_ref& text)
{
    return std::string_view(text.data(), text.size());
}

} // namespace

ovsim::CallStatus toCallStatus(const ::grpc::Status& status)
{
    const auto code = static_cast<ovsim::CallCode>(status.error_code());
    // gRPC names a message over its size limit only in the message text.
    const bool messageTooLarge = code == ovsim::CallCode::eResourceExhausted &&
                                 status.error_message().find("larger than max") != std::string::npos;
    return ovsim::CallStatus{ code, status.error_message(), status.error_details(), messageTooLarge };
}

::grpc::Status toGrpcStatus(const ovsim::CallStatus& status)
{
    // A code outside gRPC's canonical range has no gRPC code of its number.
    const auto value = static_cast<int>(status.code);
    const auto code = value >= static_cast<int>(::grpc::StatusCode::OK) &&
                              value <= static_cast<int>(::grpc::StatusCode::UNAUTHENTICATED) ?
                          static_cast<::grpc::StatusCode>(value) :
                          ::grpc::StatusCode::UNKNOWN;
    return ::grpc::Status(code, status.message, status.details);
}

GrpcClientCall::GrpcClientCall(ovsim::CallOptions options, uint64_t connectionId) : m_connectionId(connectionId)
{
    if (options.deadline != std::chrono::system_clock::time_point::max())
    {
        m_context.set_deadline(options.deadline);
    }
    for (const auto& [key, value] : options.metadata)
    {
        m_context.AddMetadata(key, value);
    }
}

GrpcClientCall::~GrpcClientCall() = default;

void GrpcClientCall::cancel() noexcept
{
    m_context.TryCancel();
}

std::optional<std::string_view> GrpcClientCall::getTrailer(std::string_view key) const
{
    // The first of equal keys, which equal_range finds and find need not.
    const auto [found, end] = m_context.GetServerTrailingMetadata().equal_range(toStringRef(key));
    if (found == end)
    {
        return std::nullopt;
    }
    return toStringView(found->second);
}

::grpc::ClientContext& GrpcClientCall::getContext() noexcept
{
    return m_context;
}

uint64_t GrpcClientCall::getConnectionId() const noexcept
{
    return m_connectionId;
}

bool GrpcClientCall::markSent() noexcept
{
    return !m_sent.exchange(true);
}

GrpcServerCall::GrpcServerCall(::grpc::ServerContext& context) noexcept : m_context(context)
{
}

ovsim::RequestMetadata GrpcServerCall::getRequestMetadata(std::string_view key) const
{
    const auto [first, end] = m_context.client_metadata().equal_range(toStringRef(key));
    if (first == end)
    {
        return {};
    }
    return ovsim::RequestMetadata{ toStringView(first->second), static_cast<size_t>(std::distance(first, end)) };
}

std::chrono::system_clock::time_point GrpcServerCall::getDeadline() const noexcept
{
    return m_context.deadline();
}

bool GrpcServerCall::isCancelled() const noexcept
{
    return m_context.IsCancelled();
}

void GrpcServerCall::addTrailer(std::string_view key, std::string_view value)
{
    m_context.AddTrailingMetadata(std::string(key), std::string(value));
}

} // namespace grpc
} // namespace transport
} // namespace isaacsim
