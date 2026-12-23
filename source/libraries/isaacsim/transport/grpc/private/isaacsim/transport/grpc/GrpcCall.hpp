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
 * @brief The gRPC side of OV Sim calls: client and server calls over gRPC contexts, and status translation.
 */

#pragma once

#include <grpcpp/client_context.h>
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/transport/grpc/Export.h>
#include <isaacsim/transport/grpc/GrpcPlatform.hpp> // IWYU pragma: keep

#include <atomic>
#include <chrono>
#include <cstdint>
#include <optional>
#include <string_view>

namespace isaacsim
{
namespace transport
{
namespace grpc
{

/**
 * @brief The features gRPC carries, which every GrpcConnection and GrpcListener reports: all of them.
 */
inline constexpr protocol::ovsim::Capabilities g_kGrpcCapabilities = []
{
    protocol::ovsim::Capabilities capabilities;
    capabilities.deadlines = true;
    capabilities.cancellation = true;
    capabilities.requestMetadata = true;
    capabilities.trailingMetadata = true;
    capabilities.errorDetails = true;
    return capabilities;
}();

/**
 * @brief Translate a gRPC status to a call status.
 * @details The codes are numbered alike. The status is CallStatus::messageTooLarge when gRPC refused a message over
 * its size limit: CallCode::eResourceExhausted with "larger than max" in the message.
 * @param[in] status The gRPC status.
 * @return The call status, with the message and error details.
 */
ISAACSIM_TRANSPORT_GRPC_API protocol::ovsim::CallStatus toCallStatus(const ::grpc::Status& status);

/**
 * @brief Translate a call status to a gRPC status.
 * @details A code translates to the gRPC code of its number; a code outside gRPC's canonical codes translates to
 * `UNKNOWN`.
 * @param[in] status The call status.
 * @return The gRPC status, with the code, message and error details.
 */
ISAACSIM_TRANSPORT_GRPC_API ::grpc::Status toGrpcStatus(const protocol::ovsim::CallStatus& status);

/**
 * @class GrpcClientCall
 * @brief A client call over a gRPC client context.
 */
class ISAACSIM_TRANSPORT_GRPC_API GrpcClientCall final : public protocol::ovsim::IClientCall
{
public:
    /**
     * @brief Create a call with a deadline and request metadata.
     * @param[in] options The call's settings; a deadline of `time_point::max()` sets none.
     * @param[in] connectionId Identity of the connection that prepared the call and alone may send it. Each
     * GrpcConnection of the process has its own identity, never 0 and never reused, so a call outliving its connection
     * cannot pass for a later connection's call.
     */
    GrpcClientCall(protocol::ovsim::CallOptions options, uint64_t connectionId);

    /**
     * @brief Destroy the call.
     */
    ~GrpcClientCall() override;

    GrpcClientCall(const GrpcClientCall&) = delete;
    GrpcClientCall& operator=(const GrpcClientCall&) = delete;

    /**
     * @brief Cancel the call with gRPC's TryCancel(), from any thread.
     */
    void cancel() noexcept override;

    /**
     * @brief Get a trailing metadata value of the finished call.
     * @param[in] key Metadata key.
     * @return The first value the server sent under @p key, or no value; it stays valid while this call lives.
     */
    std::optional<std::string_view> getTrailer(std::string_view key) const override;

    /**
     * @brief Get the gRPC context to send the call with.
     * @return The context.
     */
    ::grpc::ClientContext& getContext() noexcept;

    /**
     * @brief Get the identity of the connection that prepared the call.
     * @return The identity the call was created with.
     */
    uint64_t getConnectionId() const noexcept;

    /**
     * @brief Mark the call sent, as gRPC sends a context only once.
     * @return True the first time; false once the call was sent.
     */
    bool markSent() noexcept;

private:
    ::grpc::ClientContext m_context;
    uint64_t m_connectionId;
    std::atomic<bool> m_sent{ false };
};

/**
 * @class GrpcServerCall
 * @brief A server call over the gRPC server context of a call gRPC dispatches; it lives while the handler runs.
 */
class ISAACSIM_TRANSPORT_GRPC_API GrpcServerCall final : public protocol::ovsim::IServerCall
{
public:
    /**
     * @brief Wrap a gRPC server context.
     * @param[in,out] context The context of the dispatched call; it must outlive this call.
     */
    explicit GrpcServerCall(::grpc::ServerContext& context) noexcept;

    /**
     * @brief Get the request metadata under a key, without copying it.
     * @param[in] key Metadata key.
     * @return The first value and the number of values; the value stays valid while the context lives.
     */
    protocol::ovsim::RequestMetadata getRequestMetadata(std::string_view key) const override;

    /**
     * @brief Get the caller's deadline.
     * @return The deadline, or `time_point::max()` when the caller set none.
     */
    std::chrono::system_clock::time_point getDeadline() const noexcept override;

    /**
     * @brief Whether the caller cancelled the call, or its deadline passed.
     * @return True once gRPC reports the call cancelled.
     */
    bool isCancelled() const noexcept override;

    /**
     * @brief Add trailing metadata to the call's answer.
     * @param[in] key Metadata key; a key that ends in `-bin` carries bytes.
     * @param[in] value Metadata value.
     */
    void addTrailer(std::string_view key, std::string_view value) override;

private:
    ::grpc::ServerContext& m_context;
};

} // namespace grpc
} // namespace transport
} // namespace isaacsim
