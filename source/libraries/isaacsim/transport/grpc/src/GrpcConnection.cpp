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

#include <grpcpp/channel.h>
#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <grpcpp/security/credentials.h>
#include <grpcpp/support/channel_arguments.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/transport/grpc/GrpcCall.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcPlatform.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>

namespace isaacsim
{
namespace transport
{
namespace grpc
{

namespace ovsim = protocol::ovsim;

namespace
{

namespace interfaces = common::interfaces;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

/**
 * @brief Send a call that the connection of identity @p connectionId prepared and that was not sent, or refuse it:
 * CallCode::eInvalidArgument for a call another connection prepared, and CallCode::eFailedPrecondition for one sent
 * before.
 */
template <class Send>
ovsim::CallStatus sendOnce(uint64_t connectionId, ovsim::IClientCall& call, Send&& send)
{
    auto* grpcCall = dynamic_cast<GrpcClientCall*>(&call);
    if (!grpcCall)
    {
        return ovsim::CallStatus{
            ovsim::CallCode::eInvalidArgument, "The call was not prepared by a GrpcConnection", {}, false
        };
    }
    if (grpcCall->getConnectionId() != connectionId)
    {
        return ovsim::CallStatus{
            ovsim::CallCode::eInvalidArgument, "The call was prepared by a different GrpcConnection", {}, false
        };
    }
    if (!grpcCall->markSent())
    {
        return ovsim::CallStatus{ ovsim::CallCode::eFailedPrecondition, "The call was sent before", {}, false };
    }
    return toCallStatus(send(grpcCall->getContext()));
}

/**
 * @brief Create the channel of a connection: unencrypted and without message size limits.
 * @details Every connection creates its channel with the same arguments, so connections to one target share a gRPC
 * connection through gRPC's global subchannel pool.
 */
std::shared_ptr<::grpc::Channel> createChannel(const std::string& target)
{
    ::grpc::ChannelArguments arguments;
    arguments.SetMaxReceiveMessageSize(-1);
    arguments.SetMaxSendMessageSize(-1);
    return ::grpc::CreateCustomChannel(target, ::grpc::InsecureChannelCredentials(), arguments);
}

/**
 * @brief The identity of the most recent connection; a connection's address can be reused after it is destroyed, an
 * identity cannot.
 */
std::atomic<uint64_t> g_lastConnectionId{ 0 };

} // namespace

struct GrpcConnection::Impl
{
    std::string target;
    std::unique_ptr<wire::WorldStateService::Stub> stub;
    uint64_t id = 0; ///< Identity that the calls this connection prepares carry.
};

GrpcConnection::GrpcConnection(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

GrpcConnection::~GrpcConnection() = default;

interfaces::Result<std::shared_ptr<GrpcConnection>> GrpcConnection::create(GrpcConnectionConfig config)
{
    if (config.target.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The target must not be empty", {} });
    }
    auto impl = std::make_unique<Impl>();
    impl->target = std::move(config.target);
    impl->stub = wire::WorldStateService::NewStub(createChannel(impl->target));
    impl->id = ++g_lastConnectionId;
    return std::shared_ptr<GrpcConnection>(new GrpcConnection(std::move(impl)));
}

const std::string& GrpcConnection::getTarget() const noexcept
{
    return m_impl->target;
}

ovsim::Capabilities GrpcConnection::getCapabilities() const noexcept
{
    return g_kGrpcCapabilities;
}

std::unique_ptr<ovsim::IClientCall> GrpcConnection::prepareCall(ovsim::CallOptions options)
{
    return std::make_unique<GrpcClientCall>(std::move(options), m_impl->id);
}

ovsim::CallStatus GrpcConnection::readWorldState(ovsim::IClientCall& call,
                                                 const wire::ReadWorldStateRequest& request,
                                                 wire::ReadWorldStateResponse& response)
{
    return sendOnce(m_impl->id, call,
                    [&](::grpc::ClientContext& context)
                    { return m_impl->stub->ReadWorldState(&context, request, &response); });
}

ovsim::CallStatus GrpcConnection::writeWorldState(ovsim::IClientCall& call,
                                                  const wire::WriteWorldStateRequest& request,
                                                  wire::WriteWorldStateResponse& response)
{
    return sendOnce(m_impl->id, call,
                    [&](::grpc::ClientContext& context)
                    { return m_impl->stub->WriteWorldState(&context, request, &response); });
}

ovsim::CallStatus GrpcConnection::readSimulationTime(ovsim::IClientCall& call,
                                                     const wire::ReadSimulationTimeRequest& request,
                                                     wire::ReadSimulationTimeResponse& response)
{
    return sendOnce(m_impl->id, call,
                    [&](::grpc::ClientContext& context)
                    { return m_impl->stub->ReadSimulationTime(&context, request, &response); });
}

} // namespace grpc
} // namespace transport
} // namespace isaacsim
