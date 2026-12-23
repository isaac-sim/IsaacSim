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

#include <grpc/impl/channel_arg_names.h>
#include <grpcpp/resource_quota.h>
#include <grpcpp/security/server_credentials.h>
#include <grpcpp/server.h>
#include <grpcpp/server_builder.h>
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/transport/grpc/GrpcCall.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/transport/grpc/GrpcPlatform.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <atomic>
#include <limits>
#include <memory>
#include <mutex>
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
 * @brief Dispatches gRPC's World State calls to a handler, with gRPC's own request and response messages.
 * @details An exception the handler throws reaches gRPC, which ends the call with UNKNOWN.
 */
class Dispatcher final : public wire::WorldStateService::Service
{
public:
    explicit Dispatcher(ovsim::IWorldStateHandler& handler) : m_handler(handler)
    {
    }

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const wire::ReadWorldStateRequest* request,
                                  wire::ReadWorldStateResponse* response) override
    {
        GrpcServerCall call(*context);
        return toGrpcStatus(m_handler.readWorldState(call, *request, *response));
    }

    ::grpc::Status WriteWorldState(::grpc::ServerContext* context,
                                   const wire::WriteWorldStateRequest* request,
                                   wire::WriteWorldStateResponse* response) override
    {
        GrpcServerCall call(*context);
        return toGrpcStatus(m_handler.writeWorldState(call, *request, *response));
    }

    ::grpc::Status ReadSimulationTime(::grpc::ServerContext* context,
                                      const wire::ReadSimulationTimeRequest* request,
                                      wire::ReadSimulationTimeResponse* response) override
    {
        GrpcServerCall call(*context);
        return toGrpcStatus(m_handler.readSimulationTime(call, *request, *response));
    }

private:
    ovsim::IWorldStateHandler& m_handler;
};

} // namespace

struct GrpcListener::Impl
{
    GrpcListenerConfig config;
    /** @brief Serializes start() and shutdown(). */
    std::mutex mutex;
    /** @brief Whether start() succeeded; a start that failed may be tried again. */
    bool started = false;
    std::atomic<int> port{ 0 };
    /** @brief Registered with the server, so it lives until the server is destroyed. */
    std::unique_ptr<Dispatcher> dispatcher;
    std::unique_ptr<::grpc::Server> server;
};

GrpcListener::GrpcListener(std::unique_ptr<Impl> impl) : m_impl(std::move(impl))
{
}

GrpcListener::~GrpcListener()
{
    shutdown();
}

interfaces::Result<std::shared_ptr<GrpcListener>> GrpcListener::create(GrpcListenerConfig config)
{
    if (config.maximumRequestBytes <= 0 || config.maximumThreads <= 0)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument, "The request size and thread limits must be positive", {} });
    }
    auto impl = std::make_unique<Impl>();
    impl->config = std::move(config);
    return std::shared_ptr<GrpcListener>(new GrpcListener(std::move(impl)));
}

int GrpcListener::getPort() const noexcept
{
    return m_impl->port.load();
}

ovsim::Capabilities GrpcListener::getCapabilities() const noexcept
{
    return g_kGrpcCapabilities;
}

interfaces::Result<void> GrpcListener::start(ovsim::IWorldStateHandler& handler)
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->started)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "The listener was started before", {} });
    }
    const auto& config = m_impl->config;
    auto dispatcher = std::make_unique<Dispatcher>(handler);
    int port = 0;
    ::grpc::ServerBuilder builder;
    builder.AddListeningPort(config.address, ::grpc::InsecureServerCredentials(), &port);
    builder.SetMaxReceiveMessageSize(config.maximumRequestBytes);
    builder.SetMaxSendMessageSize(-1);
    // gRPC shares a port between servers by default, which would split clients between two simulations.
    builder.AddChannelArgument(GRPC_ARG_ALLOW_REUSEPORT, 0);
    ::grpc::ResourceQuota quota("isaacsim-world-state");
    // gRPC counts its polling thread against the quota, besides the threads that serve requests.
    quota.SetMaxThreads(config.maximumThreads < std::numeric_limits<int>::max() ? config.maximumThreads + 1 :
                                                                                  config.maximumThreads);
    builder.SetResourceQuota(quota);
    builder.RegisterService(dispatcher.get());
    auto server = builder.BuildAndStart();
    if (!server || port == 0)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::ePreconditionFailed, "Cannot listen on '" + config.address + "'", {} });
    }
    m_impl->started = true;
    m_impl->dispatcher = std::move(dispatcher);
    m_impl->server = std::move(server);
    m_impl->port = port;
    return {};
}

void GrpcListener::shutdown()
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (!m_impl->server)
    {
        return;
    }
    m_impl->server->Shutdown();
    m_impl->server->Wait();
    // The server goes before the service it dispatches to, and with the service the handler.
    m_impl->server.reset();
    m_impl->dispatcher.reset();
}

} // namespace grpc
} // namespace transport
} // namespace isaacsim
