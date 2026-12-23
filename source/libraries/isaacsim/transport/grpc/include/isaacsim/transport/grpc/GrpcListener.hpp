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
 * @brief A listener that accepts OV Sim World State calls over gRPC.
 * @details The listener names the protocol's generated messages only by the declarations of
 * isaacsim/protocol/ovsim/IWorldStateListener.hpp, so this header exposes no protobuf or gRPC types.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/transport/grpc/Export.h>

#include <memory>
#include <string>

namespace isaacsim
{
namespace transport
{
namespace grpc
{

/**
 * @brief Settings of a GrpcListener.
 */
struct GrpcListenerConfig
{
    /** @brief Address to listen on, as `host:port`; port 0 selects a free port. */
    std::string address = "127.0.0.1:0";

    /** @brief Largest request the listener accepts, in bytes. Must be positive. Responses are not limited. */
    int maximumRequestBytes = 64 * 1024 * 1024;

    /**
     * @brief Most calls served at once; later calls fail with CallCode::eResourceExhausted until one finishes. Must
     * be positive.
     */
    int maximumThreads = 16;
};

/**
 * @class GrpcListener
 * @brief Accepts OV Sim World State calls over gRPC, on an unencrypted port that no other server shares.
 * @details The listener binds its address when it starts. It dispatches each call on one of gRPC's threads, with
 * gRPC's own request and response messages. An exception a handler throws ends its call with UNKNOWN. Methods may be
 * called from any thread, but not from a call the listener dispatches.
 */
class ISAACSIM_TRANSPORT_GRPC_API GrpcListener final : public protocol::ovsim::IWorldStateListener
{
public:
    /**
     * @brief Create a listener; it binds its address when it starts.
     * @param[in] config Listener settings.
     * @return The listener, or StatusCode::eInvalidArgument for a request size or thread limit that is not positive.
     */
    static common::interfaces::Result<std::shared_ptr<GrpcListener>> create(GrpcListenerConfig config);

    /**
     * @brief Shut the listener down, as shutdown() does.
     */
    ~GrpcListener() override;

    GrpcListener(const GrpcListener&) = delete;
    GrpcListener& operator=(const GrpcListener&) = delete;

    /**
     * @brief Get the port the listener bound.
     * @return The port, or 0 before the listener started.
     */
    int getPort() const noexcept;

    /**
     * @brief Get the features gRPC carries: all that the OV Sim server needs.
     * @return Every capability.
     */
    protocol::ovsim::Capabilities getCapabilities() const noexcept override;

    /**
     * @brief Bind the address and start dispatching calls to a handler.
     * @param[in] handler Serves the calls; it must outlive shutdown().
     * @return Success; or StatusCode::ePreconditionFailed if the listener started before, or its address cannot be
     * bound, including when another server uses its port. A start that failed may be tried again.
     */
    common::interfaces::Result<void> start(protocol::ovsim::IWorldStateHandler& handler) override;

    /**
     * @brief Stop accepting calls, wait for every dispatched call to return, and drop the handler.
     * @details Blocks until the dispatched calls return. Later calls, and a call on a listener never started, have no
     * effect.
     */
    void shutdown() override;

private:
    struct Impl;

    explicit GrpcListener(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> m_impl;
};

} // namespace grpc
} // namespace transport
} // namespace isaacsim
