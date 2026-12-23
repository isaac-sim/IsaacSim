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
 * @brief A connection to an OV Sim World State service over gRPC.
 * @details The connection names the protocol's generated messages only by the declarations of
 * isaacsim/protocol/ovsim/IWorldStateConnection.hpp, so this header exposes no protobuf or gRPC types.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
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
 * @brief Settings of a GrpcConnection.
 */
struct GrpcConnectionConfig
{
    /** @brief Address of the World State service, as `host:port` or any gRPC target. */
    std::string target;
};

/**
 * @class GrpcConnection
 * @brief A connection to an OV Sim World State service over gRPC.
 * @details The connection uses one unencrypted channel without message size limits, which connects on its first
 * call; connections to one target share a gRPC connection through gRPC's global subchannel pool. Each call must be
 * prepared by prepareCall() of the connection that sends it. Methods may be called concurrently from any thread.
 */
class ISAACSIM_TRANSPORT_GRPC_API GrpcConnection final : public protocol::ovsim::IWorldStateConnection
{
public:
    /**
     * @brief Create a connection.
     * @param[in] config Connection settings.
     * @return The connection, or StatusCode::eInvalidArgument for an empty target.
     */
    static common::interfaces::Result<std::shared_ptr<GrpcConnection>> create(GrpcConnectionConfig config);

    /**
     * @brief Destroy the connection; calls in flight must have returned.
     */
    ~GrpcConnection() override;

    GrpcConnection(const GrpcConnection&) = delete;
    GrpcConnection& operator=(const GrpcConnection&) = delete;

    /**
     * @brief Get the target the connection calls.
     * @return The target.
     */
    const std::string& getTarget() const noexcept;

    /**
     * @brief Get the features gRPC carries: all that the OV Sim clients need.
     * @return Every capability.
     */
    protocol::ovsim::Capabilities getCapabilities() const noexcept override;

    /**
     * @brief Create a gRPC call with a deadline and request metadata.
     * @param[in] options The call's settings.
     * @return The call.
     */
    std::unique_ptr<protocol::ovsim::IClientCall> prepareCall(protocol::ovsim::CallOptions options) override;

    /**
     * @brief Send a `ReadWorldState` call.
     * @param[in,out] call A call this connection prepared and that was not sent.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return How the call ended; CallCode::eInvalidArgument for a call another connection prepared, and
     * CallCode::eFailedPrecondition for a call sent before, neither of which is sent.
     */
    protocol::ovsim::CallStatus readWorldState(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) override;

    /**
     * @brief Send a `WriteWorldState` call.
     * @param[in,out] call A call this connection prepared and that was not sent.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return How the call ended; CallCode::eInvalidArgument for a call another connection prepared, and
     * CallCode::eFailedPrecondition for a call sent before, neither of which is sent.
     */
    protocol::ovsim::CallStatus writeWorldState(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) override;

    /**
     * @brief Send a `ReadSimulationTime` call.
     * @param[in,out] call A call this connection prepared and that was not sent.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return How the call ended; CallCode::eInvalidArgument for a call another connection prepared, and
     * CallCode::eFailedPrecondition for a call sent before, neither of which is sent.
     */
    protocol::ovsim::CallStatus readSimulationTime(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) override;

private:
    struct Impl;

    explicit GrpcConnection(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> m_impl;
};

} // namespace grpc
} // namespace transport
} // namespace isaacsim
