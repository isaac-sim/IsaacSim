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
 * @brief A client's connection to an OV Sim World State service, independent of the backend that carries its calls.
 * @details The methods take the protocol's generated messages, which this header only declares: modules built with
 * this library define them.
 */

#pragma once

#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Export.h>
#include <isaacsim/protocol/ovsim/Messages.hpp>

#include <memory>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @class IWorldStateConnection
 * @brief A client's connection to an OV Sim World State service.
 * @details Each method sends one call that prepareCall() created, with the caller's request and response messages,
 * and blocks until the call ends. Methods may be called concurrently from any thread. Unstable until a second backend
 * exists.
 */
class ISAACSIM_PROTOCOL_OVSIM_API IWorldStateConnection
{
public:
    /**
     * @brief Destroy the connection.
     */
    virtual ~IWorldStateConnection();

    /**
     * @brief Get the features this connection's backend carries.
     * @return The capabilities.
     */
    virtual Capabilities getCapabilities() const noexcept = 0;

    /**
     * @brief Create a call to send once, with one of this connection's methods.
     * @param[in] options The call's deadline and request metadata.
     * @return The call; only the connection that created it may send it.
     */
    virtual std::unique_ptr<IClientCall> prepareCall(CallOptions options) = 0;

    /**
     * @brief Send a `ReadWorldState` call.
     * @param[in,out] call A call this connection prepared and has not sent; it holds the trailers afterwards.
     * @param[in] request The request.
     * @param[out] response The response, filled when the call succeeds.
     * @return How the call ended.
     */
    virtual CallStatus readWorldState(IClientCall& call,
                                      const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                                      nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) = 0;

    /**
     * @brief Send a `WriteWorldState` call.
     * @param[in,out] call A call this connection prepared and has not sent; it holds the trailers afterwards.
     * @param[in] request The request.
     * @param[out] response The response, filled when the call succeeds.
     * @return How the call ended.
     */
    virtual CallStatus writeWorldState(
        IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) = 0;

    /**
     * @brief Send a `ReadSimulationTime` call.
     * @param[in,out] call A call this connection prepared and has not sent; it holds the trailers afterwards.
     * @param[in] request The request.
     * @param[out] response The response, filled when the call succeeds.
     * @return How the call ended.
     */
    virtual CallStatus readSimulationTime(
        IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) = 0;
};

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
