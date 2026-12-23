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
 * @brief A server's listener, which accepts OV Sim World State calls and dispatches them to a handler, independent of
 * the backend that carries them.
 */

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Export.h>
#include <isaacsim/protocol/ovsim/Messages.hpp>

namespace isaacsim
{
namespace protocol
{
namespace ovsim
{

/**
 * @class IWorldStateHandler
 * @brief Serves the World State calls a listener dispatches.
 * @details A listener calls the methods concurrently from its own threads. Each method fills the response and returns
 * how the call ends; it should not throw, as the backend decides how an exception ends the call.
 */
class ISAACSIM_PROTOCOL_OVSIM_API IWorldStateHandler
{
public:
    /**
     * @brief Serve a `ReadWorldState` call.
     * @param[in,out] call The call: its request metadata, deadline and cancellation, and its trailers.
     * @param[in] request The request.
     * @param[out] response The response, sent when the call succeeds.
     * @return How the call ends.
     */
    virtual CallStatus readWorldState(IServerCall& call,
                                      const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
                                      nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) = 0;

    /**
     * @brief Serve a `WriteWorldState` call.
     * @param[in,out] call The call: its request metadata, deadline and cancellation, and its trailers.
     * @param[in] request The request.
     * @param[out] response The response, sent when the call succeeds.
     * @return How the call ends.
     */
    virtual CallStatus writeWorldState(
        IServerCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) = 0;

    /**
     * @brief Serve a `ReadSimulationTime` call.
     * @param[in,out] call The call: its request metadata, deadline and cancellation, and its trailers.
     * @param[in] request The request.
     * @param[out] response The response, sent when the call succeeds.
     * @return How the call ends.
     */
    virtual CallStatus readSimulationTime(
        IServerCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) = 0;

protected:
    ~IWorldStateHandler() = default;
};

/**
 * @class IWorldStateListener
 * @brief Accepts World State calls for one server and dispatches them to a handler.
 * @details A listener is used once: started once and shut down once. Methods may be called from any thread, but not
 * from a call the listener dispatches. Unstable until a second backend exists.
 */
class ISAACSIM_PROTOCOL_OVSIM_API IWorldStateListener
{
public:
    /**
     * @brief Destroy the listener.
     */
    virtual ~IWorldStateListener();

    /**
     * @brief Get the features this listener's backend carries.
     * @return The capabilities.
     */
    virtual Capabilities getCapabilities() const noexcept = 0;

    /**
     * @brief Start accepting calls and dispatching them to a handler.
     * @param[in] handler Serves the calls; it must outlive shutdown().
     * @return Success; or StatusCode::ePreconditionFailed if the listener was started before, or cannot accept calls,
     * as when its address cannot be bound.
     */
    virtual common::interfaces::Result<void> start(IWorldStateHandler& handler) = 0;

    /**
     * @brief Stop accepting calls, wait for every dispatched call to return, and drop the handler.
     * @details Blocks until the dispatched calls return. Later calls, and a call on a listener never started, have no
     * effect.
     */
    virtual void shutdown() = 0;
};

} // namespace ovsim
} // namespace protocol
} // namespace isaacsim
