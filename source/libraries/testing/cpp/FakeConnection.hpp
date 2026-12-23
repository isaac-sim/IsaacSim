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

#pragma once

#include "FakeClientCall.hpp"

#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>

#include <atomic>
#include <memory>
#include <utility>

namespace isaacsim
{
namespace testing
{

/**
 * @class FakeConnection
 * @brief A connection that counts the calls OV Sim client code sends, and forwards them to another connection.
 * @details Without a connection to forward to, every call ends with CallCode::eUnavailable, as an unreachable
 * service's would. The capabilities it reports are the test's to change. Methods may be called from any thread.
 */
class FakeConnection final : public protocol::ovsim::IWorldStateConnection
{
public:
    /**
     * @brief Create a connection that forwards to @p forwarded.
     * @param[in] forwarded Connection that sends the calls, or null to end each with CallCode::eUnavailable.
     */
    explicit FakeConnection(std::shared_ptr<protocol::ovsim::IWorldStateConnection> forwarded = nullptr)
        : m_forwarded(std::move(forwarded))
    {
    }

    /**
     * @brief Get the capabilities the test set; all of them by default.
     * @return The capabilities.
     */
    protocol::ovsim::Capabilities getCapabilities() const noexcept override
    {
        return capabilities;
    }

    /**
     * @brief Count a prepared call, and prepare it on the forwarded connection.
     * @param[in] options The call's deadline and request metadata.
     * @return The forwarded connection's call, or a call without trailers.
     */
    std::unique_ptr<protocol::ovsim::IClientCall> prepareCall(protocol::ovsim::CallOptions options) override
    {
        ++prepared;
        if (m_forwarded)
        {
            return m_forwarded->prepareCall(std::move(options));
        }
        return std::make_unique<FakeClientCall>();
    }

    /**
     * @brief Count a `ReadWorldState` call, and send it on the forwarded connection.
     * @param[in,out] call A call this connection prepared.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return The forwarded call's status, or CallCode::eUnavailable.
     */
    protocol::ovsim::CallStatus readWorldState(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) override
    {
        ++reads;
        return m_forwarded ? m_forwarded->readWorldState(call, request, response) : _unavailable();
    }

    /**
     * @brief Count a `WriteWorldState` call, and send it on the forwarded connection.
     * @param[in,out] call A call this connection prepared.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return The forwarded call's status, or CallCode::eUnavailable.
     */
    protocol::ovsim::CallStatus writeWorldState(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) override
    {
        ++writes;
        return m_forwarded ? m_forwarded->writeWorldState(call, request, response) : _unavailable();
    }

    /**
     * @brief Count a `ReadSimulationTime` call, and send it on the forwarded connection.
     * @param[in,out] call A call this connection prepared.
     * @param[in] request The request.
     * @param[out] response The response.
     * @return The forwarded call's status, or CallCode::eUnavailable.
     */
    protocol::ovsim::CallStatus readSimulationTime(
        protocol::ovsim::IClientCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) override
    {
        ++timeReads;
        return m_forwarded ? m_forwarded->readSimulationTime(call, request, response) : _unavailable();
    }

    /** @brief The capabilities getCapabilities() reports. */
    protocol::ovsim::Capabilities capabilities{ true, true, true, true, true };
    /** @brief Calls prepared. */
    std::atomic<int> prepared{ 0 };
    /** @brief `ReadWorldState` calls sent. */
    std::atomic<int> reads{ 0 };
    /** @brief `WriteWorldState` calls sent. */
    std::atomic<int> writes{ 0 };
    /** @brief `ReadSimulationTime` calls sent. */
    std::atomic<int> timeReads{ 0 };

private:
    static protocol::ovsim::CallStatus _unavailable()
    {
        protocol::ovsim::CallStatus status;
        status.code = protocol::ovsim::CallCode::eUnavailable;
        status.message = "The fake connection forwards to no service";
        return status;
    }

    std::shared_ptr<protocol::ovsim::IWorldStateConnection> m_forwarded;
};

} // namespace testing
} // namespace isaacsim
