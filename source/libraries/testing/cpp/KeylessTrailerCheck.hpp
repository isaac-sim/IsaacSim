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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>

namespace isaacsim
{
namespace testing
{

/**
 * @class KeylessTrailerCheck
 * @brief A listener that wraps another and checks every call a server answers through it: a request that does not opt
 * in to a rows read from the host's context, with `isaacsim-host-context: 1` and `isaacsim-read-rows: 1` on a
 * plain-route `ReadWorldState`, must get no trailer that only an opted-in reply may carry, except one status details
 * trailer on a plain-route `ReadWorldState` or `WriteWorldState`, or a `ReadSimulationTime`, which always takes the
 * plain route, which the server serves through the host's context, and on a participant's run barrier read, which
 * reads the run's mapping through it.
 * @details Give it to a server in place of the wrapped listener, and check violations() once the calls are done; it
 * reports the first violation.
 */
class KeylessTrailerCheck final : public protocol::ovsim::IWorldStateListener, public protocol::ovsim::IWorldStateHandler
{
public:
    /**
     * @brief Wrap a listener.
     * @param[in] inner The listener that accepts the calls.
     */
    explicit KeylessTrailerCheck(std::shared_ptr<protocol::ovsim::IWorldStateListener> inner)
        : m_inner(std::move(inner))
    {
    }

    /**
     * @brief Get the first violation found.
     * @return A description of it: the RPC and the trailer; empty when none was found.
     */
    std::string violations() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_violation;
    }

    /**
     * @brief Get how many calls that did not opt in were checked.
     * @return The number of calls.
     */
    size_t checkedCalls() const noexcept
    {
        return m_checked.load();
    }

    protocol::ovsim::Capabilities getCapabilities() const noexcept override
    {
        return m_inner->getCapabilities();
    }

    common::interfaces::Result<void> start(protocol::ovsim::IWorldStateHandler& handler) override
    {
        m_handler = &handler;
        return m_inner->start(*this);
    }

    void shutdown() override
    {
        m_inner->shutdown();
    }

    protocol::ovsim::CallStatus readWorldState(
        protocol::ovsim::IServerCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response) override
    {
        Checked checked(*this, call, "ReadWorldState");
        return m_handler->readWorldState(checked, request, response);
    }

    protocol::ovsim::CallStatus writeWorldState(
        protocol::ovsim::IServerCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse& response) override
    {
        Checked checked(*this, call, "WriteWorldState");
        return m_handler->writeWorldState(checked, request, response);
    }

    protocol::ovsim::CallStatus readSimulationTime(
        protocol::ovsim::IServerCall& call,
        const nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeRequest& request,
        nvidia::omniverse::simulation::worldstate::v1::ReadSimulationTimeResponse& response) override
    {
        Checked checked(*this, call, "ReadSimulationTime");
        return m_handler->readSimulationTime(checked, request, response);
    }

private:
    /** @brief A call as the server sees it, whose trailers are checked when its request did not opt in. */
    class Checked final : public protocol::ovsim::IServerCall
    {
    public:
        Checked(KeylessTrailerCheck& owner, protocol::ovsim::IServerCall& call, std::string_view rpc)
            : m_owner(owner), m_call(call), m_rpc(rpc)
        {
            // Only a rows read that carries both keys, each once, set to `1`, opts in.
            const auto optIn = call.getRequestMetadata(protocol::ovsim::g_kHostContextMetadata);
            const auto rows = call.getRequestMetadata(protocol::ovsim::g_kReadRowsMetadata);
            const bool plainRoute = call.getRequestMetadata(protocol::ovsim::g_kParticipantIdMetadata).count == 0;
            m_keyless = !(plainRoute && rpc == "ReadWorldState" && optIn.count == 1 &&
                          optIn.first == protocol::ovsim::g_kHostContextRequest && rows.count == 1 &&
                          rows.first == protocol::ovsim::g_kReadRowsRequest);
            // ReadSimulationTime goes through the context too, so a refusal of it names why, such as run_retired; it
            // takes the plain route whatever participant metadata it carries. So does a participant's run barrier
            // read, which opens with one `isaac-component-run-barrier: 1` entry.
            const auto barrier = call.getRequestMetadata(protocol::ovsim::g_kRunBarrierMetadata);
            const bool opensBarrier =
                !plainRoute && rpc == "ReadWorldState" && barrier.count == 1 && barrier.first == "1";
            const bool throughContext =
                rpc == "ReadSimulationTime" || (plainRoute && (rpc == "ReadWorldState" || rpc == "WriteWorldState"));
            m_detailsAllowed = throughContext || opensBarrier ? 1 : 0;
            if (m_keyless)
            {
                ++m_owner.m_checked;
            }
        }

        protocol::ovsim::RequestMetadata getRequestMetadata(std::string_view key) const override
        {
            return m_call.getRequestMetadata(key);
        }

        std::chrono::system_clock::time_point getDeadline() const noexcept override
        {
            return m_call.getDeadline();
        }

        bool isCancelled() const noexcept override
        {
            return m_call.isCancelled();
        }

        void addTrailer(std::string_view key, std::string_view value) override
        {
            const bool details = key == protocol::ovsim::g_kStatusDetailsMetadata;
            if (m_keyless && (key == protocol::ovsim::g_kHostContextMetadata ||
                              key == protocol::ovsim::g_kTableTimeMetadata || (details && m_detailsAllowed-- <= 0)))
            {
                std::lock_guard<std::mutex> lock(m_owner.m_mutex);
                if (m_owner.m_violation.empty())
                {
                    m_owner.m_violation = std::string(m_rpc) + " without the opt-in answered " + std::string(key) +
                                          ": " + std::string(value);
                }
            }
            m_call.addTrailer(key, value);
        }

    private:
        KeylessTrailerCheck& m_owner;
        protocol::ovsim::IServerCall& m_call;
        std::string_view m_rpc;
        bool m_keyless = false;
        /** @brief Status details trailers a keyless reply may still carry. */
        int m_detailsAllowed = 0;
    };

    std::shared_ptr<protocol::ovsim::IWorldStateListener> m_inner;
    protocol::ovsim::IWorldStateHandler* m_handler = nullptr;
    mutable std::mutex m_mutex;
    std::string m_violation;
    std::atomic<size_t> m_checked{ 0 };
};

} // namespace testing
} // namespace isaacsim
