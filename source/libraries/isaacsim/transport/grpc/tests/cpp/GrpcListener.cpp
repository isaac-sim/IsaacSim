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

#include "ScriptedHandler.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace protocol = isaacsim::protocol::ovsim;
namespace transport = isaacsim::transport::grpc;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::StatusCode;
using protocol::CallCode;
using protocol::CallStatus;
using protocol::test::ScriptedHandler;

using namespace std::chrono_literals;

std::shared_ptr<transport::GrpcListener> createListener(transport::GrpcListenerConfig config = {})
{
    auto created = transport::GrpcListener::create(std::move(config));
    REQUIRE(created.hasValue());
    return std::move(created.getValue());
}

std::shared_ptr<transport::GrpcConnection> connectTo(const transport::GrpcListener& listener)
{
    auto created = transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(listener.getPort()) });
    REQUIRE(created.hasValue());
    return std::move(created.getValue());
}

/** @brief Send a ReadSimulationTime call that may wait up to 10 s. */
CallStatus readTime(transport::GrpcConnection& connection)
{
    auto call = connection.prepareCall(protocol::CallOptions{ std::chrono::system_clock::now() + 10s, {} });
    wire::ReadSimulationTimeResponse response;
    return connection.readSimulationTime(*call, wire::ReadSimulationTimeRequest(), response);
}

} // namespace

TEST_SUITE("isaacsim.transport.grpc.GrpcListener")
{
    TEST_CASE("A listener's limits are validated, and it carries every capability")
    {
        const auto created = [](auto change)
        {
            transport::GrpcListenerConfig config;
            change(config);
            return transport::GrpcListener::create(config);
        };
        using Config = transport::GrpcListenerConfig;
        CHECK_EQ(created([](Config& config) { config.maximumRequestBytes = 0; }).getError().code,
                 StatusCode::eInvalidArgument);
        CHECK_EQ(
            created([](Config& config) { config.maximumThreads = -1; }).getError().code, StatusCode::eInvalidArgument);
        // The address is bound only when the listener starts.
        const auto unbound = created([](Config& config) { config.address = "not an address"; });
        REQUIRE(unbound.hasValue());
        const auto capabilities = unbound.getValue()->getCapabilities();
        CHECK(capabilities.deadlines);
        CHECK(capabilities.cancellation);
        CHECK(capabilities.requestMetadata);
        CHECK(capabilities.trailingMetadata);
        CHECK(capabilities.errorDetails);
    }

    TEST_CASE("A listener on port 0 reports the port it bound, starts once, and shuts down harmlessly twice")
    {
        ScriptedHandler handler;
        const auto listener = createListener();
        CHECK_EQ(listener->getPort(), 0);
        // Shutting down a listener never started does nothing.
        listener->shutdown();
        REQUIRE(listener->start(handler).hasValue());
        CHECK_GT(listener->getPort(), 0);
        CHECK_EQ(listener->start(handler).getError().code, StatusCode::ePreconditionFailed);
        CHECK(readTime(*connectTo(*listener)).ok());
        listener->shutdown();
        listener->shutdown();
        // The listener keeps reporting the port it bound.
        CHECK_GT(listener->getPort(), 0);
    }

    TEST_CASE("A listener that cannot bind its address does not start")
    {
        ScriptedHandler handler;
        transport::GrpcListenerConfig config;
        config.address = "not an address";
        const auto unbound = createListener(config);
        const auto started = unbound->start(handler);
        REQUIRE_FALSE(started.hasValue());
        CHECK_EQ(started.getError().code, StatusCode::ePreconditionFailed);
        CHECK_EQ(started.getError().message, "Cannot listen on 'not an address'");
        CHECK_EQ(unbound->getPort(), 0);

        // Another listener's port is not shared.
        const auto first = createListener();
        REQUIRE(first->start(handler).hasValue());
        config.address = "127.0.0.1:" + std::to_string(first->getPort());
        const auto second = createListener(config);
        CHECK_EQ(second->start(handler).getError().code, StatusCode::ePreconditionFailed);
        CHECK(readTime(*connectTo(*first)).ok());
        // A start that failed may be tried again once the port is free.
        first->shutdown();
        REQUIRE(second->start(handler).hasValue());
        CHECK(readTime(*connectTo(*second)).ok());
    }

    TEST_CASE("Shutting down waits for dispatched calls, and later calls are not dispatched")
    {
        ScriptedHandler handler;
        std::promise<void> entered;
        std::atomic<bool> returned{ false };
        std::atomic<int> calls{ 0 };
        handler.time = [&](protocol::IServerCall& /*call*/, const wire::ReadSimulationTimeRequest& /*request*/,
                           wire::ReadSimulationTimeResponse& response)
        {
            if (calls++ == 0)
            {
                entered.set_value();
                std::this_thread::sleep_for(200ms);
            }
            response.set_simulation_time_ns(7);
            returned = true;
            return CallStatus{};
        };
        const auto listener = createListener();
        REQUIRE(listener->start(handler).hasValue());
        const auto connection = connectTo(*listener);
        auto inFlight = std::async(std::launch::async, [&] { return readTime(*connection); });
        REQUIRE_EQ(entered.get_future().wait_for(10s), std::future_status::ready);
        listener->shutdown();
        CHECK(returned);
        CHECK(inFlight.get().ok());
        CHECK_EQ(readTime(*connection).code, CallCode::eUnavailable);
        CHECK_EQ(calls.load(), 1);
    }

    TEST_CASE("A handler's exception ends its call with UNKNOWN")
    {
        ScriptedHandler handler;
        handler.time = [](protocol::IServerCall& /*call*/, const wire::ReadSimulationTimeRequest& /*request*/,
                          wire::ReadSimulationTimeResponse& /*response*/) -> CallStatus
        { throw std::runtime_error("broken"); };
        const auto listener = createListener();
        REQUIRE(listener->start(handler).hasValue());
        const auto status = readTime(*connectTo(*listener));
        CHECK_EQ(status.code, CallCode::eUnknown);
        CHECK_EQ(status.message, "Unexpected error in RPC handling");
    }

    TEST_CASE("Calls beyond the thread limit are refused while the limit is in use")
    {
        ScriptedHandler handler;
        std::promise<void> entered;
        std::promise<void> release;
        auto released = release.get_future().share();
        std::atomic<int> calls{ 0 };
        handler.time = [&](protocol::IServerCall& /*call*/, const wire::ReadSimulationTimeRequest& /*request*/,
                           wire::ReadSimulationTimeResponse& /*response*/)
        {
            if (calls++ == 0)
            {
                entered.set_value();
                released.wait_for(10s);
            }
            return CallStatus{};
        };
        transport::GrpcListenerConfig config;
        config.maximumThreads = 1;
        const auto listener = createListener(config);
        REQUIRE(listener->start(handler).hasValue());
        const auto connection = connectTo(*listener);
        auto busy = std::async(std::launch::async, [&] { return readTime(*connection); });
        REQUIRE_EQ(entered.get_future().wait_for(10s), std::future_status::ready);
        const auto refused = readTime(*connection);
        CHECK_EQ(refused.code, CallCode::eResourceExhausted);
        CHECK_FALSE(refused.messageTooLarge);
        release.set_value();
        CHECK(busy.get().ok());
    }
}
