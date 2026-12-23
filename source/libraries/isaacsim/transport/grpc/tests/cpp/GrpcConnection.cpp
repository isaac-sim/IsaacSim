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
#include <isaacsim/transport/grpc/GrpcCall.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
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

/** @brief A started loopback listener with a connection to it. */
struct Loopback
{
    explicit Loopback(transport::GrpcListenerConfig config = {})
    {
        auto created = transport::GrpcListener::create(std::move(config));
        REQUIRE(created.hasValue());
        listener = std::move(created.getValue());
        REQUIRE(listener->start(handler).hasValue());
        auto connected = transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(listener->getPort()) });
        REQUIRE(connected.hasValue());
        connection = std::move(connected.getValue());
    }

    ~Loopback()
    {
        listener->shutdown();
    }

    ScriptedHandler handler;
    std::shared_ptr<transport::GrpcListener> listener;
    std::shared_ptr<transport::GrpcConnection> connection;
};

/** @brief What a handler saw of one call's request metadata. */
struct SeenMetadata
{
    std::string first;
    size_t count = 0;
};

} // namespace

TEST_SUITE("isaacsim.transport.grpc.GrpcConnection")
{
    TEST_CASE("A connection needs a target and carries every capability")
    {
        CHECK_EQ(transport::GrpcConnection::create({}).getError().code, StatusCode::eInvalidArgument);
        const auto created = transport::GrpcConnection::create({ "127.0.0.1:1" });
        REQUIRE(created.hasValue());
        CHECK_EQ(created.getValue()->getTarget(), "127.0.0.1:1");
        const auto capabilities = created.getValue()->getCapabilities();
        CHECK(capabilities.deadlines);
        CHECK(capabilities.cancellation);
        CHECK(capabilities.requestMetadata);
        CHECK(capabilities.trailingMetadata);
        CHECK(capabilities.errorDetails);
    }

    TEST_CASE("Each call carries its messages, request metadata, deadline, trailers and status both ways")
    {
        Loopback loopback;
        SeenMetadata none;
        SeenMetadata one;
        SeenMetadata repeated;
        SeenMetadata binary;
        std::chrono::system_clock::time_point deadline;
        loopback.handler.read = [&](protocol::IServerCall& call, const wire::ReadWorldStateRequest& request,
                                    wire::ReadWorldStateResponse& response)
        {
            const auto seen = [&](std::string_view key)
            {
                const auto metadata = call.getRequestMetadata(key);
                return SeenMetadata{ std::string(metadata.first), metadata.count };
            };
            none = seen("absent");
            one = seen("one");
            repeated = seen("repeated");
            binary = seen("payload-bin");
            deadline = call.getDeadline();
            CHECK_FALSE(call.isCancelled());
            call.addTrailer("echo", request.simulation_id());
            call.addTrailer("payload-bin", std::string("\x00\xff", 2));
            call.addTrailer("repeated", "first");
            call.addTrailer("repeated", "second");
            response.set_iterator("page");
            return CallStatus{};
        };
        loopback.handler.write = [](protocol::IServerCall& call, const wire::WriteWorldStateRequest& request,
                                    wire::WriteWorldStateResponse& /*response*/)
        {
            call.addTrailer("echo", request.simulation_id());
            return CallStatus{ CallCode::eFailedPrecondition, "refused", std::string("\x0a\x00 detail", 9), false };
        };
        loopback.handler.time = [&](protocol::IServerCall& call, const wire::ReadSimulationTimeRequest& /*request*/,
                                    wire::ReadSimulationTimeResponse& response)
        {
            deadline = call.getDeadline();
            response.set_simulation_time_ns(42);
            return CallStatus{};
        };

        auto& connection = *loopback.connection;
        const auto sent = std::chrono::system_clock::now() + 30s;
        auto read = connection.prepareCall(protocol::CallOptions{ sent,
                                                                  { { "one", "1" },
                                                                    { "repeated", "first" },
                                                                    { "repeated", "second" },
                                                                    { "payload-bin", std::string("\x00\x01", 2) } } });
        wire::ReadWorldStateRequest readRequest;
        readRequest.set_simulation_id("sim");
        wire::ReadWorldStateResponse readResponse;
        const auto readStatus = connection.readWorldState(*read, readRequest, readResponse);
        CHECK(readStatus.ok());
        CHECK_EQ(readResponse.iterator(), "page");
        CHECK_EQ(none.count, 0);
        CHECK(none.first.empty());
        CHECK_EQ(one.count, 1);
        CHECK_EQ(one.first, "1");
        CHECK_EQ(repeated.count, 2);
        CHECK_EQ(repeated.first, "first");
        CHECK_EQ(binary.count, 1);
        CHECK_EQ(binary.first, std::string("\x00\x01", 2));
        // The deadline travels as a timeout, so the server's is close to the client's.
        CHECK_LE(std::chrono::abs(deadline - sent), 1s);
        CHECK_EQ(read->getTrailer("echo"), "sim");
        CHECK_EQ(read->getTrailer("payload-bin"), std::string_view("\x00\xff", 2));
        CHECK_FALSE(read->getTrailer("absent"));
        // A repeated trailer answers its first value.
        CHECK_EQ(read->getTrailer("repeated"), "first");

        auto write = connection.prepareCall({});
        wire::WriteWorldStateRequest writeRequest;
        writeRequest.set_simulation_id("other");
        wire::WriteWorldStateResponse writeResponse;
        const auto writeStatus = connection.writeWorldState(*write, writeRequest, writeResponse);
        CHECK_EQ(writeStatus.code, CallCode::eFailedPrecondition);
        CHECK_EQ(writeStatus.message, "refused");
        CHECK_EQ(writeStatus.details, std::string("\x0a\x00 detail", 9));
        CHECK_FALSE(writeStatus.messageTooLarge);
        // Trailers come with a failure too.
        CHECK_EQ(write->getTrailer("echo"), "other");

        auto time = connection.prepareCall({});
        wire::ReadSimulationTimeResponse timeResponse;
        CHECK(connection.readSimulationTime(*time, wire::ReadSimulationTimeRequest(), timeResponse).ok());
        CHECK_EQ(timeResponse.simulation_time_ns(), 42);
        // A call without a deadline has none on the server.
        CHECK_EQ(deadline, std::chrono::system_clock::time_point::max());
    }

    TEST_CASE("A call's deadline ends it on both sides")
    {
        Loopback loopback;
        std::atomic<bool> cancelled{ false };
        loopback.handler.time = [&](protocol::IServerCall& call, const wire::ReadSimulationTimeRequest& /*request*/,
                                    wire::ReadSimulationTimeResponse& /*response*/)
        {
            const auto until = std::chrono::steady_clock::now() + 10s;
            while (!call.isCancelled() && std::chrono::steady_clock::now() < until)
            {
                std::this_thread::sleep_for(1ms);
            }
            cancelled = call.isCancelled();
            return CallStatus{};
        };
        auto call =
            loopback.connection->prepareCall(protocol::CallOptions{ std::chrono::system_clock::now() + 200ms, {} });
        wire::ReadSimulationTimeResponse response;
        const auto status = loopback.connection->readSimulationTime(*call, wire::ReadSimulationTimeRequest(), response);
        CHECK_EQ(status.code, CallCode::eDeadlineExceeded);
        loopback.listener->shutdown();
        CHECK(cancelled);
    }

    TEST_CASE("Cancelling a call ends it, in flight or before it is sent")
    {
        Loopback loopback;
        std::promise<void> entered;
        std::atomic<bool> cancelled{ false };
        loopback.handler.read = [&](protocol::IServerCall& call, const wire::ReadWorldStateRequest& /*request*/,
                                    wire::ReadWorldStateResponse& /*response*/)
        {
            entered.set_value();
            const auto until = std::chrono::steady_clock::now() + 10s;
            while (!call.isCancelled() && std::chrono::steady_clock::now() < until)
            {
                std::this_thread::sleep_for(1ms);
            }
            cancelled = call.isCancelled();
            return CallStatus{};
        };
        auto call = loopback.connection->prepareCall({});
        auto finished =
            std::async(std::launch::async,
                       [&]
                       {
                           wire::ReadWorldStateResponse response;
                           return loopback.connection->readWorldState(*call, wire::ReadWorldStateRequest(), response);
                       });
        REQUIRE_EQ(entered.get_future().wait_for(10s), std::future_status::ready);
        call->cancel();
        CHECK_EQ(finished.get().code, CallCode::eCancelled);
        loopback.listener->shutdown();
        CHECK(cancelled);

        // A call cancelled before it is sent ends cancelled without reaching the server.
        Loopback other;
        std::atomic<int> reached{ 0 };
        other.handler.write = [&](protocol::IServerCall& /*call*/, const wire::WriteWorldStateRequest& /*request*/,
                                  wire::WriteWorldStateResponse& /*response*/)
        {
            ++reached;
            return CallStatus{};
        };
        auto early = other.connection->prepareCall({});
        early->cancel();
        wire::WriteWorldStateResponse response;
        CHECK_EQ(other.connection->writeWorldState(*early, wire::WriteWorldStateRequest(), response).code,
                 CallCode::eCancelled);
        other.listener->shutdown();
        CHECK_EQ(reached.load(), 0);
    }

    TEST_CASE("A request over the listener's size limit is too large to send again")
    {
        transport::GrpcListenerConfig config;
        config.maximumRequestBytes = 1024;
        Loopback loopback(config);
        auto call = loopback.connection->prepareCall({});
        wire::WriteWorldStateRequest request;
        request.set_simulation_id(std::string(4096, 's'));
        wire::WriteWorldStateResponse response;
        const auto status = loopback.connection->writeWorldState(*call, request, response);
        CHECK_EQ(status.code, CallCode::eResourceExhausted);
        CHECK(status.messageTooLarge);

        // A request within the limit is served.
        auto small = loopback.connection->prepareCall({});
        request.set_simulation_id("sim");
        CHECK(loopback.connection->writeWorldState(*small, request, response).ok());
    }

    TEST_CASE("A call to an address nobody serves is unavailable")
    {
        // Bind and release a port, so nothing listens on it.
        int port = 0;
        {
            Loopback released;
            port = released.listener->getPort();
        }
        const auto connection = transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(port) });
        REQUIRE(connection.hasValue());
        auto call =
            connection.getValue()->prepareCall(protocol::CallOptions{ std::chrono::system_clock::now() + 5s, {} });
        wire::ReadSimulationTimeResponse response;
        const auto status = connection.getValue()->readSimulationTime(*call, wire::ReadSimulationTimeRequest(), response);
        CHECK_EQ(status.code, CallCode::eUnavailable);
        CHECK_FALSE(status.messageTooLarge);
    }

    TEST_CASE("A connection sends only calls it prepared, and each once")
    {
        Loopback loopback;
        std::atomic<int> reached{ 0 };
        loopback.handler.time = [&](protocol::IServerCall& /*call*/, const wire::ReadSimulationTimeRequest& /*request*/,
                                    wire::ReadSimulationTimeResponse& /*response*/)
        {
            ++reached;
            return CallStatus{};
        };
        auto& connection = *loopback.connection;
        wire::ReadSimulationTimeResponse response;
        auto call = connection.prepareCall({});
        CHECK(connection.readSimulationTime(*call, wire::ReadSimulationTimeRequest(), response).ok());
        const auto again = connection.readSimulationTime(*call, wire::ReadSimulationTimeRequest(), response);
        CHECK_EQ(again.code, CallCode::eFailedPrecondition);
        CHECK_EQ(again.message, "The call was sent before");

        /** A call that another backend prepared. */
        class ForeignCall final : public protocol::IClientCall
        {
        public:
            void cancel() noexcept override
            {
            }
            std::optional<std::string_view> getTrailer(std::string_view /*key*/) const override
            {
                return std::nullopt;
            }
        };
        ForeignCall foreign;
        wire::ReadWorldStateResponse readResponse;
        CHECK_EQ(connection.readWorldState(foreign, wire::ReadWorldStateRequest(), readResponse).code,
                 CallCode::eInvalidArgument);
        wire::WriteWorldStateResponse writeResponse;
        CHECK_EQ(connection.writeWorldState(foreign, wire::WriteWorldStateRequest(), writeResponse).code,
                 CallCode::eInvalidArgument);
        CHECK_EQ(connection.readSimulationTime(foreign, wire::ReadSimulationTimeRequest(), response).code,
                 CallCode::eInvalidArgument);

        // A call another GrpcConnection to the same service prepared is refused unsent, and its own connection can
        // still send it.
        auto other = transport::GrpcConnection::create({ connection.getTarget() });
        REQUIRE(other.hasValue());
        auto otherCall = other.getValue()->prepareCall({});
        const auto refusedRead = connection.readWorldState(*otherCall, wire::ReadWorldStateRequest(), readResponse);
        CHECK_EQ(refusedRead.code, CallCode::eInvalidArgument);
        CHECK_EQ(refusedRead.message, "The call was prepared by a different GrpcConnection");
        CHECK_EQ(connection.writeWorldState(*otherCall, wire::WriteWorldStateRequest(), writeResponse).code,
                 CallCode::eInvalidArgument);
        CHECK_EQ(connection.readSimulationTime(*otherCall, wire::ReadSimulationTimeRequest(), response).code,
                 CallCode::eInvalidArgument);
        CHECK_EQ(reached.load(), 1);
        CHECK(other.getValue()->readSimulationTime(*otherCall, wire::ReadSimulationTimeRequest(), response).ok());
        CHECK_EQ(reached.load(), 2);
    }

    TEST_CASE("Each connection has its own identity, so a call outliving its connection is refused by later ones")
    {
        // A later connection can take the storage of a destroyed one, so its address does not identify it.
        auto first = transport::GrpcConnection::create({ "127.0.0.1:1" }).getValue();
        const auto orphan = first->prepareCall({});
        const auto orphanId = dynamic_cast<transport::GrpcClientCall&>(*orphan).getConnectionId();
        CHECK_NE(orphanId, uint64_t{ 0 });
        first.reset();
        std::set<uint64_t> identities{ orphanId };
        for (int attempt = 0; attempt < 8; ++attempt)
        {
            const auto later = transport::GrpcConnection::create({ "127.0.0.1:1" }).getValue();
            const auto call = later->prepareCall({});
            CHECK(identities.insert(dynamic_cast<transport::GrpcClientCall&>(*call).getConnectionId()).second);
            wire::ReadSimulationTimeResponse response;
            const auto refused = later->readSimulationTime(*orphan, wire::ReadSimulationTimeRequest(), response);
            CHECK_EQ(refused.code, CallCode::eInvalidArgument);
            CHECK_EQ(refused.message, "The call was prepared by a different GrpcConnection");
        }
    }

    TEST_CASE("A connection prepares calls with a non-zero identity and refuses a call with identity 0")
    {
        const auto connection = transport::GrpcConnection::create({ "127.0.0.1:1" }).getValue();
        const auto own = connection->prepareCall({});
        CHECK_NE(dynamic_cast<transport::GrpcClientCall&>(*own).getConnectionId(), uint64_t{ 0 });
        transport::GrpcClientCall unowned(protocol::CallOptions{}, 0);
        wire::ReadSimulationTimeResponse response;
        const auto refused = connection->readSimulationTime(unowned, wire::ReadSimulationTimeRequest(), response);
        CHECK_EQ(refused.code, CallCode::eInvalidArgument);
        CHECK_EQ(refused.message, "The call was prepared by a different GrpcConnection");
    }
}
