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

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Status.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/InProcessListener.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <future>
#include <optional>
#include <string>
#include <thread>
#include <variant>
#include <vector>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace ovsim = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;
using Clock = std::chrono::system_clock;
using isaacsim::common::array::Array;

/** @brief A handler whose reads and time reads run the functions a test sets; writes are never dispatched. */
class Handler final : public ovsim::IWorldStateHandler
{
public:
    ovsim::CallStatus readWorldState(ovsim::IServerCall& call,
                                     const wire::ReadWorldStateRequest& request,
                                     wire::ReadWorldStateResponse& response) override
    {
        ++reads;
        return read(call, request, response);
    }

    ovsim::CallStatus writeWorldState(ovsim::IServerCall& /*call*/,
                                      const wire::WriteWorldStateRequest& /*request*/,
                                      wire::WriteWorldStateResponse& /*response*/) override
    {
        return ovsim::CallStatus{ ovsim::CallCode::eUnimplemented, "writes are not dispatched" };
    }

    ovsim::CallStatus readSimulationTime(ovsim::IServerCall& call,
                                         const wire::ReadSimulationTimeRequest& /*request*/,
                                         wire::ReadSimulationTimeResponse& response) override
    {
        response.set_simulation_time_ns(ordinal);
        return time ? time(call) : ovsim::CallStatus{};
    }

    std::function<ovsim::CallStatus(ovsim::IServerCall&, const wire::ReadWorldStateRequest&, wire::ReadWorldStateResponse&)> read;
    std::function<ovsim::CallStatus(ovsim::IServerCall&)> time;
    int64_t ordinal = -1;
    std::atomic<int> reads{ 0 };
};

/** @brief Append a column of values to a result set. */
void addColumn(wire::ResultSet& set, const std::string& attribute, const interfaces::Values& values)
{
    set.add_attributes(attribute);
    REQUIRE(ovsim::encodeValues(values, *set.add_columns()));
}

interfaces::Values int64Value(int64_t value)
{
    return interfaces::Values(isaacsim::common::array::Array(std::vector<int64_t>{ value }));
}

const ovsim::CallStatus g_kCancelled{ ovsim::CallCode::eCancelled, "cancelled" };

} // namespace

TEST_SUITE("isaacsim.server.simulation.InProcessListener")
{
    TEST_CASE("The listener carries every capability, starts once and refuses calls once shut down")
    {
        const auto capabilities = server::InProcessListener().getCapabilities();
        CHECK(!ovsim::checkCapabilities(capabilities));
        Handler handler;
        int times = 0;
        handler.time = [&](ovsim::IServerCall&)
        {
            ++times;
            return g_kCancelled;
        };
        server::InProcessListener listener;
        const auto deadline = Clock::now() + std::chrono::hours(1);
        // A listener not serving calls refuses them all, also reads it would answer without a call.
        const auto refuseAll = [&]
        {
            CHECK_EQ(listener.readSimulationTime("sim", deadline).getError().code, interfaces::StatusCode::eStopped);
            const server::InProcessReadRequest noPrim{ "sim",   { "size" }, std::vector<std::string>{ "bad" },
                                                       {},      0,          std::nullopt,
                                                       deadline };
            CHECK_EQ(listener.read(noPrim).getError().code, interfaces::StatusCode::eStopped);
            CHECK_EQ(listener.readArms("sim", { "bad" }, { "size" }, deadline).getError().code,
                     interfaces::StatusCode::eStopped);
        };
        refuseAll();
        // Shutting down a listener never started has no effect: it can still start, once.
        listener.shutdown();
        REQUIRE(listener.start(handler));
        CHECK_EQ(listener.start(handler).getError().code, interfaces::StatusCode::ePreconditionFailed);
        CHECK_EQ(listener.readSimulationTime("sim", deadline).getError().details.at("call_code"),
                 interfaces::DetailValue(std::string("CANCELLED")));
        CHECK_EQ(times, 1);
        listener.shutdown();
        refuseAll();
        // The listener's own failure carries no call code.
        CHECK_EQ(listener.readSimulationTime("sim", deadline).getError().details.count("call_code"), 0);
        CHECK_EQ(times, 1);
        listener.shutdown();
    }

    TEST_CASE("A call is cancelled once its deadline passes or the listener shuts down")
    {
        Handler handler;
        server::InProcessListener listener;
        REQUIRE(listener.start(handler));
        std::vector<bool> seen;
        handler.time = [&](ovsim::IServerCall& call)
        {
            seen.push_back(call.isCancelled());
            return g_kCancelled;
        };
        CHECK_FALSE(listener.readSimulationTime("sim", Clock::now() + std::chrono::hours(1)));
        CHECK_FALSE(listener.readSimulationTime("sim", Clock::now() - std::chrono::milliseconds(1)));
        CHECK_EQ(seen, std::vector<bool>{ false, true });

        // A call in flight sees the shutdown, and shutdown returns once the call has.
        std::promise<void> entered;
        std::atomic<bool> cancelled{ false };
        std::atomic<bool> returned{ false };
        handler.time = [&](ovsim::IServerCall& call)
        {
            entered.set_value();
            const auto giveUp = std::chrono::steady_clock::now() + std::chrono::seconds(10);
            while (!call.isCancelled() && std::chrono::steady_clock::now() < giveUp)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            cancelled = call.isCancelled();
            returned = true;
            return g_kCancelled;
        };
        auto inFlight = std::async(std::launch::async, [&]
                                   { return listener.readSimulationTime("sim", Clock::now() + std::chrono::hours(1)); });
        REQUIRE_EQ(entered.get_future().wait_for(std::chrono::seconds(10)), std::future_status::ready);
        listener.shutdown();
        CHECK(returned);
        CHECK(cancelled);
        REQUIRE_EQ(inFlight.wait_for(std::chrono::seconds(10)), std::future_status::ready);
        CHECK_EQ(inFlight.get().getError().details.at("call_code"), interfaces::DetailValue(std::string("CANCELLED")));
    }

    TEST_CASE("A failed call keeps the server's status and details, and a read keeps what was left out")
    {
        Handler handler;
        server::InProcessListener listener;
        REQUIRE(listener.start(handler));
        // The status code trailer takes precedence over the call code, which stays in `call_code`.
        handler.time = [](ovsim::IServerCall& call)
        {
            const interfaces::Status status{ interfaces::StatusCode::eStopped,
                                             "retired",
                                             { { std::string(interfaces::details::g_kRunRetiredDetail), true } } };
            ovsim::addStatusDetails(call, status);
            return ovsim::failServerCall(call, status);
        };
        const auto failed = listener.readSimulationTime("sim", Clock::now() + std::chrono::hours(1));
        REQUIRE_FALSE(failed);
        CHECK_EQ(failed.getError().code, interfaces::StatusCode::eStopped);
        CHECK_EQ(failed.getError().message, "retired");
        CHECK_EQ(failed.getError().details.at(std::string(interfaces::details::g_kRunRetiredDetail)),
                 interfaces::DetailValue(true));
        CHECK_EQ(failed.getError().details.at("call_code"), interfaces::DetailValue(std::string("FAILED_PRECONDITION")));

        // A read: the mapping is read once from `/__sp`, then the read at the end ordinal of its time, Z + N * t + N
        // - 1.
        wire::ReadWorldStateRequest sent;
        handler.read = [&](ovsim::IServerCall& call, const wire::ReadWorldStateRequest& request,
                           wire::ReadWorldStateResponse& response)
        {
            auto* set = response.add_result_sets();
            if (request.read().select(0) == "__sp:timeZeroOrdinal")
            {
                addColumn(*set, "__sp:timeZeroOrdinal", int64Value(4));
                addColumn(*set, "__sp:roleCount", int64Value(3));
                return ovsim::CallStatus{};
            }
            sent = request;
            set->set_simulation_time_ns(4 + 3 * 5 + 2);
            addColumn(*set, "size", interfaces::Values(Array(std::vector<float>{ 1.0F, 2.0F })));
            addColumn(*set, "usd-path", interfaces::Values(interfaces::Values::StringList{ "/A", "/B" }));
            // Array values of different lengths decode as one array per prim.
            set->add_attributes("points");
            REQUIRE(ovsim::encodeRows({ Array(std::vector<float>{ 1.0F }), Array(std::vector<float>{ 1.0F, 2.0F }) },
                                      std::string("float[]"), *set->add_columns()));
            interfaces::Values color(Array(std::vector<float>{ 0.0F, 0.5F, 1.0F, 1.0F, 0.5F, 0.0F }).reshape({ 2, 3 }));
            color.setTypeName("color3f");
            addColumn(*set, "color", color);
            call.addTrailer("isaacsim-status-details", "unpublished");
            return ovsim::CallStatus{};
        };
        const auto deadline = Clock::now() + std::chrono::hours(1);
        // Paths the server would refuse are left out: not literal, with a control character, or with one of #<>".
        server::InProcessReadRequest request{ "sim",
                                              { "size", "points", "color" },
                                              std::vector<std::string>{ "/A", "/bad path", "/A\x01_b", "/A#b", "/B" },
                                              { "size" },
                                              5,
                                              std::nullopt,
                                              deadline };
        for (int repeat = 0; repeat < 2; ++repeat)
        {
            const auto read = listener.read(request);
            REQUIRE(read);
            CHECK_EQ(read.getValue().leftOut, std::optional<std::string>("unpublished"));
            REQUIRE_EQ(read.getValue().sets.size(), 1);
            const auto& set = read.getValue().sets.front();
            CHECK_EQ(set.timeNs, 5);
            CHECK_EQ(set.paths, std::vector<std::string>{ "/A", "/B" });
            REQUIRE_EQ(set.columns.size(), 3);
            CHECK_EQ(set.columns[0].attribute, "size");
            CHECK_EQ(set.columns[0].packedKind, "packed_float");
            CHECK_FALSE(set.columns[0].typeName);
            const auto* points = std::get_if<std::vector<Array>>(&set.columns[1].rows);
            REQUIRE(points);
            CHECK_EQ((*points)[1].size(), 2);
            CHECK_EQ(set.columns[2].packedKind, "packed_float3");
            CHECK_EQ(set.columns[2].typeName, std::optional<std::string>("color3f"));
        }
        // The mapping was kept: three reads, not four.
        CHECK_EQ(handler.reads, 3);
        CHECK_EQ(sent.read().select_size(), 4);
        CHECK_EQ(sent.read().select(3), "usd-path");
        CHECK_EQ(sent.read().history(), wire::LATEST_TIMESTAMPED);
        CHECK_EQ(sent.read().simulation_time_range().simulation_time_ns(), 4 + 3 * 5 + 2);
        CHECK_EQ(sent.max_wait_ms(), 0);
        REQUIRE_EQ(sent.read().filter().predicates_size(), 2);
        CHECK_EQ(sent.read().filter().predicates(0).values().packed_string().values_size(), 2);
        CHECK_EQ(sent.read().filter().predicates(1).op(), wire::HAS);
        // A list that names no prim is answered without a call.
        request.paths = std::vector<std::string>{ "/bad path" };
        const auto none = listener.read(request);
        REQUIRE(none);
        CHECK(none.getValue().sets.empty());
        CHECK_EQ(handler.reads, 3);
    }

    TEST_CASE("A run without a mapping yet is asked again on the next read")
    {
        Handler handler;
        server::InProcessListener listener;
        REQUIRE(listener.start(handler));
        int lookups = 0;
        handler.read = [&](ovsim::IServerCall& call, const wire::ReadWorldStateRequest& request,
                           wire::ReadWorldStateResponse& response)
        {
            if (request.read().select(0) != "__sp:timeZeroOrdinal")
            {
                return ovsim::CallStatus{};
            }
            // The server refuses the first lookup, the second finds no values, the third the mapping.
            if (++lookups == 1)
            {
                return ovsim::failServerCall(call, interfaces::Status{ interfaces::StatusCode::eOutOfRange, "no run" });
            }
            if (lookups == 3)
            {
                auto* set = response.add_result_sets();
                addColumn(*set, "__sp:timeZeroOrdinal", int64Value(2));
                addColumn(*set, "__sp:roleCount", int64Value(1));
            }
            return ovsim::CallStatus{};
        };
        const server::InProcessReadRequest request{
            "sim", { "size" }, std::nullopt, {}, 0, std::nullopt, Clock::now() + std::chrono::hours(1)
        };
        const auto refused = listener.read(request);
        CHECK_EQ(refused.getError().code, interfaces::StatusCode::eOutOfRange);
        CHECK_EQ(refused.getError().details.at("call_code"), interfaces::DetailValue(std::string("OUT_OF_RANGE")));
        const auto empty = listener.read(request);
        CHECK_EQ(empty.getError().code, interfaces::StatusCode::eOutOfRange);
        CHECK_EQ(empty.getError().details.count("call_code"), 0);
        CHECK(listener.read(request));
        CHECK(listener.read(request));
        CHECK_EQ(lookups, 3);
    }

    TEST_CASE("The simulation time is the latest complete time step, and none before step 0 is sealed")
    {
        Handler handler;
        server::InProcessListener listener;
        REQUIRE(listener.start(handler));
        handler.read = [](ovsim::IServerCall&, const wire::ReadWorldStateRequest&, wire::ReadWorldStateResponse& response)
        {
            auto* set = response.add_result_sets();
            addColumn(*set, "__sp:timeZeroOrdinal", int64Value(4));
            addColumn(*set, "__sp:roleCount", int64Value(3));
            return ovsim::CallStatus{};
        };
        const auto timeAt = [&](int64_t ordinal)
        {
            handler.ordinal = ordinal;
            return listener.readSimulationTime("sim", Clock::now() + std::chrono::hours(1));
        };
        // Before the start, at the initial world, and while step 0 is partly sealed, no step is complete.
        for (const int64_t ordinal : { -1, 3, 5 })
        {
            const auto none = timeAt(ordinal);
            CHECK_EQ(none.getError().code, interfaces::StatusCode::eOutOfRange);
            CHECK_EQ(none.getError().details.count("call_code"), 0);
        }
        CHECK_EQ(timeAt(6).getValue(), 0);
        CHECK_EQ(timeAt(4 + 3 * 5 + 1).getValue(), 4);
    }
}
