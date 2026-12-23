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
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/RaggedRead.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>

#include <FakeServerCall.hpp>
#include <FakeSimulation.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace
{

namespace interfaces = isaacsim::common::interfaces;
namespace ovsim = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace wire = nvidia::omniverse::simulation::worldstate::v1;

using interfaces::StatusCode;
using isaacsim::testing::FakeServerCall;
using isaacsim::testing::FakeSimulation;

/** @brief A fixed-rate clock that can publish data or only advance its own cadence. */
class ClockParticipant final : public interfaces::IViewParticipant
{
public:
    explicit ClockParticipant(bool publishes) : m_publishes(publishes)
    {
    }

    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> data) override
    {
        m_data = std::move(data);
        return m_publishes ? m_data->write(std::string("/Body"), "seed", _scalar(5.0f)) : interfaces::Result<void>{};
    }

    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next;
    }

    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        if (!m_publishes)
        {
            return false;
        }
        auto written = m_data->write(std::string("/Body"), "clock", _scalar(static_cast<float>(activation.time)));
        if (!written)
        {
            return interfaces::Unexpected(written.getError());
        }
        return true;
    }

    interfaces::Result<void> close() override
    {
        m_data.reset();
        return {};
    }

private:
    static interfaces::Values _scalar(float value)
    {
        return interfaces::Values(isaacsim::common::array::Array(std::vector<float>{ value }));
    }

    bool m_publishes;
    interfaces::Timestamp m_next = 0;
    std::shared_ptr<interfaces::IData> m_data;
};

/** @brief A native participant that keeps stepping, as physics does, until its run ends. */
class SteppingNative final : public interfaces::IParticipant, public isaacsim::common::ovstage::IOrdinalParticipant
{
public:
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }

    interfaces::Result<void> close() override
    {
        return {};
    }

    interfaces::Result<void> initializeNative(const isaacsim::common::ovstage::NativeInitialization& /*init*/) override
    {
        return {};
    }

    interfaces::Result<bool> executeNative(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }

    std::string getStagePopulation() const override
    {
        return {};
    }

private:
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

/** @brief A listener that accepts no calls; it records how the server starts and shuts it down. */
class FakeListener final : public ovsim::IWorldStateListener
{
public:
    ovsim::Capabilities getCapabilities() const noexcept override
    {
        return capabilities;
    }

    interfaces::Result<void> start(ovsim::IWorldStateHandler& handler) override
    {
        ++starts;
        if (refuseStart)
        {
            return interfaces::Unexpected(
                interfaces::Status{ StatusCode::ePreconditionFailed, "The fake listener cannot listen" });
        }
        this->handler = &handler;
        return {};
    }

    void shutdown() override
    {
        ++shutdowns;
        handler = nullptr;
    }

    ovsim::Capabilities capabilities{ true, true, true, true, true };
    bool refuseStart = false;
    ovsim::IWorldStateHandler* handler = nullptr;
    int starts = 0;
    int shutdowns = 0;
};

server::SimulationServerConfig configWith(std::shared_ptr<ovsim::IWorldStateListener> listener)
{
    server::SimulationServerConfig config;
    config.simulationId = "sim";
    config.listeners = { std::move(listener) };
    return config;
}

std::shared_ptr<transport::GrpcListener> grpcListener(std::string address = "127.0.0.1:0")
{
    auto created = transport::GrpcListener::create(transport::GrpcListenerConfig{ std::move(address) });
    REQUIRE(created.hasValue());
    return created.getValue();
}

/** @brief Read the simulation time of a simulation, by identifier, from the server listening on a port. */
ovsim::CallStatus readSimulationTime(int port, const std::string& simulationId)
{
    auto connection = transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(port) }).getValue();
    ovsim::CallOptions options;
    options.deadline = std::chrono::system_clock::now() + std::chrono::seconds(10);
    auto call = connection->prepareCall(std::move(options));
    wire::ReadSimulationTimeRequest request;
    request.set_simulation_id(simulationId);
    wire::ReadSimulationTimeResponse response;
    return connection->readSimulationTime(*call, request, response);
}

/** @brief A read of attributes of explicit prims, with their publication times. */
wire::ReadWorldStateRequest readOf(const std::vector<std::string>& attributes, const std::vector<std::string>& paths)
{
    wire::ReadWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* read = request.mutable_read();
    for (const auto& attribute : attributes)
    {
        read->add_select(attribute);
    }
    read->set_history(wire::LATEST_TIMESTAMPED);
    auto* path = read->mutable_filter()->add_predicates();
    path->set_attribute("usd-path");
    path->set_op(wire::IN);
    REQUIRE(ovsim::encodeValues(interfaces::Values::StringList(paths.begin(), paths.end()), *path->mutable_values()));
    return request;
}

/** @brief The result sets of a reply by their one attribute, with the publication time of each. */
std::map<std::string, int64_t> timesOf(const wire::ReadWorldStateResponse& response)
{
    std::map<std::string, int64_t> times;
    for (const auto& set : response.result_sets())
    {
        REQUIRE(set.has_simulation_time_ns());
        REQUIRE(set.attributes_size() == 1);
        REQUIRE(times.emplace(set.attributes(0), set.simulation_time_ns()).second);
    }
    return times;
}

/** @brief One float value, to write to a prim. */
interfaces::Values scalar(float value)
{
    return interfaces::Values(isaacsim::common::array::Array(std::vector<float>{ value }));
}

/** @brief Serve a FakeSimulation, which is also the context of its run. */
auto startFake(std::shared_ptr<FakeSimulation> simulation, server::SimulationServerConfig config)
{
    return server::SimulationServer::start(simulation, simulation, std::move(config));
}

/** @brief Check that a context serves a run's time-to-ordinal mapping on `/__sp`. */
void checkServedMapping(const interfaces::IData& context, const interfaces::details::progression::TimeMapping& expected)
{
    const auto served = interfaces::details::progression::readTimeMapping(context);
    REQUIRE(served);
    CHECK_EQ(served.getValue().timeZeroOrdinal, expected.timeZeroOrdinal);
    CHECK_EQ(served.getValue().roleCount, expected.roleCount);
}

/** @brief The host's context over the stage of a simulation. */
std::shared_ptr<isaacsim::context::local::LocalContext> hostContext(const isaacsim::simulation::Simulation& simulation)
{
    auto context = isaacsim::context::local::makeLocalContext(
        simulation.servedStageId(), isaacsim::context::usd::Backend::eOvStage);
    REQUIRE(context);
    return context.getValue();
}

/** @brief A server of a FakeSimulation, called directly through the handler its listener was given. */
struct ServedFake
{
    ServedFake()
    {
        auto created = startFake(simulation, configWith(listener));
        REQUIRE(created);
        started = std::move(created.getValue());
    }

    ~ServedFake()
    {
        if (started)
        {
            started->shutdown();
        }
    }

    /** @brief Serve a read, which must succeed. */
    wire::ReadWorldStateResponse read(const wire::ReadWorldStateRequest& request) const
    {
        FakeServerCall call;
        wire::ReadWorldStateResponse response;
        REQUIRE(listener->handler->readWorldState(call, request, response).code == ovsim::CallCode::eOk);
        return response;
    }

    /** @brief The read and available watermarks of a read of "first" on /A, up to an end ordinal when given. */
    std::pair<int64_t, int64_t> watermarks(std::optional<int64_t> end = std::nullopt) const
    {
        auto request = readOf({ "first" }, { "/A" });
        if (end)
        {
            request.mutable_read()->mutable_simulation_time_range()->set_simulation_time_ns(*end);
        }
        const auto response = read(request);
        return { response.read_watermark_ns(), response.available_watermark_ns() };
    }

    /** @brief The simulation time the server reports, which must succeed. */
    int64_t simulationTime() const
    {
        FakeServerCall call;
        wire::ReadSimulationTimeRequest request;
        request.set_simulation_id("sim");
        wire::ReadSimulationTimeResponse response;
        REQUIRE(listener->handler->readSimulationTime(call, request, response).code == ovsim::CallCode::eOk);
        return response.simulation_time_ns();
    }

    std::shared_ptr<FakeSimulation> simulation = std::make_shared<FakeSimulation>();
    std::shared_ptr<FakeListener> listener = std::make_shared<FakeListener>();
    std::unique_ptr<server::SimulationServer> started;
};

} // namespace

TEST_SUITE("isaacsim.server.simulation.SimulationServer")
{
    TEST_CASE("Raw multi-column writes are scheduled together and rejected together, and a time refuses them")
    {
        namespace progression = interfaces::details::progression;
        namespace runtime = isaacsim::simulation;
        namespace stage = isaacsim::usd::ovstage;
        using isaacsim::common::array::Array;

        // A simulation stage, which the host's context can borrow; its stage metadata takes ordinal 1.
        const auto stageId = stage::createSimulationStage();
        stage::definePrim(stageId, "/Body", "Xform");
        auto simulation = std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId),
                                                               [stageId](runtime::Simulation* value)
                                                               {
                                                                   delete value;
                                                                   stage::closeStage(stageId);
                                                               });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("clock", std::make_shared<ClockParticipant>(true), 1));
        const auto listener = grpcListener();
        const auto context = hostContext(*simulation);
        auto started = server::SimulationServer::start(simulation, context, configWith(listener));
        REQUIRE(started);
        REQUIRE(simulation->stepTo(20));
        const auto connection =
            transport::GrpcConnection::create({ "127.0.0.1:" + std::to_string(listener->getPort()) }).getValue();
        const auto submit = [&](const wire::WriteWorldStateRequest& request)
        {
            ovsim::CallOptions options;
            options.deadline = std::chrono::system_clock::now() + std::chrono::seconds(10);
            auto call = connection->prepareCall(std::move(options));
            wire::WriteWorldStateResponse response;
            return connection->writeWorldState(*call, request, response).code;
        };
        const auto addUpdate = [](wire::WriteWorldStateRequest& request)
        {
            auto* update = request.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(ovsim::encodeValues(
                interfaces::Values::StringList{ "/Body" }, *update->mutable_keys()->mutable_values()));
            return update;
        };
        const auto addColumn = [](wire::Update& update, std::string attribute, std::vector<float> values)
        {
            auto* column = update.add_values();
            column->mutable_attribute()->set_attribute_name(std::move(attribute));
            REQUIRE(ovsim::encodeValues(Array(values), *column->mutable_values()));
        };
        // The run's mapping, frozen from the simulation's scheduler as a read of /__sp gave it: the server
        // maps requests through the mapping it publishes, so that is no oracle for them. The context serves it.
        const progression::TimeMapping mapping{ 5, 3 };
        checkServedMapping(*context, mapping);
        const auto read = [&](std::string_view attribute, float expected)
        {
            const auto published =
                context->readWithTimestamps(interfaces::Query("/Body"), attribute, simulation->getCurrentTime());
            REQUIRE(published);
            const auto& values = std::get<Array>(published.getValue().values.getStorage());
            CHECK_EQ(*static_cast<const float*>(values.data()), expected);
            REQUIRE_EQ(published.getValue().timestamps.size(), 1);
            return published.getValue().timestamps.front();
        };

        // A write on this route has no participant identity, so a time anywhere in it refuses the whole request
        // before anything is checked or applied, as omniverse-simulation's outside-in endpoint refuses it: the
        // request's time, an Update's own time, two different times, and a time on an Update that writes nothing.
        wire::WriteWorldStateRequest timed;
        timed.set_simulation_id("sim");
        timed.set_simulation_time_ns(*mapping.getOrdinal(25, 0));
        auto* geometry = addUpdate(timed);
        addColumn(*geometry, "length", { 2.0f });
        addColumn(*geometry, "width", { 3.0f });
        CHECK_EQ(submit(timed), ovsim::CallCode::eInvalidArgument);
        wire::WriteWorldStateRequest updateTimed;
        updateTimed.set_simulation_id("sim");
        auto* untimedUpdate = addUpdate(updateTimed);
        addColumn(*untimedUpdate, "length", { 2.0f });
        auto* timedUpdate = addUpdate(updateTimed);
        timedUpdate->set_simulation_time_ns(*mapping.getOrdinal(36, 0));
        addColumn(*timedUpdate, "height", { 4.0f });
        CHECK_EQ(submit(updateTimed), ovsim::CallCode::eInvalidArgument);
        timedUpdate->clear_values();
        CHECK_EQ(submit(updateTimed), ovsim::CallCode::eInvalidArgument);
        timed.set_simulation_time_ns(*mapping.getOrdinal(35, 0));
        timed.mutable_write(0)->mutable_update()->set_simulation_time_ns(*mapping.getOrdinal(36, 0));
        CHECK_EQ(submit(timed), ovsim::CallCode::eInvalidArgument);
        // The time is refused before an operation the server does not support.
        timed.add_write()->mutable_update_simulation_time_ns()->set_simulation_time_ns(*mapping.getOrdinal(40, 0));
        CHECK_EQ(submit(timed), ovsim::CallCode::eInvalidArgument);
        REQUIRE(simulation->stepTo(30));
        for (const auto* attribute : { "length", "width", "height" })
        {
            CAPTURE(attribute);
            CHECK_FALSE(context->readWithTimestamps(interfaces::Query("/Body"), attribute, simulation->getCurrentTime()));
        }

        // Without a time, every column of the request is one input to the run.
        wire::WriteWorldStateRequest untimed;
        untimed.set_simulation_id("sim");
        auto* columns = addUpdate(untimed);
        addColumn(*columns, "length", { 2.0f });
        addColumn(*columns, "width", { 3.0f });
        addColumn(*addUpdate(untimed), "height", { 4.0f });
        REQUIRE(submit(untimed) == ovsim::CallCode::eOk);
        REQUIRE(simulation->stepTo(35));
        const auto geometryTime = read("length", 2.0f);
        CHECK_GT(geometryTime, 30);
        CHECK_EQ(read("width", 3.0f), geometryTime);
        CHECK_EQ(read("height", 4.0f), geometryTime);

        // A malformed second column must be detected before the first one is queued.
        wire::WriteWorldStateRequest malformed;
        malformed.set_simulation_id("sim");
        auto* invalid = addUpdate(malformed);
        addColumn(*invalid, "length", { 5.0f });
        addColumn(*invalid, "width", { 7.0f, 8.0f });
        CHECK_EQ(submit(malformed), ovsim::CallCode::eInvalidArgument);

        // An untimed request fails as a unit when one of its columns conflicts with an input already queued at the
        // earliest open input position, which the paused run keeps until the test steps it.
        REQUIRE(context->write(interfaces::Query("/Body"), "width", Array(std::vector<float>{ 6.0f })));
        wire::WriteWorldStateRequest conflicted;
        conflicted.set_simulation_id("sim");
        auto* conflict = addUpdate(conflicted);
        addColumn(*conflict, "length", { 5.0f });
        addColumn(*conflict, "width", { 7.0f });
        CHECK_EQ(submit(conflicted), ovsim::CallCode::eAborted);
        REQUIRE(simulation->stepTo(40));
        CHECK_EQ(read("length", 2.0f), geometryTime);
        CHECK_GT(read("width", 6.0f), 35);
        CHECK_EQ(read("height", 4.0f), geometryTime);

        REQUIRE(submit(conflicted) == ovsim::CallCode::eOk);
        REQUIRE(simulation->stepTo(50));
        const auto lengthTime = read("length", 5.0f);
        CHECK_GT(lengthTime, 40);
        CHECK_EQ(read("width", 7.0f), lengthTime);
        started.getValue()->shutdown();
        REQUIRE(simulation->close());
    }

    TEST_CASE("Raw data timestamps and watermarks keep their startup wire mapping across local participant growth")
    {
        namespace progression = interfaces::details::progression;
        namespace runtime = isaacsim::simulation;
        namespace stage = isaacsim::usd::ovstage;
        // A simulation stage, which the host's context can borrow; its stage metadata takes ordinal 1.
        const auto stageId = stage::createSimulationStage();
        stage::definePrim(stageId, "/Body", "Xform");
        auto simulation = std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId),
                                                               [stageId](runtime::Simulation* value)
                                                               {
                                                                   delete value;
                                                                   stage::closeStage(stageId);
                                                               });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("clock", std::make_shared<ClockParticipant>(true), 1));
        auto listener = std::make_shared<FakeListener>();
        const auto context = hostContext(*simulation);
        auto started = server::SimulationServer::start(simulation, context, configWith(listener));
        REQUIRE(started);
        REQUIRE(simulation->stepTo(20));
        // The run's mapping at its first start, frozen from the simulation's scheduler as a read of /__sp
        // gave it: the server maps requests through the mapping it publishes, so that is no oracle for them.
        const progression::TimeMapping mapping{ 5, 3 };
        const auto checkResponse = [&](interfaces::Timestamp time)
        {
            const auto ordinal = mapping.getStepEnd(time);
            REQUIRE(ordinal);
            FakeServerCall timeCall;
            wire::ReadSimulationTimeRequest timeRequest;
            timeRequest.set_simulation_id("sim");
            wire::ReadSimulationTimeResponse timeResponse;
            REQUIRE(listener->handler->readSimulationTime(timeCall, timeRequest, timeResponse).code ==
                    ovsim::CallCode::eOk);
            CHECK(timeResponse.simulation_time_ns() == *ordinal);

            for (const auto& attribute : { "clock", "seed" })
            {
                FakeServerCall readCall;
                wire::ReadWorldStateRequest request;
                request.set_simulation_id("sim");
                auto* read = request.mutable_read();
                read->add_select(attribute);
                read->set_history(wire::LATEST_TIMESTAMPED);
                read->mutable_simulation_time_range()->set_simulation_time_ns(*ordinal);
                auto* path = read->mutable_filter()->add_predicates();
                path->set_attribute("usd-path");
                path->set_op(wire::IN);
                REQUIRE(ovsim::encodeValues(
                    interfaces::Values(interfaces::Values::StringList{ "/Body" }), *path->mutable_values()));
                wire::ReadWorldStateResponse response;
                REQUIRE(listener->handler->readWorldState(readCall, request, response).code == ovsim::CallCode::eOk);
                CHECK(response.read_watermark_ns() == *ordinal);
                CHECK(response.available_watermark_ns() == *ordinal);
                REQUIRE(response.result_sets_size() == 1);
                const auto& result = response.result_sets(0);
                REQUIRE(result.has_simulation_time_ns());
                const auto publicationTime = std::string(attribute) == "clock" ? time : 0;
                CHECK(result.simulation_time_ns() == *mapping.getStepEnd(publicationTime));
            }
            // The context serves it, and growth leaves it as the first start fixed it.
            checkServedMapping(*context, mapping);
        };
        checkResponse(20);
        interfaces::Timestamp target = 20;
        for (const auto position : { 17u, 1000u })
        {
            const auto identity = "local_" + std::to_string(position);
            REQUIRE(simulation->attachParticipant(identity, std::make_shared<ClockParticipant>(false), position));
            target += 20;
            REQUIRE(simulation->stepTo(target));
            checkResponse(target);
            REQUIRE(simulation->removeParticipant(identity));
        }
        started.getValue()->shutdown();
        REQUIRE(simulation->close());
    }

    TEST_CASE("Timestamped reads put each prim in the result set of when its own value was published")
    {
        namespace progression = interfaces::details::progression;
        namespace runtime = isaacsim::simulation;
        namespace stage = isaacsim::usd::ovstage;
        using isaacsim::common::array::Array;
        // A simulation stage, which the host's context can borrow; its stage metadata takes ordinal 1.
        const auto stageId = stage::createSimulationStage();
        for (const auto* path : { "/A", "/B", "/C" })
        {
            stage::definePrim(stageId, path, "Xform");
        }
        auto simulation = std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId),
                                                               [stageId](runtime::Simulation* value)
                                                               {
                                                                   delete value;
                                                                   stage::closeStage(stageId);
                                                               });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("clock", std::make_shared<ClockParticipant>(false), 1));
        auto listener = std::make_shared<FakeListener>();
        const auto context = hostContext(*simulation);
        auto started = server::SimulationServer::start(simulation, context, configWith(listener));
        REQUIRE(started);
        // "mass" published on /B at 19 and on /A and /C at 20; "size" on every prim at 19: each write is the run's
        // input at the next time, once the paused run sealed the one before.
        REQUIRE(simulation->stepTo(18));
        REQUIRE(context->write(interfaces::Query("/B"), "mass", interfaces::Values(Array(std::vector<float>{ 2.0f }))));
        REQUIRE(context->write(interfaces::Query(std::vector<std::string>{ "/C", "/B", "/A" }), "size",
                               interfaces::Values(Array(std::vector<float>{ 30.0f, 20.0f, 10.0f }))));
        REQUIRE(simulation->stepTo(19));
        REQUIRE(context->write(interfaces::Query(std::vector<std::string>{ "/A", "/C" }), "mass",
                               interfaces::Values(Array(std::vector<float>{ 1.0f, 3.0f }))));
        REQUIRE(simulation->stepTo(20));
        // The run's mapping, frozen from the simulation's scheduler as a read of /__sp gave it: the server
        // maps requests through the mapping it publishes, so that is no oracle for them. The context serves it.
        const progression::TimeMapping mapping{ 7, 3 };
        checkServedMapping(*context, mapping);

        FakeServerCall readCall;
        wire::ReadWorldStateRequest request;
        request.set_simulation_id("sim");
        auto* read = request.mutable_read();
        read->add_select("usd-path");
        read->add_select("mass");
        read->add_select("size");
        read->set_history(wire::LATEST_TIMESTAMPED);
        read->mutable_simulation_time_range()->set_simulation_time_ns(*mapping.getStepEnd(20));
        auto* path = read->mutable_filter()->add_predicates();
        path->set_attribute("usd-path");
        path->set_op(wire::IN);
        REQUIRE(ovsim::encodeValues(
            interfaces::Values(interfaces::Values::StringList{ "/C", "/B", "/A" }), *path->mutable_values()));
        wire::ReadWorldStateResponse response;
        REQUIRE(listener->handler->readWorldState(readCall, request, response).code == ovsim::CallCode::eOk);
        // Each set holds the paths and one attribute; collect each attribute's rows by the time of their set.
        std::map<std::string, std::map<int64_t, std::vector<std::pair<std::string, float>>>> rowsAt;
        for (const auto& set : response.result_sets())
        {
            REQUIRE(set.has_simulation_time_ns());
            REQUIRE_EQ(set.attributes_size(), 2);
            REQUIRE_EQ(set.attributes(0), "usd-path");
            auto paths = ovsim::decodeValues(set.columns(0));
            auto values = ovsim::decodeValues(set.columns(1));
            REQUIRE(paths);
            REQUIRE(values);
            const auto& list = std::get<interfaces::Values::StringList>(paths.getValue().getStorage());
            const auto rows = std::get<Array>(values.getValue().getStorage())
                                  .reshape({ static_cast<int64_t>(list.size()) })
                                  .get<std::vector<float>>();
            REQUIRE_EQ(rows.size(), list.size());
            auto& at = rowsAt[set.attributes(1)][set.simulation_time_ns()];
            for (size_t row = 0; row < list.size(); ++row)
            {
                at.emplace_back(list[row], rows[row]);
            }
        }
        using Rows = std::vector<std::pair<std::string, float>>;
        // "mass" comes back in two sets, each prim in the set of its own write: /B at 19, /A and /C at 20.
        const auto& mass = rowsAt["mass"];
        CHECK(mass == std::map<int64_t, Rows>{ { *mapping.getStepEnd(19), Rows{ { "/B", 2.0f } } },
                                               { *mapping.getStepEnd(20), Rows{ { "/C", 3.0f }, { "/A", 1.0f } } } });
        // "size", published on every prim at once, comes back in one set, as before; each attribute's sets hold each
        // prim once, as they did when every row of an attribute had one time.
        const auto& size = rowsAt["size"];
        REQUIRE_EQ(size.size(), 1u);
        CHECK(size.begin()->second == Rows{ { "/C", 30.0f }, { "/B", 20.0f }, { "/A", 10.0f } });
        CHECK_EQ(rowsAt.size(), 2u);
        started.getValue()->shutdown();
        REQUIRE(simulation->close());
    }

    TEST_CASE("Untimed writes are host code's before the first start, and those the context does not take later are queued")
    {
        namespace progression = interfaces::details::progression;
        namespace runtime = isaacsim::simulation;
        namespace stage = isaacsim::usd::ovstage;
        using isaacsim::common::array::Array;
        // A simulation stage, which the host's context can borrow; its stage metadata takes ordinal 1.
        const auto stageId = stage::createSimulationStage();
        stage::definePrim(stageId, "/Body", "Xform");
        auto simulation = std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId),
                                                               [stageId](runtime::Simulation* value)
                                                               {
                                                                   delete value;
                                                                   stage::closeStage(stageId);
                                                               });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("clock", std::make_shared<ClockParticipant>(false), 1));
        auto created = isaacsim::context::local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(created);
        const auto context = created.getValue();
        auto listener = std::make_shared<FakeListener>();
        auto started = server::SimulationServer::start(simulation, context, configWith(listener));
        REQUIRE(started);
        // Columns of one row for /Body, as one update at an ordinal or without a time.
        using Column = std::pair<std::string, interfaces::Values>;
        const auto submit = [&](const std::vector<Column>& columns, std::optional<int64_t> ordinal = std::nullopt)
        {
            wire::WriteWorldStateRequest request;
            request.set_simulation_id("sim");
            auto* update = request.add_write()->mutable_update();
            if (ordinal)
            {
                update->set_simulation_time_ns(*ordinal);
            }
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(ovsim::encodeValues(interfaces::Values(interfaces::Values::StringList{ "/Body" }),
                                        *update->mutable_keys()->mutable_values()));
            for (const auto& [attribute, values] : columns)
            {
                auto* column = update->add_values();
                column->mutable_attribute()->set_attribute_name(attribute);
                REQUIRE(ovsim::encodeValues(values, *column->mutable_values()));
            }
            FakeServerCall call;
            wire::WriteWorldStateResponse response;
            return listener->handler->writeWorldState(call, request, response);
        };
        const auto cube = []
        {
            interfaces::Values type(interfaces::Values::StringList{ "Cube" });
            type.setTypeName(std::string("token"));
            return type;
        }();
        // The value of an attribute of /Body and its publication time in the state sealed at a time, if it has one.
        const auto published = [&](std::string_view attribute,
                                   interfaces::Timestamp time) -> std::optional<std::pair<float, interfaces::Timestamp>>
        {
            const auto read = context->readWithTimestamps(interfaces::Query("/Body"), attribute, time);
            if (!read)
            {
                return std::nullopt;
            }
            const auto& values = std::get<Array>(read.getValue().values.getStorage());
            return std::make_pair(
                values.toDtype(isaacsim::common::array::Dtype::Float32()).flatten().get<std::vector<float>>().front(),
                read.getValue().timestamps.front());
        };

        // Before the first start: host code's untimed write. An attribute /Body holds is authored at once, so a later
        // write of it replaces an earlier one; one that /Body lacks is the run's input at time zero, whatever type the
        // wire names, so it is not on the stage yet and a second write of it is refused. A batch of attributes /Body
        // lacks is one input at time zero too; one with a column /Body holds, such as its structure, is refused as one
        // (scalar_fallback), so its columns go one by one, where the structure is refused.
        stage::createPrimAttribute(stageId, "/Body", "held", "float");
        REQUIRE_EQ(submit({ { "held", scalar(2.0F) } }).code, ovsim::CallCode::eOk);
        CHECK_EQ(submit({ { "held", scalar(3.0F) } }).code, ovsim::CallCode::eOk);
        const auto now = context->read(interfaces::Query("/Body"), "held");
        REQUIRE(now);
        CHECK_EQ(
            std::get<Array>(now.getValue().getStorage()).flatten().get<std::vector<float>>(), std::vector<float>{ 3 });
        REQUIRE_EQ(submit({ { "length", scalar(3.0F) } }).code, ovsim::CallCode::eOk);
        CHECK_FALSE(context->read(interfaces::Query("/Body"), "length"));
        CHECK_EQ(submit({ { "length", scalar(4.0F) } }).code, ovsim::CallCode::eAborted);
        const auto batch = submit({ { "width", scalar(4.0F) }, { "usd-prim-type", cube } });
        CHECK_EQ(batch.code, ovsim::CallCode::eFailedPrecondition);
        CHECK_EQ(submit({ { "usd-prim-type", cube } }).code, ovsim::CallCode::eInvalidArgument);
        REQUIRE_EQ(submit({ { "depth", scalar(7.0F) }, { "tall", scalar(8.0F) } }).code, ovsim::CallCode::eOk);
        CHECK_FALSE(context->read(interfaces::Query("/Body"), "depth"));
        REQUIRE(simulation->stepTo(10));
        CHECK_EQ(published("depth", 10), std::make_optional(std::make_pair(7.0F, interfaces::Timestamp{ 0 })));
        CHECK_EQ(published("tall", 10), std::make_optional(std::make_pair(8.0F, interfaces::Timestamp{ 0 })));
        CHECK_EQ(published("held", 10), std::make_optional(std::make_pair(3.0F, interfaces::Timestamp{ 0 })));
        CHECK_EQ(published("length", 10), std::make_optional(std::make_pair(3.0F, interfaces::Timestamp{ 0 })));
        CHECK_FALSE(published("width", 10));

        // Paused after the start, a batch the context does not take as one is queued at the next input position.
        const auto spRead = [&](std::string_view attribute)
        {
            const auto read = context->read(interfaces::Query("/__sp"), attribute);
            REQUIRE(read);
            return std::get<Array>(read.getValue().getStorage()).item<int64_t>();
        };
        const progression::TimeMapping mapping{ spRead("__sp:timeZeroOrdinal"), spRead("__sp:roleCount") };
        REQUIRE(mapping.isValid());
        REQUIRE_EQ(submit({ { "length", scalar(5.0F) }, { "width", scalar(6.0F) } }).code, ovsim::CallCode::eOk);
        CHECK_EQ(submit({ { "height", scalar(1.0F) }, { "width", scalar(7.0F) } }).code, ovsim::CallCode::eAborted);
        // A time is refused first, whatever the request writes.
        CHECK_EQ(
            submit({ { "length", scalar(9.0F) } }, *mapping.getOrdinal(30, 0)).code, ovsim::CallCode::eInvalidArgument);
        REQUIRE(simulation->stepTo(20));
        const auto length = published("length", 20);
        const auto width = published("width", 20);
        REQUIRE(length);
        REQUIRE(width);
        CHECK_EQ(length->first, 5.0F);
        CHECK_EQ(width->first, 6.0F);
        CHECK_GT(length->second, 10);
        CHECK_EQ(width->second, length->second);
        CHECK_FALSE(published("height", 20));

        // Once the run ended, a batch the context does not take is refused as the simulation refused it.
        simulation->stop();
        const auto ended = submit({ { "length", scalar(8.0F) }, { "width", scalar(9.0F) } });
        CHECK_EQ(ended.code, ovsim::CallCode::eFailedPrecondition);
        CHECK_EQ(ended.message, "The simulation has ended");
        started.getValue()->shutdown();
        REQUIRE(simulation->close());
    }

    TEST_CASE("Only rows a dense read refuses as different shapes are read again per prim")
    {
        namespace interfaces = isaacsim::common::interfaces;
        using isaacsim::server::simulation::needsRaggedRead;
        CHECK(needsRaggedRead(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                "row shapes",
                                { { std::string(interfaces::details::g_kIncompatibleRowsDetail), true } } }));
        // Another refused selection is not read per prim.
        CHECK_FALSE(needsRaggedRead(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "invalid path", {} }));
        CHECK_FALSE(
            needsRaggedRead(interfaces::details::makeAbsent("/A", interfaces::details::Absence::eAttribute, "absent")));
        CHECK_FALSE(needsRaggedRead(interfaces::Status{ interfaces::StatusCode::eOutOfRange, "not retained", {} }));
        CHECK_FALSE(needsRaggedRead(interfaces::Status{ interfaces::StatusCode::eNotSupported, "text", {} }));
        CHECK_FALSE(needsRaggedRead(interfaces::Status{ interfaces::StatusCode::eInternalError, "broken", {} }));
    }

    TEST_CASE("Watermarks and the simulation time report the run's current time, which it confirms once it sealed it")
    {
        ServedFake served;
        auto& simulation = *served.simulation;
        REQUIRE(simulation.write(interfaces::Query(std::string("/A")), "first", scalar(1.0F), 0));
        using Watermarks = std::pair<int64_t, int64_t>;
        // The fake's mapping: the ordinal of the end of time step t is t + 2, and 1 is the initial world.
        simulation.current = 20;
        CHECK(served.watermarks() == Watermarks{ 22, 22 });
        CHECK(served.simulationTime() == 22);
        simulation.current = 30;
        CHECK(served.simulationTime() == 32);
        CHECK(served.watermarks() == Watermarks{ 32, 32 });
        // A read at an earlier end reports that end, and the run's current time.
        CHECK(served.watermarks(22) == Watermarks{ 22, 32 });
        // Prim paths, which have no publication time of their own, are as of that time.
        const auto listed = served.read(readOf({ "usd-path" }, { "/A" }));
        REQUIRE(listed.result_sets_size() == 1);
        CHECK(listed.result_sets(0).simulation_time_ns() == 32);
        // At time zero, the context tells whether the run sealed it; before, the initial world is the latest state.
        ServedFake atZero;
        atZero.simulation->sealedThrough = -1;
        CHECK(atZero.simulationTime() == 1);
        atZero.simulation->sealedThrough = 0;
        CHECK(atZero.simulationTime() == 2);
    }

    TEST_CASE("A read whose attributes the run advanced during it resumes from the time taken before the reads")
    {
        ServedFake served;
        auto& simulation = *served.simulation;
        const std::vector<std::string> prims{ "/A" };
        for (const auto* attribute : { "first", "second" })
        {
            REQUIRE(simulation.write(interfaces::Query(prims), attribute, scalar(1.0F), 0));
        }
        simulation.current = 20;
        // After the first attribute is read, the run publishes a step that changes both.
        simulation.afterRead = [&](std::string_view attribute)
        {
            if (attribute == "first")
            {
                for (const auto* name : { "first", "second" })
                {
                    REQUIRE(simulation.write(interfaces::Query(prims), name, scalar(2.0F), 30));
                }
                simulation.current = 30;
            }
        };
        const auto response = served.read(readOf({ "first", "second" }, prims));
        simulation.afterRead = nullptr;
        // The fake's mapping: the ordinal of the end of time step t is t + 2.
        CHECK(timesOf(response) == std::map<std::string, int64_t>{ { "first", 2 }, { "second", 32 } });
        // The reply delivered every attribute through the time taken before the reads; the run completed the later
        // step, so it can deliver through that.
        CHECK(response.read_watermark_ns() == 22);
        CHECK(response.available_watermark_ns() == 32);

        // A catch-up read from the read watermark delivers the change of the attribute read before the step.
        auto next = readOf({ "first", "second" }, prims);
        next.mutable_read()->mutable_simulation_time_range()->set_start_simulation_time_ns(
            response.read_watermark_ns() + 1);
        CHECK(timesOf(served.read(next)) == std::map<std::string, int64_t>{ { "first", 32 }, { "second", 32 } });
    }

    TEST_CASE("A read's available watermark is the progress the simulation can read and not a publication ahead of it")
    {
        ServedFake served;
        auto& simulation = *served.simulation;
        const std::vector<std::string> prims{ "/A" };
        for (const auto* attribute : { "first", "second" })
        {
            REQUIRE(simulation.write(interfaces::Query(prims), attribute, scalar(1.0F), 0));
        }
        simulation.current = 20;
        // After the first attribute is read, another participant publishes the second at 30, which the read of the
        // second, without a time, reports. The run has confirmed only 20, as that participant's activation at 30 is
        // still open.
        simulation.afterRead = [&](std::string_view attribute)
        {
            if (attribute == "first")
            {
                REQUIRE(simulation.write(interfaces::Query(prims), "second", scalar(2.0F), 30));
                simulation.publishedAhead = 30;
            }
        };
        const auto response = served.read(readOf({ "first", "second" }, prims));
        simulation.afterRead = nullptr;
        // The server serves the fake as the host's context, so a result set reports no time later than the latest step
        // readable once its attribute was read: 20, though the second holds the value published ahead at 30.
        CHECK(timesOf(response) == std::map<std::string, int64_t>{ { "first", 2 }, { "second", 22 } });
        CHECK(response.read_watermark_ns() == 22);
        CHECK(response.available_watermark_ns() == 22);
    }

    TEST_CASE("Sequential calls report the time a reference model reads over random progress and seals")
    {
        namespace progression = interfaces::details::progression;
        ServedFake served;
        auto& simulation = *served.simulation;
        REQUIRE(simulation.write(interfaces::Query(std::string("/A")), "first", scalar(1.0F), 0));
        // Nothing sealed yet, so time zero is the context's to tell.
        simulation.current = 0;
        simulation.sealedThrough = -1;
        // A mapping of several roles, so that ordinals and times differ by more than an offset.
        const progression::TimeMapping mapping{ 10, 3 };
        simulation.mapping = mapping;
        const auto ordinal = [&](interfaces::Timestamp time)
        { return time < 0 ? mapping.timeZeroOrdinal - 1 : *mapping.getStepEnd(time); };
        // The reference: a run confirms a time only once it sealed it, so past zero its current time is readable; at
        // zero, time zero once sealed, else the initial world.
        const auto readable = [&]() -> interfaces::Timestamp
        {
            const auto current = simulation.current.load();
            return current > 0 ? current : (simulation.sealedThrough >= 0 ? 0 : -1);
        };
        std::mt19937 random(20261124);
        for (int operation = 0; operation < 2000; ++operation)
        {
            CAPTURE(operation);
            switch (std::uniform_int_distribution<int>(0, 8)(random))
            {
            case 0:
            case 1:
            {
                // The run seals a time before it confirms it.
                const auto next =
                    simulation.current + std::uniform_int_distribution<interfaces::Timestamp>(0, 20)(random);
                simulation.sealedThrough = std::max(simulation.sealedThrough.load(), next);
                simulation.current = next;
                break;
            }
            case 2:
            case 3:
                // The run seals ahead of the time it confirmed.
                simulation.sealedThrough += std::uniform_int_distribution<interfaces::Timestamp>(0, 20)(random);
                break;
            case 4:
            {
                const auto expected = ordinal(readable());
                CHECK(served.watermarks() == std::pair<int64_t, int64_t>{ expected, expected });
                break;
            }
            case 5:
            case 6:
            {
                // An end the simulation can read already, so the read does not wait.
                const auto latest = readable();
                if (latest < 0)
                {
                    break;
                }
                const auto endOrdinal = ordinal(std::uniform_int_distribution<interfaces::Timestamp>(0, latest)(random));
                CHECK(served.watermarks(endOrdinal) == std::pair<int64_t, int64_t>{ endOrdinal, ordinal(latest) });
                break;
            }
            default:
                CHECK(served.simulationTime() == ordinal(readable()));
                break;
            }
        }
    }

    TEST_CASE("Concurrent reads never see the watermarks or the simulation time go back while the run progresses")
    {
        ServedFake served;
        auto& simulation = *served.simulation;
        REQUIRE(simulation.write(interfaces::Query(std::string("/A")), "first", scalar(1.0F), 0));
        simulation.sealedThrough = 0;
        constexpr int kReaders = 4;
        constexpr int kReads = 200;
        // Each reader records every value it was given, in order: read and available watermarks, then the time.
        std::vector<std::vector<int64_t>> seen(kReaders);
        std::atomic<int> failures{ 0 };
        std::atomic<int> finished{ 0 };
        const auto request = readOf({ "first" }, { "/A" });
        wire::ReadSimulationTimeRequest timeRequest;
        timeRequest.set_simulation_id("sim");
        std::vector<std::thread> readers;
        for (int reader = 0; reader < kReaders; ++reader)
        {
            readers.emplace_back(
                [&, reader]
                {
                    for (int read = 0; read < kReads; ++read)
                    {
                        FakeServerCall readCall;
                        wire::ReadWorldStateResponse response;
                        FakeServerCall timeCall;
                        wire::ReadSimulationTimeResponse time;
                        if (served.listener->handler->readWorldState(readCall, request, response).code !=
                                ovsim::CallCode::eOk ||
                            served.listener->handler->readSimulationTime(timeCall, timeRequest, time).code !=
                                ovsim::CallCode::eOk)
                        {
                            ++failures;
                            continue;
                        }
                        seen[reader].insert(
                            seen[reader].end(), { response.read_watermark_ns(), response.available_watermark_ns(),
                                                  time.simulation_time_ns() });
                    }
                    ++finished;
                });
        }
        // The run seals each step, then confirms it, until every reader is done.
        interfaces::Timestamp last = 0;
        while (finished < kReaders)
        {
            last += 10;
            simulation.sealedThrough = last;
            std::this_thread::yield();
            simulation.current = last;
        }
        for (auto& thread : readers)
        {
            thread.join();
        }
        CHECK_EQ(failures.load(), 0);
        for (const auto& values : seen)
        {
            CHECK(std::is_sorted(values.begin(), values.end()));
        }
        CHECK(served.watermarks() == std::pair<int64_t, int64_t>{ last + 2, last + 2 });
    }

    TEST_CASE("A server that accepts control needs a simulation that can be controlled")
    {
        auto config = configWith(std::make_shared<FakeListener>());
        config.acceptControl = true;
        const auto started = startFake(std::make_shared<FakeSimulation>(), config);
        REQUIRE_FALSE(started);
        CHECK_EQ(started.getError().code, StatusCode::eInvalidArgument);
    }

    TEST_CASE("Server configuration is validated before the listener starts")
    {
        auto simulation = std::make_shared<FakeSimulation>();
        auto listener = std::make_shared<FakeListener>();
        const auto started = [&](std::shared_ptr<FakeSimulation> served, auto change)
        {
            auto config = configWith(listener);
            config.maximumWait = std::chrono::seconds(1);
            change(config);
            return startFake(std::move(served), config).getError().code;
        };
        using Config = server::SimulationServerConfig;
        CHECK_EQ(started(nullptr, [](Config&) {}), StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [](Config& config) { config.simulationId.clear(); }), StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [](Config& config) { config.accessToken = "short"; }), StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [](Config& config) { config.maximumWait = std::chrono::milliseconds(0); }),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [](Config& config) { config.listeners.clear(); }), StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [](Config& config) { config.listeners.push_back(nullptr); }),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation, [&](Config& config) { config.listeners.push_back(listener); }),
                 StatusCode::eInvalidArgument);
        // A later listener without every capability refuses the server before any listener starts.
        auto lacking = std::make_shared<FakeListener>();
        lacking->capabilities.trailingMetadata = false;
        CHECK_EQ(started(simulation, [&](Config& config) { config.listeners.push_back(lacking); }),
                 StatusCode::eNotSupported);
        // A null or repeated listener is refused as invalid wherever it is listed, even after one that lacks a
        // capability.
        CHECK_EQ(started(simulation,
                         [&](Config& config) {
                             config.listeners = { lacking, nullptr };
                         }),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(started(simulation,
                         [&](Config& config) {
                             config.listeners = { lacking, lacking };
                         }),
                 StatusCode::eInvalidArgument);
        listener->capabilities.trailingMetadata = false;
        CHECK_EQ(started(simulation, [](Config&) {}), StatusCode::eNotSupported);
        CHECK_EQ(listener->starts, 0);
        CHECK_EQ(lacking->starts, 0);
    }

    TEST_CASE("A server starts its listener with its handler, and shutting down twice shuts it down once")
    {
        auto listener = std::make_shared<FakeListener>();
        auto started = startFake(std::make_shared<FakeSimulation>(), configWith(listener));
        REQUIRE(started.hasValue());
        CHECK_EQ(listener->starts, 1);
        CHECK_NE(listener->handler, nullptr);
        started.getValue()->shutdown();
        started.getValue()->shutdown();
        CHECK_EQ(listener->shutdowns, 1);
        CHECK_EQ(listener->handler, nullptr);
        started.getValue().reset();
        CHECK_EQ(listener->shutdowns, 1);
    }

    TEST_CASE("A server starts every listener with its one handler, in order, and shuts each down once")
    {
        std::vector<std::shared_ptr<FakeListener>> listeners{ std::make_shared<FakeListener>(),
                                                              std::make_shared<FakeListener>(),
                                                              std::make_shared<FakeListener>() };
        auto config = configWith(listeners[0]);
        config.listeners.assign(listeners.begin(), listeners.end());
        auto started = startFake(std::make_shared<FakeSimulation>(), config);
        REQUIRE(started.hasValue());
        for (const auto& listener : listeners)
        {
            CHECK_EQ(listener->starts, 1);
            // One handler serves every listener, so its participants and control are shared.
            CHECK_EQ(listener->handler, listeners[0]->handler);
        }
        CHECK_NE(listeners[0]->handler, nullptr);
        started.getValue()->shutdown();
        started.getValue().reset();
        for (const auto& listener : listeners)
        {
            CHECK_EQ(listener->shutdowns, 1);
            CHECK_EQ(listener->handler, nullptr);
        }
    }

    TEST_CASE("A listener that fails to start shuts down the listeners started before it, and starts no later one")
    {
        std::vector<std::shared_ptr<FakeListener>> listeners{ std::make_shared<FakeListener>(),
                                                              std::make_shared<FakeListener>(),
                                                              std::make_shared<FakeListener>() };
        listeners[1]->refuseStart = true;
        auto config = configWith(listeners[0]);
        config.listeners.assign(listeners.begin(), listeners.end());
        const auto started = startFake(std::make_shared<FakeSimulation>(), config);
        REQUIRE_FALSE(started);
        CHECK_EQ(started.getError().code, StatusCode::ePreconditionFailed);
        CHECK_EQ(listeners[0]->starts, 1);
        CHECK_EQ(listeners[0]->shutdowns, 1);
        CHECK_EQ(listeners[0]->handler, nullptr);
        // The listener that failed to start is not shut down, and the one after it never starts.
        CHECK_EQ(listeners[1]->starts, 1);
        CHECK_EQ(listeners[1]->shutdowns, 0);
        CHECK_EQ(listeners[2]->starts, 0);
        CHECK_EQ(listeners[2]->shutdowns, 0);
    }

    TEST_CASE("A server serves through each of several GrpcListeners, and a refused one frees the others' ports")
    {
        auto simulation = std::make_shared<FakeSimulation>();
        auto first = grpcListener();
        auto second = grpcListener();
        auto config = configWith(first);
        config.listeners.push_back(second);
        auto started = startFake(simulation, config);
        REQUIRE(started.hasValue());
        const int ports[] = { first->getPort(), second->getPort() };
        CHECK_NE(ports[0], ports[1]);
        for (const int port : ports)
        {
            REQUIRE_GT(port, 0);
            CHECK_EQ(readSimulationTime(port, "other").code, ovsim::CallCode::eNotFound);
        }
        started.getValue()->shutdown();
        for (const int port : ports)
        {
            CHECK_EQ(readSimulationTime(port, "sim").code, ovsim::CallCode::eUnavailable);
        }

        // A server whose second listener cannot listen frees the first listener's address again.
        auto bound = grpcListener();
        auto refused = configWith(bound);
        refused.listeners.push_back(grpcListener("not an address"));
        const auto failed = startFake(simulation, refused);
        REQUIRE_FALSE(failed);
        CHECK_EQ(failed.getError().code, StatusCode::ePreconditionFailed);
        const int freed = bound->getPort();
        REQUIRE_GT(freed, 0);
        auto again = startFake(simulation, configWith(grpcListener("127.0.0.1:" + std::to_string(freed))));
        REQUIRE(again.hasValue());
        CHECK_EQ(readSimulationTime(freed, "other").code, ovsim::CallCode::eNotFound);
    }

    TEST_CASE("A server serves through the GrpcListener it is given, on the port the listener bound")
    {
        auto listener = grpcListener();
        CHECK_EQ(listener->getPort(), 0);
        auto started = startFake(std::make_shared<FakeSimulation>(), configWith(listener));
        REQUIRE(started.hasValue());
        const int port = listener->getPort();
        REQUIRE_GT(port, 0);
        // Only the server answers a simulation it does not serve with NOT_FOUND.
        CHECK_EQ(readSimulationTime(port, "other").code, ovsim::CallCode::eNotFound);
        started.getValue()->shutdown();
        CHECK_EQ(readSimulationTime(port, "sim").code, ovsim::CallCode::eUnavailable);
    }

    TEST_CASE("A listener that cannot listen, or that serves another server, does not start a server")
    {
        auto simulation = std::make_shared<FakeSimulation>();
        const auto unbound = startFake(simulation, configWith(grpcListener("not an address"))).getError().code;
        CHECK_EQ(unbound, StatusCode::ePreconditionFailed);

        auto listener = grpcListener();
        auto first = startFake(simulation, configWith(listener));
        REQUIRE(first.hasValue());
        const auto second = startFake(simulation, configWith(listener));
        REQUIRE_FALSE(second);
        CHECK_EQ(second.getError().code, StatusCode::ePreconditionFailed);
        // The refused server leaves the first one serving.
        CHECK_EQ(readSimulationTime(listener->getPort(), "other").code, ovsim::CallCode::eNotFound);
    }

    TEST_CASE("A plain read waiting behind a native step when the simulation closes is refused because its run retired")
    {
        namespace stage = isaacsim::usd::ovstage;
        using namespace std::chrono_literals;
        const auto stageId = stage::createSimulationStage();
        stage::definePrim(stageId, "/Body", "Xform");
        auto simulation =
            std::shared_ptr<isaacsim::simulation::Simulation>(new isaacsim::simulation::Simulation(stageId),
                                                              [stageId](isaacsim::simulation::Simulation* value)
                                                              {
                                                                  delete value;
                                                                  stage::closeStage(stageId);
                                                              });
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("native", std::make_shared<SteppingNative>(), 1));
        auto created = isaacsim::context::local::makeLocalContext(stageId, isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(created);
        auto listener = std::make_shared<FakeListener>();
        auto started = server::SimulationServer::start(simulation, created.getValue(), configWith(listener));
        REQUIRE(started);
        REQUIRE(simulation->play());
        const auto access = stage::lookupRunAccess(stageId).access;
        REQUIRE(access != nullptr);
        // A lease held here keeps the native step waiting; once it waits, a lease on a thread that holds none waits
        // for it too, which a short call scope shows as a timeout.
        std::optional<stage::RunLease> held = access->acquire().getValue();
        bool waiting = false;
        for (int attempt = 0; attempt < 250 && !waiting; ++attempt)
        {
            waiting = std::async(std::launch::async,
                                 [&]
                                 {
                                     const auto scope = isaacsim::common::exceptions::details::enterCallScope(
                                         std::chrono::steady_clock::now() + 20ms, {}, std::nullopt);
                                     const auto lease = access->acquire();
                                     return !lease && lease.getError().code == interfaces::StatusCode::eTimeout;
                                 })
                          .get();
        }
        REQUIRE(waiting);
        auto read = std::async(std::launch::async,
                               [&]
                               {
                                   FakeServerCall call;
                                   wire::ReadWorldStateResponse response;
                                   const auto status = listener->handler->readWorldState(
                                       call, readOf({ "length" }, { "/Body" }), response);
                                   return std::make_pair(status, call.getTrailer(ovsim::g_kStatusDetailsMetadata));
                               });
        CHECK_EQ(read.wait_for(200ms), std::future_status::timeout);
        // close() stops the run, which wakes the read, and then waits for the lease held here.
        auto closed = std::async(std::launch::async, [&] { return simulation->close().hasValue(); });
        const bool answered = read.wait_for(10s) == std::future_status::ready;
        held.reset();
        REQUIRE(answered);
        const auto [status, details] = read.get();
        CHECK_EQ(status.code, ovsim::CallCode::eFailedPrecondition);
        CHECK_EQ(details, std::optional<std::string>("run_retired"));
        CHECK(closed.get());
        started.getValue()->shutdown();
    }
}
