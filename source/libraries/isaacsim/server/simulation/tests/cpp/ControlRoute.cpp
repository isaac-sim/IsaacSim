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
#include <grpcpp/client_context.h>
#include <grpcpp/create_channel.h>
#include <grpcpp/security/credentials.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/Call.hpp>
#include <isaacsim/protocol/ovsim/Columns.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/ControlRoute.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <FakeServerCall.hpp>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace progression = isaacsim::common::interfaces::details::progression;
namespace runtime = isaacsim::simulation;
namespace protocol = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace ovstage = isaacsim::usd::ovstage;
namespace transport = isaacsim::transport::grpc;

using isaacsim::testing::FakeServerCall;

namespace
{

/** @brief A simulation over a new in-memory stage; the stage closes after it. */
std::shared_ptr<runtime::Simulation> makeHostSimulation()
{
    const auto stageId = ovstage::createSimulationStage();
    return std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId, 60s, 15s),
                                                [stageId](runtime::Simulation* simulation)
                                                {
                                                    delete simulation;
                                                    ovstage::closeStage(stageId);
                                                });
}

/** @brief Serve a simulation through the host's context over its stage, which the server holds until it shuts down. */
interfaces::Result<std::unique_ptr<server::SimulationServer>> serve(const std::shared_ptr<runtime::Simulation>& simulation,
                                                                    server::SimulationServerConfig config)
{
    auto context = isaacsim::context::local::makeLocalContext(
        simulation->servedStageId(), isaacsim::context::usd::Backend::eOvStage);
    REQUIRE(context.hasValue());
    return server::SimulationServer::start(simulation, context.getValue(), std::move(config));
}

/** @brief A simulation served by a server that accepts control. */
struct ControlHost
{
    ControlHost() : simulation(makeHostSimulation())
    {
        REQUIRE(simulation->create());
        auto created = transport::GrpcListener::create({});
        REQUIRE(created.hasValue());
        listener = created.getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        config.acceptControl = true;
        auto started = serve(simulation, config);
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
    }

    std::shared_ptr<runtime::Simulation> simulation;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
};

/**
 * @brief Delegates to a simulation's control, but once armed, holds the next snapshot it reads until released, so the
 * test can change the run between the read of a snapshot and its publication.
 */
class GatedControl : public interfaces::ISimulationControl
{
public:
    explicit GatedControl(interfaces::ISimulationControl& inner) : m_inner(inner)
    {
    }
    interfaces::Result<interfaces::SimulationTiming> inspectTiming() const override
    {
        ++m_snapshots;
        auto timing = m_inner.inspectTiming();
        if (m_armed.exchange(false))
        {
            m_read.set_value();
            // Bounded, so a route that blocks the release behind this read fails the test instead of hanging it.
            m_release.get_future().wait_for(10s);
        }
        return timing;
    }
    interfaces::Result<void> stepTo(interfaces::Timestamp target) override
    {
        return m_inner.stepTo(target);
    }
    interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> stepToAsync(
        interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> completion) override
    {
        return m_inner.stepToAsync(target, std::move(completion));
    }
    interfaces::Result<std::optional<interfaces::Timestamp>> runUntil(std::optional<interfaces::Timestamp> target) override
    {
        return m_inner.runUntil(target);
    }
    interfaces::Result<void> pause() override
    {
        return m_inner.pause();
    }
    interfaces::Result<interfaces::SimulationTiming> waitForRunChange(const interfaces::SimulationTiming& seen,
                                                                      interfaces::Duration timeout) override
    {
        return m_inner.waitForRunChange(seen, timeout);
    }
    /** @brief Hold the next snapshot read; the future is ready once it was read. Call once. */
    std::future<void> arm()
    {
        m_armed = true;
        return m_read.get_future();
    }
    /** @brief Snapshots read so far. */
    int snapshots() const
    {
        return m_snapshots;
    }
    /** @brief Let a held snapshot go; later calls do nothing. */
    void release()
    {
        if (!m_released.exchange(true))
        {
            m_release.set_value();
        }
    }

private:
    interfaces::ISimulationControl& m_inner;
    mutable std::atomic<bool> m_armed{ false };
    mutable std::promise<void> m_read;
    mutable std::promise<void> m_release;
    std::atomic<bool> m_released{ false };
    mutable std::atomic<int> m_snapshots{ 0 };
};

/** @brief Releases a gated control and stops its simulation on every exit, before the reads waiting on it are joined.
 */
struct ReleaseOnExit
{
    GatedControl& control;
    interfaces::ISimulation& simulation;
    ~ReleaseOnExit()
    {
        control.release();
        simulation.stop();
    }
};

/** @brief The status of one change-wait read of a control route that answers at once. */
protocol::CallCode readRouteStatus(server::ControlRoute& route)
{
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    FakeServerCall call;
    wire::ReadWorldStateRequest request;
    request.mutable_read()->add_select("__sp:runState");
    wire::ReadWorldStateResponse response;
    return route.answer(call, std::numeric_limits<int64_t>::max(), request, response).code;
}

/** @brief The run state and the version of one change-wait read of a control route after `seen`. */
std::pair<std::string, int64_t> readRoute(server::ControlRoute& route, int64_t seen)
{
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    FakeServerCall call;
    wire::ReadWorldStateRequest request;
    request.mutable_read()->add_select("__sp:runState");
    request.set_max_wait_ms(5000);
    wire::ReadWorldStateResponse response;
    int64_t version = 0;
    const auto status = route.answer(call, seen, request, response, &version);
    // After the run's end, a read answers the run's end, which no later version follows.
    if (status.code == protocol::CallCode::eFailedPrecondition)
    {
        const bool stopped = status.message == "the simulation run stopped";
        REQUIRE((stopped || status.message == "the simulation run failed"));
        return { stopped ? "stopped" : "failed", std::numeric_limits<int64_t>::max() };
    }
    REQUIRE(status.ok());
    REQUIRE_EQ(response.result_sets_size(), 1);
    const auto state = protocol::decodeValues(response.result_sets(0).columns(1));
    REQUIRE(state);
    return { std::get<interfaces::Values::StringList>(state.getValue().getStorage()).at(0), version };
}

/** @brief Send a control route a command to run until a time. */
protocol::CallStatus commandRunUntil(server::ControlRoute& route, int64_t time)
{
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    FakeServerCall call;
    wire::WriteWorldStateRequest command;
    command.set_simulation_id("sim");
    auto* update = command.add_write()->mutable_update();
    update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
    REQUIRE(protocol::encodeValues(
        interfaces::Values(interfaces::Values::StringList{ "/__sp" }), *update->mutable_keys()->mutable_values()));
    auto* column = update->add_values();
    column->mutable_attribute()->set_attribute_name("__sp:requestedRunUntilNs");
    REQUIRE(protocol::encodeValues(
        interfaces::Values(array::Array(std::vector<int64_t>{ time })), *column->mutable_values()));
    return route.write(call, command);
}

/** @brief Send a control route a command to change the run's state, `running`, `paused` or `stopped`. */
protocol::CallStatus commandState(server::ControlRoute& route, std::string state)
{
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    FakeServerCall call;
    wire::WriteWorldStateRequest command;
    command.set_simulation_id("sim");
    auto* update = command.add_write()->mutable_update();
    update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
    REQUIRE(protocol::encodeValues(
        interfaces::Values(interfaces::Values::StringList{ "/__sp" }), *update->mutable_keys()->mutable_values()));
    auto* column = update->add_values();
    column->mutable_attribute()->set_attribute_name("__sp:requestedState");
    interfaces::Values values(interfaces::Values::StringList{ std::move(state) });
    values.setTypeName(std::string("token"));
    REQUIRE(protocol::encodeValues(values, *column->mutable_values()));
    return route.write(call, command);
}

/** @brief Host-driven participant whose initialization signals entered and then waits until released. */
class HeldInitialization final : public interfaces::IViewParticipant
{
public:
    interfaces::Result<void> initialize(std::shared_ptr<interfaces::ISimulationView> /*data*/) override
    {
        entered.set_value();
        // Bounded, so a test that fails before releasing it reports instead of hanging.
        static_cast<void>(released.get_future().wait_for(10s));
        return {};
    }
    interfaces::Result<interfaces::Timestamp> getNextActivationTime() const override
    {
        return m_next.load();
    }
    interfaces::Result<bool> execute(const interfaces::ParticipantActivation& activation) override
    {
        m_next = activation.time + 10;
        return false;
    }
    interfaces::Result<void> close() override
    {
        return {};
    }

    std::promise<void> entered;
    std::promise<void> released;

private:
    std::atomic<interfaces::Timestamp> m_next{ 0 };
};

} // namespace

TEST_SUITE("isaacsim.server.simulation.ControlRoute")
{
    TEST_CASE("The control route checks its commands and reads")
    {
        namespace wire = nvidia::omniverse::simulation::worldstate::v1;
        ControlHost host;
        auto stub = wire::WorldStateService::NewStub(::grpc::CreateChannel(
            "127.0.0.1:" + std::to_string(host.listener->getPort()), ::grpc::InsecureChannelCredentials()));
        const auto routed = [](::grpc::ClientContext& context, std::optional<std::string> seen = std::nullopt)
        {
            context.AddMetadata(std::string(protocol::g_kParticipantIdMetadata), "__cp");
            if (seen)
            {
                context.AddMetadata(std::string(protocol::g_kChangeWaitMetadata), *seen);
            }
        };
        // One update of /__sp, with the given keys and columns; the last refusal's message.
        std::string lastMessage;
        const auto command = [&](std::string key, std::vector<std::pair<std::string, interfaces::Values>> columns)
        {
            wire::WriteWorldStateRequest request;
            request.set_simulation_id("sim");
            auto* update = request.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(protocol::encodeValues(interfaces::Values(interfaces::Values::StringList{ std::move(key) }),
                                           *update->mutable_keys()->mutable_values()));
            for (auto& [name, values] : columns)
            {
                auto* column = update->add_values();
                column->mutable_attribute()->set_attribute_name(name);
                REQUIRE(protocol::encodeValues(values, *column->mutable_values()));
            }
            ::grpc::ClientContext context;
            routed(context);
            wire::WriteWorldStateResponse response;
            const auto status = stub->WriteWorldState(&context, request, &response);
            lastMessage = status.error_message();
            return status.error_code();
        };
        const auto token = [](std::string value)
        {
            interfaces::Values values(interfaces::Values::StringList{ std::move(value) });
            values.setTypeName(std::string("token"));
            return values;
        };
        const auto int64 = [](int64_t value) { return interfaces::Values(array::Array(std::vector<int64_t>{ value })); };
        const auto invalid = ::grpc::StatusCode::INVALID_ARGUMENT;
        CHECK_EQ(command("/__sp/other", { { "__sp:requestedState", token("running") } }), invalid);
        CHECK_EQ(command("/__sp", {}), invalid);
        CHECK_EQ(command("/__sp", { { "__sp:runState", token("running") } }), invalid);
        // `failed` parses, but the server cannot enact it: refused, also beside a run-until time, which then does not
        // start the run.
        CHECK_EQ(command("/__sp", { { "__sp:requestedState", token("failed") } }), invalid);
        CHECK(lastMessage.find("'__sp:requestedState' is one of 'running', 'paused' or 'stopped'") != std::string::npos);
        CHECK_EQ(command("/__sp", { { "__sp:requestedState", token("failed") },
                                    { "__sp:requestedRunUntilNs", int64(50'000'000) } }),
                 invalid);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        CHECK_EQ(command("/__sp", { { "__sp:requestedState", int64(1) } }), invalid);
        CHECK_EQ(command("/__sp", { { "__sp:requestedRunUntilNs", token("running") } }), invalid);
        CHECK_EQ(command("/__sp",
                         { { "__sp:requestedState", token("running") }, { "__sp:requestedState", token("paused") } }),
                 invalid);
        CHECK(lastMessage.find("'__sp:requestedState' more than once") != std::string::npos);
        CHECK_EQ(command("/__sp", { { "__sp:requestedRunUntilNs", int64(5) }, { "__sp:requestedRunUntilNs", int64(6) } }),
                 invalid);
        CHECK(lastMessage.find("'__sp:requestedRunUntilNs' more than once") != std::string::npos);
        // A run-until time at the pause time changes nothing, with `paused` too, and counts as rejected; no time
        // without a `running` request changes nothing.
        CHECK_EQ(
            command("/__sp", { { "__sp:requestedState", token("paused") }, { "__sp:requestedRunUntilNs", int64(0) } }),
            ::grpc::StatusCode::OK);
        CHECK_EQ(command("/__sp", { { "__sp:requestedRunUntilNs", int64(0) } }), ::grpc::StatusCode::OK);
        CHECK_EQ(command("/__sp", { { "__sp:requestedRunUntilNs", int64(progression::g_kNoRunUntilNs) } }),
                 ::grpc::StatusCode::OK);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        CHECK_EQ(host.simulation->getCurrentTime(), 0);

        const auto read = [&](std::optional<std::string> seen, const auto& shape)
        {
            wire::ReadWorldStateRequest request;
            request.set_simulation_id("sim");
            auto* spec = request.mutable_read();
            spec->add_select("usd-path");
            spec->add_select("__sp:runState");
            shape(*spec);
            ::grpc::ClientContext context;
            routed(context, std::move(seen));
            wire::ReadWorldStateResponse response;
            return stub->ReadWorldState(&context, request, &response).error_code();
        };
        const auto plain = [](wire::ReadRequest&) {};
        CHECK_EQ(read(std::nullopt, plain), invalid);
        CHECK_EQ(read(std::string("soon"), plain), invalid);
        CHECK_EQ(read(std::string("1"),
                      [](wire::ReadRequest& spec) { spec.mutable_simulation_time_range()->set_simulation_time_ns(1); }),
                 invalid);
        CHECK_EQ(read(std::string("1"), [](wire::ReadRequest& spec) { spec.add_select("__sp:position"); }), invalid);
        CHECK_EQ(read(std::to_string(std::numeric_limits<int64_t>::max()), plain), ::grpc::StatusCode::OK);
        const auto filtered = [](std::vector<std::string> paths)
        {
            return [paths](wire::ReadRequest& spec)
            { REQUIRE(protocol::encodeQuery(interfaces::Query(interfaces::Paths(paths)), *spec.mutable_filter())); };
        };
        const auto now = std::to_string(std::numeric_limits<int64_t>::max());
        CHECK_EQ(read(now, filtered({ "/__sp" })), ::grpc::StatusCode::OK);
        CHECK_EQ(read(now, filtered({ "/World" })), invalid);
        CHECK_EQ(read(now, filtered({ "/__sp", "/World" })), invalid);
        // A filter that does not decode: `IN` with no operands.
        CHECK_EQ(read(now,
                      [](wire::ReadRequest& spec)
                      {
                          auto* predicate = spec.mutable_filter()->add_predicates();
                          predicate->set_attribute("usd-path");
                          predicate->set_op(wire::IN);
                      }),
                 invalid);
        // A filter that is not a list of paths, though it would find `/__sp`.
        CHECK_EQ(read(now,
                      [](wire::ReadRequest& spec)
                      {
                          auto* predicate = spec.mutable_filter()->add_predicates();
                          predicate->set_attribute("usd-path");
                          predicate->set_op(wire::PREFIX);
                          predicate->mutable_values()->mutable_packed_string()->add_values("/__sp");
                      }),
                 invalid);
    }

    TEST_CASE("Control commands through every listener of a server are one sequence")
    {
        namespace wire = nvidia::omniverse::simulation::worldstate::v1;
        auto simulation = makeHostSimulation();
        REQUIRE(simulation->create());
        // A run needs a participant to play.
        REQUIRE(simulation->attachParticipant("producer", false, 1));
        std::vector<std::shared_ptr<transport::GrpcListener>> listeners;
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.acceptControl = true;
        for (int i = 0; i < 2; ++i)
        {
            auto created = transport::GrpcListener::create({});
            REQUIRE(created.hasValue());
            listeners.push_back(created.getValue());
            config.listeners.push_back(listeners.back());
        }
        auto started = serve(simulation, config);
        REQUIRE(started.hasValue());
        std::vector<std::unique_ptr<wire::WorldStateService::Stub>> stubs;
        for (const auto& listener : listeners)
        {
            stubs.push_back(wire::WorldStateService::NewStub(::grpc::CreateChannel(
                "127.0.0.1:" + std::to_string(listener->getPort()), ::grpc::InsecureChannelCredentials())));
        }
        // Write one column of /__sp through a listener's stub, on the control participant's route.
        const auto command = [&](std::size_t listener, std::string name, interfaces::Values values)
        {
            wire::WriteWorldStateRequest request;
            request.set_simulation_id("sim");
            auto* update = request.add_write()->mutable_update();
            update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
            REQUIRE(protocol::encodeValues(interfaces::Values(interfaces::Values::StringList{ "/__sp" }),
                                           *update->mutable_keys()->mutable_values()));
            auto* column = update->add_values();
            column->mutable_attribute()->set_attribute_name(name);
            REQUIRE(protocol::encodeValues(values, *column->mutable_values()));
            ::grpc::ClientContext context;
            context.AddMetadata(std::string(protocol::g_kParticipantIdMetadata), "__cp");
            wire::WriteWorldStateResponse response;
            return stubs.at(listener)->WriteWorldState(&context, request, &response).error_code();
        };
        const auto requestState = [&](std::size_t listener, std::string state)
        {
            interfaces::Values values(interfaces::Values::StringList{ std::move(state) });
            values.setTypeName(std::string("token"));
            return command(listener, "__sp:requestedState", std::move(values));
        };
        const auto clearRunUntil = [&](std::size_t listener)
        {
            return command(listener, "__sp:requestedRunUntilNs",
                           interfaces::Values(array::Array(std::vector<int64_t>{ progression::g_kNoRunUntilNs })));
        };

        REQUIRE_EQ(requestState(0, "running"), ::grpc::StatusCode::OK);
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::eRunning);
        REQUIRE_EQ(requestState(1, "paused"), ::grpc::StatusCode::OK);
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::ePaused);
        // Clearing the run-until time alone resumes only a run whose last requested state is `running`. The last
        // request, through the other listener, was `paused`, so the run stays paused.
        REQUIRE_EQ(clearRunUntil(0), ::grpc::StatusCode::OK);
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::ePaused);
        REQUIRE_EQ(requestState(1, "running"), ::grpc::StatusCode::OK);
        REQUIRE_EQ(requestState(0, "paused"), ::grpc::StatusCode::OK);
        REQUIRE_EQ(clearRunUntil(1), ::grpc::StatusCode::OK);
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::ePaused);
        started.getValue()->shutdown();
        simulation->stop();
    }

    TEST_CASE("A change-wait read never answers a command's version with the run from before the command")
    {
        auto simulation = makeHostSimulation();
        REQUIRE(simulation->create());
        REQUIRE(simulation->attachParticipant("producer", false, 1));
        GatedControl control(*simulation);
        server::ControlRoute route(simulation.get(), &control, 5s);
        const auto [initial, before] = readRoute(route, std::numeric_limits<int64_t>::max());
        REQUIRE_EQ(initial, "paused");

        // A waiting read holds a snapshot of the paused run while a command starts a run; the command is taken
        // without waiting for the read.
        auto snapshotRead = control.arm();
        auto waiting = std::async(std::launch::async, [&] { return readRoute(route, before); });
        REQUIRE(snapshotRead.wait_for(5s) == std::future_status::ready);
        auto commanding = std::async(std::launch::async, [&] { return commandRunUntil(route, 1'000'000'000); });
        ReleaseOnExit releaseOnExit{ control, *simulation };
        REQUIRE(commanding.wait_for(5s) == std::future_status::ready);
        REQUIRE(commanding.get().ok());
        REQUIRE_EQ(simulation->getState(), interfaces::SimulationState::eRunning);
        control.release();

        // The read answers the command's change with the run it started, not with the snapshot taken before it.
        REQUIRE(waiting.wait_for(5s) == std::future_status::ready);
        const auto [state, version] = waiting.get();
        CHECK_GT(version, before);
        CHECK_EQ(state, "running");
    }

    TEST_CASE("Of two change-wait reads around a change of the run, the later version answers the later run")
    {
        auto simulation = makeHostSimulation();
        REQUIRE(simulation->create());
        GatedControl control(*simulation);
        server::ControlRoute route(simulation.get(), &control, 5s);
        const auto latest = std::numeric_limits<int64_t>::max();
        const auto [initial, before] = readRoute(route, latest);
        REQUIRE_EQ(initial, "paused");
        // A run-until time at the pause time changes nothing, and counts as rejected.
        CHECK(commandRunUntil(route, 0).ok());
        CHECK_EQ(route.getRejectedRunUntilCount(), 1u);
        CHECK_EQ(readRoute(route, latest).first, "paused");

        // One read holds a snapshot of the paused run while the run stops, and another read follows.
        auto snapshotRead = control.arm();
        auto first = std::async(std::launch::async, [&] { return readRoute(route, latest); });
        REQUIRE(snapshotRead.wait_for(5s) == std::future_status::ready);
        simulation->stop();
        auto second = std::async(std::launch::async, [&] { return readRoute(route, latest); });
        ReleaseOnExit releaseOnExit{ control, *simulation };
        // Gives the second read time to queue behind the first, whose snapshot is held.
        std::this_thread::sleep_for(200ms);
        control.release();
        REQUIRE(first.wait_for(5s) == std::future_status::ready);
        REQUIRE(second.wait_for(5s) == std::future_status::ready);
        const auto [firstState, firstVersion] = first.get();
        const auto [secondState, secondVersion] = second.get();

        // Versions only move forward with the run: the latest one carries the stopped run, and one version one run.
        CHECK_GE(secondVersion, firstVersion);
        CHECK_EQ(secondState, "stopped");
        if (firstVersion == secondVersion)
        {
            CHECK_EQ(firstState, secondState);
        }
    }

    TEST_CASE("Reads queued for a snapshot of the run end without taking one when the route closes")
    {
        auto simulation = makeHostSimulation();
        REQUIRE(simulation->create());
        GatedControl control(*simulation);
        server::ControlRoute route(simulation.get(), &control, 5s);
        // One read holds its snapshot while three more queue behind it, then the route closes.
        auto snapshotRead = control.arm();
        std::vector<std::future<protocol::CallCode>> reads;
        reads.push_back(std::async(std::launch::async, [&] { return readRouteStatus(route); }));
        REQUIRE(snapshotRead.wait_for(5s) == std::future_status::ready);
        for (int i = 0; i < 3; ++i)
        {
            reads.push_back(std::async(std::launch::async, [&] { return readRouteStatus(route); }));
        }
        ReleaseOnExit releaseOnExit{ control, *simulation };
        std::this_thread::sleep_for(200ms);
        route.close();
        control.release();
        for (auto& read : reads)
        {
            REQUIRE(read.wait_for(5s) == std::future_status::ready);
            CHECK_EQ(read.get(), protocol::CallCode::eUnavailable);
        }
        // The held snapshot is the only one: the queued reads take none, which for a joined simulation are host reads.
        CHECK_EQ(control.snapshots(), 1);
    }

    TEST_CASE("A pause that waits for an open initialization reads as running, and an earlier run-until is not rejected")
    {
        auto simulation = makeHostSimulation();
        REQUIRE(simulation->create());
        auto participant = std::make_shared<HeldInitialization>();
        REQUIRE(simulation->attachParticipant("held", participant, 1));
        server::ControlRoute route(simulation.get(), simulation.get(), 5s);
        // Releases the initialization and stops the run on every exit, so a failed check does not hang the test.
        struct ReleaseOnExit
        {
            HeldInitialization& participant;
            runtime::Simulation& simulation;
            bool released = false;
            void release()
            {
                if (!std::exchange(released, true))
                {
                    participant.released.set_value();
                }
            }
            ~ReleaseOnExit()
            {
                release();
                simulation.stop();
            }
        } releaseOnExit{ *participant, *simulation };
        REQUIRE(commandState(route, "running").ok());
        REQUIRE(participant->entered.get_future().wait_for(10s) == std::future_status::ready);
        REQUIRE(commandState(route, "paused").ok());
        const auto [pausing, version] = readRoute(route, std::numeric_limits<int64_t>::max());
        CHECK_EQ(pausing, "running");
        CHECK(simulation->inspectTiming().getValue().activeTarget == std::optional<interfaces::Timestamp>{ 0 });
        // While the pause waits, a run-until time at the pause time is raised to it and changes nothing.
        CHECK(commandRunUntil(route, 0).ok());
        CHECK_EQ(route.getRejectedRunUntilCount(), 0u);
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::eRunning);
        CHECK(simulation->inspectTiming().getValue().activeTarget == std::optional<interfaces::Timestamp>{ 0 });
        // Once the initialization ends, a change-wait read answers the pause.
        auto waiting = std::async(std::launch::async, [&] { return readRoute(route, version); });
        releaseOnExit.release();
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        auto [paused, after] = waiting.get();
        while (paused == "running" && after != std::numeric_limits<int64_t>::max())
        {
            std::tie(paused, after) = readRoute(route, after);
        }
        CHECK_EQ(paused, "paused");
        CHECK_EQ(simulation->getState(), interfaces::SimulationState::ePaused);
    }
}
