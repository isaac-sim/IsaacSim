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
#include <grpcpp/security/server_credentials.h>
#include <grpcpp/server.h>
#include <grpcpp/server_builder.h>
#include <grpcpp/server_context.h>
#include <grpcpp/support/status.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/context/remote/RemoteSimulationControl.hpp>
#include <isaacsim/context/remote/RemoteSimulationData.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/Metadata.hpp>
#include <isaacsim/protocol/ovsim/ValueCodec.hpp>
#include <isaacsim/protocol/ovsim/Wire.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <nvidia/omniverse/simulation/worldstate/v1/worldstate.grpc.pb.h>

#include <FakeConnection.hpp>
#include <IsaacSimTest.hpp>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <future>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

using namespace std::chrono_literals;
namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace protocol = isaacsim::protocol::ovsim;
namespace server = isaacsim::server::simulation;
namespace transport = isaacsim::transport::grpc;
namespace remote = isaacsim::context::remote;
namespace ovstage = isaacsim::usd::ovstage;
using interfaces::StatusCode;
using isaacsim::testing::FakeConnection;

namespace
{

/** @brief A gRPC connection to an address; nothing is sent before the first call. */
std::shared_ptr<transport::GrpcConnection> connectTo(const std::string& target)
{
    auto created = transport::GrpcConnection::create({ target });
    REQUIRE(created.hasValue());
    return created.getValue();
}

/** @brief A simulation over a new in-memory stage with /Sensor, /Controller and `extraPrims` prims /P0...; the stage
 * closes after it. */
std::shared_ptr<runtime::Simulation> makeHostSimulation(size_t extraPrims = 0)
{
    const auto stageId = ovstage::createSimulationStage();
    for (size_t index = 0; index < extraPrims; ++index)
    {
        ovstage::definePrim(stageId, "/P" + std::to_string(index), "Xform");
    }
    ovstage::definePrim(stageId, "/Sensor", "Xform");
    ovstage::definePrim(stageId, "/Controller", "Xform");
    return std::shared_ptr<runtime::Simulation>(new runtime::Simulation(stageId, 60s, 15s),
                                                [stageId](runtime::Simulation* simulation)
                                                {
                                                    delete simulation;
                                                    ovstage::closeStage(stageId);
                                                });
}

interfaces::Values integer(int value)
{
    return interfaces::Values(array::Array(std::vector<int>{ value }));
}

int integerOf(const interfaces::Values& values)
{
    return std::get<array::Array>(values.getStorage()).flatten().get<std::vector<int>>().front();
}

/** @brief Settings of an endpoint of participant `participantId` of simulation `sim` at `target`. */
remote::RemoteExecutionEndpointConfig endpointConfig(std::string target, std::string participantId)
{
    remote::RemoteExecutionEndpointConfig config;
    config.connection = connectTo(target);
    config.simulationId = "sim";
    config.participantId = std::move(participantId);
    config.pollInterval = 50ms;
    return config;
}

/** @brief Stops a simulation when it goes out of scope, so a failed check cannot leave its participants waiting. */
struct StopOnExit
{
    runtime::Simulation& simulation;
    ~StopOnExit()
    {
        simulation.stop();
    }
};

/** @brief A host that serves its participants to other processes, and client endpoints of them. */
struct Host
{
    /** @brief Serve the participants of `remote`, each bound with its context: the host decides their binding. */
    explicit Host(std::vector<interfaces::SimulationViewContext> remote,
                  bool acceptControl = false,
                  std::string accessToken = "",
                  size_t extraPrims = 0)
        : simulation(makeHostSimulation(extraPrims))
    {
        REQUIRE(simulation->create());
        listener = transport::GrpcListener::create({}).getValue();
        server::SimulationServerConfig config;
        config.simulationId = "sim";
        config.listeners = { listener };
        config.acceptControl = acceptControl;
        config.accessToken = std::move(accessToken);
        config.bindParticipant = [simulation = simulation, remote](const std::string& participantId)
            -> interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>
        {
            for (const auto& context : remote)
            {
                if (context.identity == participantId)
                {
                    return simulation->bindEndpoint(context);
                }
            }
            return interfaces::Unexpected(interfaces::Status{ StatusCode::eNotFound, "not served", {} });
        };
        auto made = isaacsim::context::local::makeLocalContext(
            simulation->servedStageId(), isaacsim::context::usd::Backend::eOvStage);
        REQUIRE(made.hasValue());
        context = made.getValue();
        auto started = server::SimulationServer::start(simulation, context, config);
        REQUIRE(started.hasValue());
        grpcServer = std::move(started.getValue());
    }

    std::shared_ptr<remote::RemoteExecutionEndpoint> connect(const std::string& participantId) const
    {
        auto endpoint = remote::RemoteExecutionEndpoint::connect(
            endpointConfig("127.0.0.1:" + std::to_string(listener->getPort()), participantId));
        REQUIRE(endpoint.hasValue());
        return endpoint.getValue();
    }

    std::shared_ptr<runtime::Simulation> simulation;
    /** @brief The host's context over the simulation's stage, which the server serves the run through. */
    std::shared_ptr<isaacsim::context::local::LocalContext> context;
    std::shared_ptr<transport::GrpcListener> listener;
    std::unique_ptr<server::SimulationServer> grpcServer;
};

using Commands = std::vector<std::pair<interfaces::Timestamp, int>>;

/**
 * @brief Run a 60 Hz producer and a controller, in-process or served to a remote endpoint, for 100 ms.
 * @return The controller's activations: its time and the command it wrote.
 */
Commands runController(bool remote, bool reactive)
{
    Host host({ reactive ? interfaces::SimulationViewContext{ "controller" } :
                           interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
    auto& simulation = *host.simulation;
    REQUIRE(simulation.attachParticipant("producer", false, 1));
    REQUIRE(simulation.attachParticipant(
        "controller", reactive, 2, reactive ? std::vector<std::string>{ "producer" } : std::vector<std::string>{}));
    auto producer =
        simulation.bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } }).getValue();
    std::shared_ptr<remote::RemoteExecutionEndpoint> endpoint;
    std::shared_ptr<runtime::SimulationView> controller;
    if (remote)
    {
        endpoint = host.connect("controller");
        controller = runtime::SimulationView::create(endpoint).getValue();
    }
    else
    {
        auto context = reactive ? interfaces::SimulationViewContext{ "controller" } :
                                  interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } };
        controller = simulation.bindView(context).getValue();
    }

    auto producing =
        std::async(std::launch::async,
                   [&]
                   {
                       int count = 0;
                       while (producer->step().getValue())
                       {
                           // Every third activation publishes nothing.
                           if (++count % 3 != 0)
                           {
                               producer->write(std::string("/Sensor"), "observation", integer(count)).getValue();
                           }
                       }
                   });
    auto controlling =
        std::async(std::launch::async,
                   [&]
                   {
                       Commands commands;
                       while (controller->step().getValue())
                       {
                           auto observation = controller->read(std::string("/Sensor"), "observation");
                           const int command = observation ? integerOf(observation.getValue()) * 10 : -1;
                           controller->write(std::string("/Controller"), "command", integer(command)).getValue();
                           commands.emplace_back(controller->getCurrentTime(), command);
                       }
                       return commands;
                   });
    REQUIRE(simulation.step(interfaces::Duration(100'000'000)));
    simulation.stop();
    producing.get();
    auto commands = controlling.get();
    CHECK(integerOf(
              host.context->read(interfaces::Query("/Controller"), "command", simulation.getCurrentTime()).getValue()) ==
          commands.back().second);
    if (endpoint)
    {
        auto binding = endpoint->getBinding();
        REQUIRE(binding);
        CHECK_EQ(binding.getValue().identity, "controller");
        CHECK_EQ(binding.getValue().position, 2u);
        CHECK_EQ(binding.getValue().reactive, reactive);
        CHECK_EQ(binding.getValue().producers,
                 reactive ? std::vector<std::string>{ "producer" } : std::vector<std::string>{});
        CHECK_EQ(binding.getValue().rate.has_value(), !reactive);
    }
    return commands;
}

/** @brief What a participant with an initialization activation saw, and what a participant after it read. */
struct Initialized
{
    /** @brief The initializing participant's activation times. */
    std::vector<interfaces::Timestamp> times;
    /** @brief The command a fixed-rate reader read at time zero. */
    int command{ 0 };
};

/**
 * @brief Run a participant with an initialization activation, in-process or served to a remote endpoint, that writes a
 * command during it, and a reader that reads the command at time zero, for 50 ms.
 */
Initialized runInitialization(bool remote)
{
    const interfaces::SimulationViewContext context{ "setup", interfaces::RationalRate{ 30, 1 } };
    Host host({ context });
    auto& simulation = *host.simulation;
    REQUIRE(simulation.attachParticipant("setup", false, 1, {}, true));
    REQUIRE(simulation.attachParticipant("reader", false, 2));
    auto reader =
        simulation.bindView(interfaces::SimulationViewContext{ "reader", interfaces::RationalRate{ 60, 1 } }).getValue();
    std::shared_ptr<runtime::SimulationView> setup =
        remote ? runtime::SimulationView::create(host.connect("setup")).getValue() :
                 simulation.bindView(context).getValue();
    auto initializing = std::async(std::launch::async,
                                   [&]
                                   {
                                       std::vector<interfaces::Timestamp> times;
                                       while (setup->step().getValue())
                                       {
                                           times.push_back(setup->getCurrentTime());
                                           if (times.size() == 1)
                                           {
                                               setup->write(std::string("/Controller"), "command", integer(5)).getValue();
                                           }
                                       }
                                       return times;
                                   });
    auto reading = std::async(std::launch::async,
                              [&]
                              {
                                  int command = 0;
                                  while (reader->step().getValue())
                                  {
                                      if (reader->getCurrentTime() == 0)
                                      {
                                          command =
                                              integerOf(reader->read(std::string("/Controller"), "command").getValue());
                                      }
                                  }
                                  return command;
                              });
    REQUIRE(simulation.step(interfaces::Duration(50'000'000)));
    simulation.stop();
    return { initializing.get(), reading.get() };
}

/** @brief The answer of one raw control command: its gRPC code and its `isaac-component-run-state` trailer. */
struct CommandReply
{
    ::grpc::StatusCode code;
    std::string runState;
};

/** @brief Send a server's control route one command of a state, a run-until time, or both. */
CommandReply rawCommand(const std::string& target, std::optional<std::string> state, std::optional<int64_t> runUntil)
{
    namespace wire = nvidia::omniverse::simulation::worldstate::v1;
    auto stub = wire::WorldStateService::NewStub(::grpc::CreateChannel(target, ::grpc::InsecureChannelCredentials()));
    wire::WriteWorldStateRequest request;
    request.set_simulation_id("sim");
    auto* update = request.add_write()->mutable_update();
    update->mutable_keys()->mutable_attribute()->set_attribute_name("usd-path");
    REQUIRE(protocol::encodeValues(
        interfaces::Values(interfaces::Values::StringList{ "/__sp" }), *update->mutable_keys()->mutable_values()));
    if (state)
    {
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name("__sp:requestedState");
        interfaces::Values token(interfaces::Values::StringList{ *state });
        token.setTypeName(std::string("token"));
        REQUIRE(protocol::encodeValues(token, *column->mutable_values()));
    }
    if (runUntil)
    {
        auto* column = update->add_values();
        column->mutable_attribute()->set_attribute_name("__sp:requestedRunUntilNs");
        REQUIRE(protocol::encodeValues(
            interfaces::Values(array::Array(std::vector<int64_t>{ *runUntil })), *column->mutable_values()));
    }
    ::grpc::ClientContext context;
    context.AddMetadata("participant_id", "__cp");
    wire::WriteWorldStateResponse response;
    const auto status = stub->WriteWorldState(&context, request, &response);
    const auto& trailers = context.GetServerTrailingMetadata();
    const auto runState = trailers.find("isaac-component-run-state");
    return { status.error_code(),
             runState == trailers.end() ? std::string() : std::string(runState->second.data(), runState->second.size()) };
}

/**
 * @brief A participant route that answers as scripted, for checks of what a remote endpoint sends and accepts.
 * @details The run barrier answers participant `physics` at position 0, fixed-rate, with the scripted latency pair; an
 * activation read opens the activation at activationTime; writes are recorded and answered by writeAnswer, or OK.
 */
class ScriptedParticipantService final : public nvidia::omniverse::simulation::worldstate::v1::WorldStateService::Service
{
public:
    std::mutex mutex;
    int64_t latency = 0;
    /** @brief The served `__sp:latencyMinDivisor`; none leaves it out. */
    std::optional<int64_t> latencyDivisor = 1;
    int64_t activationTime = 0;
    std::vector<nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest> writes;
    std::function<::grpc::Status(::grpc::ServerContext&)> writeAnswer;
    /** @brief Answers activation reads instead of opening one, when set. */
    std::function<::grpc::Status(::grpc::ServerContext&)> activationAnswer;
    /** @brief The `isaac-component-view-terminal` entry of each activation read, or empty without one. */
    std::vector<std::string> viewTerminals;
    /** @brief Answers run barrier reads instead of binding the participant, when set. */
    std::function<::grpc::Status(::grpc::ServerContext&)> barrierAnswer;
    /** @brief Answers attribute reads, when set; they are otherwise unimplemented. */
    std::function<::grpc::Status(nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse&)> readAnswer;

    ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                  const nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateRequest* /*request*/,
                                  nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse* response) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto& metadata = context->client_metadata();
        if (metadata.find("isaac-component-run-barrier") != metadata.end())
        {
            if (barrierAnswer)
            {
                return barrierAnswer(*context);
            }
            auto* set = response->add_result_sets();
            const auto add = [set](const char* name, interfaces::Values values)
            {
                set->add_attributes(name);
                REQUIRE(protocol::encodeValues(values, *set->add_columns()));
            };
            add("usd-path", interfaces::Values(interfaces::Values::StringList{ "/__sp/physics" }));
            add("__sp:position", interfaces::Values(array::Array(std::vector<int64_t>{ 0 })));
            add("__sp:latencyMinNs", interfaces::Values(array::Array(std::vector<int64_t>{ latency })));
            if (latencyDivisor)
            {
                add("__sp:latencyMinDivisor", interfaces::Values(array::Array(std::vector<int64_t>{ *latencyDivisor })));
            }
            return ::grpc::Status::OK;
        }
        if (metadata.find("isaac-component-activation-read") != metadata.end())
        {
            const auto terminal = metadata.find("isaac-component-view-terminal");
            viewTerminals.push_back(terminal == metadata.end() ?
                                        std::string() :
                                        std::string(terminal->second.data(), terminal->second.size()));
            if (activationAnswer)
            {
                return activationAnswer(*context);
            }
            context->AddTrailingMetadata("isaac-component-activation-time-ns", std::to_string(activationTime));
            return ::grpc::Status::OK;
        }
        if (readAnswer)
        {
            return readAnswer(*response);
        }
        return ::grpc::Status(::grpc::StatusCode::UNIMPLEMENTED, "not scripted");
    }

    ::grpc::Status WriteWorldState(::grpc::ServerContext* context,
                                   const nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateRequest* request,
                                   nvidia::omniverse::simulation::worldstate::v1::WriteWorldStateResponse* /*response*/) override
    {
        std::lock_guard<std::mutex> lock(mutex);
        writes.push_back(*request);
        return writeAnswer ? writeAnswer(*context) : ::grpc::Status::OK;
    }
};

/** @brief Serves a ScriptedParticipantService on a local port. */
struct ScriptedHost
{
    ScriptedParticipantService service;
    std::unique_ptr<::grpc::Server> grpcServer;
    std::string target;

    ScriptedHost()
    {
        int port = 0;
        ::grpc::ServerBuilder builder;
        builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &port);
        builder.RegisterService(&service);
        grpcServer = builder.BuildAndStart();
        REQUIRE(grpcServer);
        target = "127.0.0.1:" + std::to_string(port);
    }

    ~ScriptedHost()
    {
        grpcServer->Shutdown();
    }
};

} // namespace

TEST_SUITE("isaacsim.context.remote.remote_participant")
{
    TEST_CASE("A remote participant's initialization activation runs as it would in the host's process")
    {
        const auto local = runInitialization(false);
        const auto remote = runInitialization(true);
        // The first step returns the initialization at -1, whose output the reader sees at time zero.
        CHECK_EQ(local.times, std::vector<interfaces::Timestamp>{ -1, 0, 33'333'333 });
        CHECK_EQ(local.command, 5);
        CHECK_EQ(remote.times, local.times);
        CHECK_EQ(remote.command, local.command);
    }

    TEST_CASE("A remote participant steps as the same participant would in the host's process")
    {
        for (const bool reactive : { false, true })
        {
            CAPTURE(reactive);
            const auto local = runController(false, reactive);
            const auto remote = runController(true, reactive);
            REQUIRE_FALSE(local.empty());
            CHECK_EQ(remote, local);
        }
    }

    TEST_CASE("A remote participant learns the run's failure, and reports its own")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("controller", false, 1));
        auto endpoint = host.connect("controller");
        auto view = runtime::SimulationView::create(endpoint).getValue();
        auto stepping = std::async(std::launch::async,
                                   [&]
                                   {
                                       interfaces::Result<bool> stepped = view->step();
                                       while (stepped && stepped.getValue())
                                       {
                                           stepped = view->step();
                                       }
                                       return stepped;
                                   });
        auto started =
            std::async(std::launch::async, [&] { return simulation.step(interfaces::Duration(1'000'000'000)); });
        // Once the view has stepped past its first activation, at time zero, the host fails the run.
        for (int waited = 0; endpoint->getCurrentTime() == 0 && waited < 1000; ++waited)
        {
            REQUIRE(stepping.wait_for(10ms) == std::future_status::timeout);
        }
        REQUIRE(endpoint->getCurrentTime() > 0);
        simulation.fail(interfaces::Status{ StatusCode::eInternalError, "physics diverged", {} });
        REQUIRE(stepping.wait_for(10s) == std::future_status::ready);
        const auto failed = stepping.get();
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().message.find("physics diverged") != std::string::npos);
        const auto marker = failed.getError().details.find(std::string(interfaces::details::g_kRunFailedDetail));
        REQUIRE(marker != failed.getError().details.end());
        CHECK(marker->second == interfaces::DetailValue(true));
        (void)started.get();

        // A participant's own failure fails the run.
        Host other({ interfaces::SimulationViewContext{ "sensor", interfaces::RationalRate{ 30, 1 } } });
        REQUIRE(other.simulation->attachParticipant("sensor", false, 1));
        REQUIRE(other.connect("sensor")->participantFailed("sensor disconnected"));
        const auto stepped = other.simulation->step(interfaces::Duration(1'000'000));
        REQUIRE_FALSE(stepped);
        CHECK(stepped.getError().message.find("sensor disconnected") != std::string::npos);
    }

    TEST_CASE("Closing a remote endpoint ends its wait for the run")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
        REQUIRE(host.simulation->attachParticipant("controller", false, 1));
        auto endpoint = host.connect("controller");
        auto view = runtime::SimulationView::create(endpoint).getValue();
        // The run never starts, so the view waits for it.
        auto waiting = std::async(std::launch::async, [&] { return view->step(); });
        CHECK(waiting.wait_for(200ms) == std::future_status::timeout);
        endpoint->close();
        REQUIRE(waiting.wait_for(10s) == std::future_status::ready);
        const auto ended = waiting.get();
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::eUnavailable);
        CHECK_EQ(endpoint->getBinding().getError().code, StatusCode::eUnavailable);
    }

    TEST_CASE("Closing one of two endpoints that share a connection ends only its own wait")
    {
        Host host({ interfaces::SimulationViewContext{ "first", interfaces::RationalRate{ 30, 1 } },
                    interfaces::SimulationViewContext{ "second", interfaces::RationalRate{ 30, 1 } } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("first", false, 1));
        REQUIRE(simulation.attachParticipant("second", false, 2));
        StopOnExit stopOnExit{ simulation };
        auto firstConfig = endpointConfig("127.0.0.1:" + std::to_string(host.listener->getPort()), "first");
        auto secondConfig = firstConfig;
        secondConfig.participantId = "second";
        auto first = remote::RemoteExecutionEndpoint::connect(std::move(firstConfig)).getValue();
        auto second = remote::RemoteExecutionEndpoint::connect(std::move(secondConfig)).getValue();
        auto firstView = runtime::SimulationView::create(first).getValue();
        auto secondView = runtime::SimulationView::create(second).getValue();

        const auto stepAll = [](runtime::SimulationView& view)
        {
            std::vector<interfaces::Timestamp> times;
            interfaces::Result<bool> stepped = view.step();
            while (stepped && stepped.getValue())
            {
                times.push_back(view.getCurrentTime());
                stepped = view.step();
            }
            return std::make_pair(times, stepped);
        };
        auto firstStepping = std::async(std::launch::async, [&] { return stepAll(*firstView); });
        auto secondStepping = std::async(std::launch::async, [&] { return stepAll(*secondView); });
        // Both participants take part in the run's start; afterwards each waits for its next activation on reads over
        // the one connection.
        REQUIRE(simulation.step(interfaces::Duration(50'000'000)));
        REQUIRE(firstStepping.wait_for(200ms) == std::future_status::timeout);
        REQUIRE(secondStepping.wait_for(0ms) == std::future_status::timeout);

        first->close();
        REQUIRE(firstStepping.wait_for(10s) == std::future_status::ready);
        const auto [firstTimes, ended] = firstStepping.get();
        CHECK_EQ(firstTimes, std::vector<interfaces::Timestamp>{ 0, 33'333'333 });
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::eUnavailable);
        // The other endpoint keeps waiting on the shared connection.
        CHECK(secondStepping.wait_for(300ms) == std::future_status::timeout);

        // Without the closed participant, the run steps the other one as usual.
        REQUIRE(simulation.suspendParticipant("first"));
        REQUIRE(simulation.step(interfaces::Duration(50'000'000)));
        simulation.stop();
        REQUIRE(secondStepping.wait_for(10s) == std::future_status::ready);
        const auto [secondTimes, last] = secondStepping.get();
        CHECK(last);
        CHECK_EQ(secondTimes, std::vector<interfaces::Timestamp>{ 0, 33'333'333, 66'666'667, 100'000'000 });
    }

    TEST_CASE("A remote endpoint checks its settings and refuses what the participant route does not carry")
    {
        const auto invalid = [](auto change)
        {
            auto config = endpointConfig("localhost:1", "p");
            change(config);
            return remote::RemoteExecutionEndpoint::connect(std::move(config)).getError().code;
        };
        using Config = remote::RemoteExecutionEndpointConfig;
        CHECK_EQ(invalid([](Config& config) { config.connection.reset(); }), StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.simulationId.clear(); }), StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.participantId.clear(); }), StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.participantId = std::string(1025, 'p'); }),
                 StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.accessToken = "short"; }), StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.deadline = 0ms; }), StatusCode::eInvalidArgument);
        CHECK_EQ(invalid([](Config& config) { config.pollInterval = 0ms; }), StatusCode::eInvalidArgument);
        // A connection without what the participant route rides on is refused before anything is sent.
        const auto lacking = std::make_shared<FakeConnection>();
        lacking->capabilities.trailingMetadata = false;
        CHECK_EQ(invalid([&](Config& config) { config.connection = lacking; }), StatusCode::eNotSupported);
        CHECK_EQ(lacking->prepared.load(), 0);
        CHECK_EQ(runtime::SimulationView::create(nullptr).getError().code, StatusCode::eInvalidArgument);

        auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig("localhost:1", "p")).getValue();
        const interfaces::Query prim(std::string("/A"));
        CHECK_EQ(endpoint->getBinding().getError().code, StatusCode::ePreconditionFailed);
        CHECK_EQ(endpoint->stageStructure({ "/A" }, {}).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(endpoint->read(prim, "m", interfaces::Timestamp(0)).getError().code, StatusCode::eNotSupported);
        CHECK_EQ(endpoint->read(prim, "usd-path", std::nullopt).getError().code, StatusCode::eNotSupported);
        // Outputs are staged for an open activation only.
        CHECK_EQ(
            endpoint->stageWrite(prim, "m", integer(1), std::nullopt).getError().code, StatusCode::ePreconditionFailed);
        CHECK(endpoint->getEpoch() == 0);
        endpoint->close();
        CHECK_EQ(endpoint->stageWrite(prim, "m", integer(1), std::nullopt).getError().code, StatusCode::eUnavailable);
    }

    TEST_CASE("A remote view publishes only on scheduled output activations")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 120, 1 } } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("controller", false, 1, {}, false, interfaces::RationalRate{ 30, 1 }));
        auto view = runtime::SimulationView::create(host.connect("controller")).getValue();
        auto participating =
            std::async(std::launch::async,
                       [&]
                       {
                           size_t count = 0;
                           while (view->step().getValue())
                           {
                               const bool due = count % 4 == 0;
                               CHECK_EQ(view->getOutputTime().has_value(), due);
                               const auto written = view->write(std::string("/Controller"), "command", integer(count));
                               CHECK_EQ(static_cast<bool>(written), due);
                               if (!due && !written)
                               {
                                   CHECK_EQ(written.getError().code, interfaces::StatusCode::ePreconditionFailed);
                               }
                               ++count;
                           }
                           return count;
                       });
        REQUIRE(simulation.step(interfaces::Duration(40'000'000)));
        simulation.stop();
        CHECK_EQ(participating.get(), 5);
        CHECK_EQ(
            integerOf(
                host.context->read(interfaces::Query("/Controller"), "command", simulation.getCurrentTime()).getValue()),
            4);
    }

    TEST_CASE("A remote participant refuses a repeated output; a rejected step write discards its outputs and it steps on")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("controller", false, 1));
        auto view = runtime::SimulationView::create(host.connect("controller")).getValue();
        auto participating = std::async(std::launch::async,
                                        [&]
                                        {
                                            REQUIRE(view->step().getValue());
                                            // A repeated column fails its write, as in process, and keeps the output.
                                            REQUIRE(view->write(std::string("/Controller"), "command", integer(1)));
                                            const auto repeated =
                                                view->write(std::string("/Controller"), "command", integer(2));
                                            REQUIRE_FALSE(repeated);
                                            CHECK_EQ(repeated.getError().code, StatusCode::eWriteConflict);
                                            // The host checks other outputs with the step write: a missing prim
                                            // rejects it, and the activation stays open.
                                            REQUIRE(view->write(std::string("/Missing"), "command", integer(2)));
                                            const auto rejected = view->step();
                                            REQUIRE_FALSE(rejected);
                                            CHECK_EQ(rejected.getError().code, StatusCode::eNotSupported);
                                            // The next step write carries what is staged since, which may write the
                                            // discarded column again, and the participant steps on.
                                            REQUIRE(view->write(std::string("/Controller"), "command", integer(3)));
                                            int activations = 1;
                                            while (view->step().getValue())
                                            {
                                                REQUIRE(view->write(std::string("/Controller"), "command", integer(3)));
                                                ++activations;
                                            }
                                            return activations;
                                        });
        REQUIRE(simulation.step(interfaces::Duration(100'000'000)));
        simulation.stop();
        CHECK_EQ(participating.get(), 4);
        CHECK(integerOf(host.context->read(interfaces::Query("/Controller"), "command", simulation.getCurrentTime())
                            .getValue()) == 3);
    }

    TEST_CASE("A remote participant's output of a type it names that the stored type differs from is refused")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
        auto& simulation = *host.simulation;
        const interfaces::Paths controller = std::vector<std::string>{ "/Controller" };
        REQUIRE(host.context->createPrimAttribute(controller, "d3", "double3"));
        REQUIRE(host.context->createPrimAttribute(controller, "t", "token"));
        REQUIRE(simulation.attachParticipant("controller", false, 1));
        // Named types whose values travel in the arm of untyped values: the host must not take them as untyped.
        interfaces::Values doubles(
            array::Array(std::vector<double>{ 4, 5, 6 }).reshape(array::Shape({ int64_t{ 1 }, int64_t{ 3 } })));
        doubles.setTypeName(std::string("double[]"));
        interfaces::Values text(interfaces::Values::StringList{ "y" });
        text.setTypeName(std::string("string"));
        const std::vector<std::pair<std::string, interfaces::Values>> outputs{ { "d3", doubles }, { "t", text } };
        auto view = runtime::SimulationView::create(host.connect("controller")).getValue();
        auto participating =
            std::async(std::launch::async,
                       [&]
                       {
                           REQUIRE(view->step().getValue());
                           std::vector<std::optional<StatusCode>> refusals;
                           for (const auto& [attribute, values] : outputs)
                           {
                               REQUIRE(view->write(std::string("/Controller"), attribute, values));
                               const auto rejected = view->step();
                               refusals.push_back(rejected ? std::nullopt : std::optional(rejected.getError().code));
                           }
                           // A rejected step write keeps the activation open; the participant
                           // steps on.
                           int activations = 1;
                           while (view->step().getValue())
                           {
                               ++activations;
                           }
                           return std::make_pair(refusals, activations);
                       });
        REQUIRE(simulation.step(interfaces::Duration(100'000'000)));
        simulation.stop();
        const auto [refusals, activations] = participating.get();
        CHECK_EQ(refusals, std::vector<std::optional<StatusCode>>(outputs.size(), StatusCode::eInvalidArgument));
        CHECK_GT(activations, 1);
    }

    TEST_CASE("Remote participants on one server read selections in order, and refuse partial or mixed ones")
    {
        // Both participants are remote; the controller reacts to the remote producer.
        Host host({ interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } },
                    interfaces::SimulationViewContext{ "controller" } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("producer", false, 1));
        REQUIRE(simulation.attachParticipant("controller", true, 2, { "producer" }));
        auto producer = runtime::SimulationView::create(host.connect("producer")).getValue();
        auto controllerEndpoint = host.connect("controller");
        auto controller = runtime::SimulationView::create(controllerEndpoint).getValue();
        const interfaces::Query both(std::vector<std::string>{ "/Controller", "/Sensor" });
        auto producing = std::async(
            std::launch::async,
            [&]
            {
                int count = 0;
                while (producer->step().getValue())
                {
                    ++count;
                    producer
                        ->write(interfaces::Query(std::vector<std::string>{ "/Sensor", "/Controller" }), "value",
                                interfaces::Values(array::Array(std::vector<int>{ count, 2 * count })))
                        .getValue();
                    producer->write(std::string("/Sensor"), "mixed", integer(count)).getValue();
                    producer
                        ->write(std::string("/Controller"), "mixed",
                                interfaces::Values(array::Array(std::vector<double>{ 0.5 })))
                        .getValue();
                }
                return count;
            });
        auto controlling = std::async(
            std::launch::async,
            [&]
            {
                int activations = 0;
                while (controller->step().getValue())
                {
                    ++activations;
                    // Rows follow the selection's order.
                    const auto values = controller->read(both, "value").getValue();
                    const auto rows = std::get<array::Array>(values.getStorage()).get<std::vector<int>>();
                    REQUIRE_EQ(rows.size(), 2u);
                    CHECK_EQ(rows[0], 2 * rows[1]);
                    CHECK_EQ(controller->read(both, "mixed").getError().code, StatusCode::eInvalidArgument);
                    CHECK_EQ(controller->read(both, "absent").getError().code, StatusCode::eInvalidArgument);
                    CHECK_EQ(
                        controller->read(interfaces::Query(std::vector<std::string>{ "/Sensor", "/Missing" }), "value")
                            .getError()
                            .code,
                        StatusCode::eInvalidArgument);
                }
                return activations;
            });
        REQUIRE(simulation.step(interfaces::Duration(50'000'000)));
        simulation.stop();
        const int produced = producing.get();
        const int reacted = controlling.get();
        CHECK(produced >= 3);
        CHECK_EQ(reacted, produced);
        const auto binding = controllerEndpoint->getBinding().getValue();
        CHECK(binding.reactive);
        CHECK_EQ(binding.producers, std::vector<std::string>{ "producer" });
    }

    TEST_CASE("A remote participant reads several attributes of a selection in one read")
    {
        // The controller reacts to the producer, so it reads what the producer wrote for the same activation.
        Host host({ interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } },
                    interfaces::SimulationViewContext{ "controller" } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("producer", false, 1));
        REQUIRE(simulation.attachParticipant("controller", true, 2, { "producer" }));
        auto producer = runtime::SimulationView::create(host.connect("producer")).getValue();
        auto controllerEndpoint = host.connect("controller");
        auto controller = runtime::SimulationView::create(controllerEndpoint).getValue();
        const std::vector<std::string> both{ "/Controller", "/Sensor" };
        auto producing =
            std::async(std::launch::async,
                       [&]
                       {
                           int count = 0;
                           while (producer->step().getValue())
                           {
                               ++count;
                               producer
                                   ->write(interfaces::Query(both), "value",
                                           interfaces::Values(array::Array(std::vector<int>{ count, 2 * count })))
                                   .getValue();
                               producer
                                   ->write(interfaces::Query(both), "other",
                                           interfaces::Values(array::Array(std::vector<int>{ -count, -2 * count })))
                                   .getValue();
                           }
                       });
        auto controlling = std::async(
            std::launch::async,
            [&]
            {
                int activations = 0;
                while (controller->step().getValue())
                {
                    ++activations;
                    // Rows follow the attributes' order, then the selection's.
                    auto read = controllerEndpoint->readAttributes(both, { "value", "other" });
                    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
                    REQUIRE_EQ(read.getValue().size(), 2u);
                    const auto value = std::get<array::Array>(read.getValue()[0].getStorage()).get<std::vector<int>>();
                    const auto other = std::get<array::Array>(read.getValue()[1].getStorage()).get<std::vector<int>>();
                    CHECK_EQ(value[1], 2 * value[0]);
                    CHECK_EQ(other[0], -value[0]);
                    CHECK_EQ(other[1], -value[1]);
                    // A prim without one of the attributes fails the read as absent, naming it.
                    auto absent = controllerEndpoint->readAttributes(both, { "value", "absent" });
                    REQUIRE_FALSE(absent);
                    CHECK(interfaces::details::isAbsent(absent.getError()));
                    CHECK_EQ(controllerEndpoint->readAttributes({}, { "value" }).getError().code,
                             StatusCode::eInvalidArgument);
                    CHECK_EQ(controllerEndpoint->readAttributes(both, {}).getError().code, StatusCode::eInvalidArgument);
                }
                return activations;
            });
        REQUIRE(simulation.step(interfaces::Duration(50'000'000)));
        simulation.stop();
        producing.get();
        CHECK(controlling.get() >= 3);
    }

    TEST_CASE("A remote participant reads rows of different shapes as one table, a prim without a row left empty")
    {
        Host host({ interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } },
                    interfaces::SimulationViewContext{ "controller" } });
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("producer", false, 1));
        REQUIRE(simulation.attachParticipant("controller", true, 2, { "producer" }));
        auto producer = runtime::SimulationView::create(host.connect("producer")).getValue();
        auto controllerEndpoint = host.connect("controller");
        auto controller = runtime::SimulationView::create(controllerEndpoint).getValue();
        auto producing = std::async(
            std::launch::async,
            [&]
            {
                int count = 0;
                const auto write = [&](const char* path, const char* attribute, array::Array value)
                {
                    auto wrote =
                        producer->write(interfaces::Query({ path }), attribute, interfaces::Values(std::move(value)));
                    REQUIRE_MESSAGE(wrote.hasValue(), (wrote ? std::string() : wrote.getError().message));
                };
                while (true)
                {
                    auto stepped = producer->step();
                    REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
                    if (!stepped.getValue())
                    {
                        break;
                    }
                    ++count;
                    write("/Sensor", "samples",
                          array::Array(std::vector<int>{ count, count }).reshape(array::Shape({ 1, 2 })));
                    write("/Controller", "samples",
                          array::Array(std::vector<int>{ count, count, count }).reshape(array::Shape({ 1, 3 })));
                    write("/Sensor", "count", array::Array(std::vector<int>{ count }));
                    // One attribute held with two element types.
                    write("/Sensor", "kind",
                          array::Array(std::vector<float>{ 0.5F, 1.5F }).reshape(array::Shape({ 1, 2 })));
                    write("/Controller", "kind", array::Array(std::vector<int>{ count }));
                }
            });
        auto controlling = std::async(
            std::launch::async,
            [&]
            {
                int activations = 0;
                while (controller->step().getValue())
                {
                    ++activations;
                    auto read = controllerEndpoint->readAttributes(
                        interfaces::Query({ "/Controller", "/Sensor", "/P1" }), { "samples", "count" }, std::nullopt);
                    REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
                    const auto& table = read.getValue();
                    CHECK_EQ(table.paths, std::vector<std::string>{ "/Controller", "/Sensor", "/P1" });
                    CHECK_EQ(table.time, controllerEndpoint->getCurrentTime());
                    const auto* samples = table.find("samples");
                    const auto* count = table.find("count");
                    REQUIRE(samples);
                    REQUIRE(count);
                    REQUIRE(samples->rows[0]);
                    REQUIRE(samples->rows[1]);
                    const auto b = samples->rows[0]->get<std::vector<int>>();
                    const auto a = samples->rows[1]->get<std::vector<int>>();
                    CHECK_EQ(b.size(), 3u);
                    CHECK_EQ(a.size(), 2u);
                    CHECK_EQ(a[0], b[0]);
                    CHECK_FALSE(samples->rows[2]);
                    // A scalar row reads as one value; prims without the attribute read as empty rows.
                    CHECK_FALSE(count->rows[0]);
                    REQUIRE(count->rows[1]);
                    CHECK_EQ(count->rows[1]->get<std::vector<int>>(), std::vector<int>{ a[0] });
                    CHECK_FALSE(count->rows[2]);
                    // Rows of each type read together, with no shared declared type.
                    auto kinds = controllerEndpoint->readAttributes(
                        interfaces::Query({ "/Controller", "/Sensor" }), { "kind" }, std::nullopt);
                    REQUIRE_MESSAGE(kinds.hasValue(), (kinds ? std::string() : kinds.getError().message));
                    const auto& kind = kinds.getValue().columns.front();
                    REQUIRE(kind.rows[0]);
                    REQUIRE(kind.rows[1]);
                    CHECK(kind.rows[0]->dtype() == array::Dtype::Int32());
                    CHECK_EQ(kind.rows[1]->get<std::vector<float>>(), std::vector<float>{ 0.5F, 1.5F });
                    CHECK_FALSE(kind.typeName);
                    CHECK_EQ(controllerEndpoint
                                 ->readAttributes(interfaces::Query({ "/Sensor", "/Sensor" }), { "count" }, std::nullopt)
                                 .getError()
                                 .code,
                             StatusCode::eInvalidArgument);
                    CHECK_EQ(controllerEndpoint
                                 ->readAttributes(interfaces::Query({ "/Sensor" }), { "count" }, interfaces::Timestamp(1))
                                 .getError()
                                 .code,
                             StatusCode::eNotSupported);
                    CHECK_EQ(controllerEndpoint
                                 ->readAttributes(interfaces::Query({ "/Sensor" }), { "count", "count" }, std::nullopt)
                                 .getError()
                                 .code,
                             StatusCode::eInvalidArgument);
                }
                return activations;
            });
        auto stepped = simulation.step(interfaces::Duration(50'000'000));
        REQUIRE_MESSAGE(stepped.hasValue(), (stepped ? std::string() : stepped.getError().message));
        simulation.stop();
        producing.get();
        CHECK(controlling.get() >= 3);
    }

    TEST_CASE("A remote participant reads attributes that some selected prims lack as absent, whatever their number")
    {
        Host host({ interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } },
                    interfaces::SimulationViewContext{ "controller" } },
                  false, "", 1100);
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("producer", false, 1));
        REQUIRE(simulation.attachParticipant("controller", true, 2, { "producer" }));
        auto producer = runtime::SimulationView::create(host.connect("producer")).getValue();
        auto controllerEndpoint = host.connect("controller");
        auto controller = runtime::SimulationView::create(controllerEndpoint).getValue();
        // More prims than the server reads one at a time; /P7 lacks "sparse".
        std::vector<std::string> all;
        std::vector<std::string> sparse;
        for (int index = 0; index < 1100; ++index)
        {
            all.push_back("/P" + std::to_string(index));
            if (index != 7)
            {
                sparse.push_back(all.back());
            }
        }
        auto producing =
            std::async(std::launch::async,
                       [&]
                       {
                           while (producer->step().getValue())
                           {
                               producer
                                   ->write(interfaces::Query(all), "dense",
                                           interfaces::Values(array::Array(std::vector<int>(all.size(), 1))))
                                   .getValue();
                               producer
                                   ->write(interfaces::Query(sparse), "sparse",
                                           interfaces::Values(array::Array(std::vector<int>(sparse.size(), 2))))
                                   .getValue();
                           }
                       });
        const auto absentPath = [](const interfaces::Status& status)
        {
            REQUIRE(interfaces::details::isAbsent(status));
            return std::get<std::string>(status.details.at(std::string(interfaces::details::g_kAbsentPathDetail)));
        };
        auto controlling = std::async(
            std::launch::async,
            [&]
            {
                int activations = 0;
                while (controller->step().getValue())
                {
                    ++activations;
                    // Prims that lack the attribute fail the read as absent, naming the first of them.
                    auto lacking = controllerEndpoint->readAttributes(all, { "dense", "sparse" });
                    REQUIRE_FALSE(lacking);
                    CHECK_EQ(absentPath(lacking.getError()), "/P7");
                    auto single = controllerEndpoint->read(interfaces::Query(all), "sparse", std::nullopt);
                    REQUIRE_FALSE(single);
                    CHECK_EQ(absentPath(single.getError()), "/P7");
                    // The same below the limit, with a repeated prim, where prims are read one at a time.
                    auto few = controllerEndpoint->readAttributes({ "/P1", "/P7", "/P1" }, { "sparse" });
                    REQUIRE_FALSE(few);
                    CHECK_EQ(absentPath(few.getError()), "/P7");
                    // A prim that does not exist is absent too.
                    auto withMissing = all;
                    withMissing.push_back("/Nope");
                    auto missing = controllerEndpoint->readAttributes(withMissing, { "dense" });
                    REQUIRE_FALSE(missing);
                    CHECK_EQ(absentPath(missing.getError()), "/Nope");
                    // Read keeping what the host answered: each attribute's holders and the prims without it.
                    auto kept = controllerEndpoint->readAttributesPresent(withMissing, { "dense", "sparse" });
                    REQUIRE_MESSAGE(kept.hasValue(), (kept ? std::string() : kept.getError().message));
                    REQUIRE_EQ(kept.getValue().size(), 2u);
                    CHECK_EQ(kept.getValue()[0].paths, all);
                    CHECK_EQ(kept.getValue()[0].absent, std::vector<std::string>{ "/Nope" });
                    CHECK_EQ(kept.getValue()[1].paths, sparse);
                    CHECK_EQ(kept.getValue()[1].absent, std::vector<std::string>{ "/P7", "/Nope" });
                    CHECK_EQ(std::get<array::Array>(kept.getValue()[1].values.getStorage()).get<std::vector<int>>(),
                             std::vector<int>(sparse.size(), 2));
                    auto keptFew = controllerEndpoint->readAttributesPresent({ "/P1", "/P7", "/P1" }, { "sparse" });
                    REQUIRE(keptFew);
                    CHECK_EQ(keptFew.getValue()[0].paths, std::vector<std::string>{ "/P1", "/P1" });
                    CHECK_EQ(keptFew.getValue()[0].absent, std::vector<std::string>{ "/P7" });
                    // An attribute computed for existing prims is read for them, whatever the number of prims.
                    auto childrenOfMissing =
                        controllerEndpoint->read(interfaces::Query(withMissing), "usd-children", std::nullopt);
                    REQUIRE_FALSE(childrenOfMissing);
                    CHECK_EQ(absentPath(childrenOfMissing.getError()), "/Nope");
                    auto children = controllerEndpoint->readAttributes(all, { "usd-children" });
                    REQUIRE_MESSAGE(children.hasValue(), (children ? std::string() : children.getError().message));
                    const auto* rows =
                        std::get_if<interfaces::Values::NestedStringList>(&children.getValue()[0].getStorage());
                    REQUIRE(rows);
                    CHECK_EQ(rows->size(), all.size());
                    // Repeated paths are repeated rows, in order.
                    auto repeated = controllerEndpoint->readAttributes({ "/P1", "/P0", "/P1" }, { "dense", "dense" });
                    REQUIRE(repeated);
                    CHECK_EQ(std::get<array::Array>(repeated.getValue()[1].getStorage()).get<std::vector<int>>(),
                             std::vector<int>{ 1, 1, 1 });
                }
                return activations;
            });
        auto ran = simulation.step(interfaces::Duration(50'000'000));
        REQUIRE_MESSAGE(ran.hasValue(), (ran ? std::string() : ran.getError().message));
        simulation.stop();
        producing.get();
        CHECK(controlling.get() >= 3);
    }

    TEST_CASE("A remote participant whose host cannot be reached fails within its deadline")
    {
        auto config = endpointConfig("127.0.0.1:1", "controller");
        config.deadline = 1s;
        auto view =
            runtime::SimulationView::create(remote::RemoteExecutionEndpoint::connect(config).getValue()).getValue();
        const auto started = std::chrono::steady_clock::now();
        const auto stepped = view->step();
        REQUIRE_FALSE(stepped);
        // A refused connection is unavailable; where the platform keeps retrying it, the deadline ends the call.
        const auto code = stepped.getError().code;
        CHECK((code == StatusCode::eUnavailable || code == StatusCode::eTimeout));
        CHECK(std::chrono::steady_clock::now() - started < 10s);
    }

    TEST_CASE("A write without a time from another process lands where the same write in the host's process does")
    {
        Host host({});
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("first", false, 1));
        REQUIRE(simulation.attachParticipant("second", false, 2));
        const interfaces::RationalRate rate{ 100, 1 };
        auto first = simulation.bindView({ "first", rate }).getValue();
        auto second = simulation.bindView({ "second", rate }).getValue();
        auto data = remote::RemoteSimulationData::connect(
                        { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                        .getValue();
        const auto stepAll = [](runtime::SimulationView& view)
        {
            for (auto stepped = view.step(); stepped && stepped.getValue(); stepped = view.step())
            {
            }
        };
        const auto nextInputTime = [&] { return simulation.inspectTiming().getValue().nextInputTime.value_or(-1); };
        // What World State stores after a time, under the lease of the stage's run access, as published: a context
        // could read from the engine or refuse the read while the run steps.
        const auto valueAt = [&](const std::string& attribute, interfaces::Timestamp time)
        {
            const auto stageId = simulation.servedStageId();
            const auto access = ovstage::lookupRunAccess(stageId).access;
            REQUIRE(access != nullptr);
            const auto lease = access->acquire();
            REQUIRE(lease);
            return ovstage::readPublished(stageId, interfaces::Query("/Controller"), attribute, time);
        };
        // Declared before the stop below, so a failed check stops the run before these wait for its participants.
        std::future<void> firstSteps;
        std::future<void> secondSteps;
        const StopOnExit stopOnExit{ simulation };

        // Before the first start there is no time-to-ordinal mapping, but input still goes to time zero.
        REQUIRE(data->write(std::string("/Controller"), "early", integer(1)));
        REQUIRE(host.context->write(interfaces::Query("/Controller"), "earlyLocal", integer(1)));

        // Once running, no participant has stepped, yet time zero no longer takes input: the earliest input position
        // is past the confirmed time, which is where a client that picks the time itself would write.
        REQUIRE(simulation.play());
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        while (nextInputTime() <= 0 && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }
        const auto next = nextInputTime();
        REQUIRE(next > 0);
        REQUIRE(simulation.getCurrentTime() < next);
        auto remote = data->write(std::string("/Controller"), "command", integer(7));
        REQUIRE_MESSAGE(remote.hasValue(), (remote ? std::string() : remote.getError().message));
        // The context writes untimed too, at the sampled position, which holds: no participant steps until the ones
        // below start.
        REQUIRE(host.context->write(interfaces::Query("/Controller"), "commandLocal", integer(7)));

        firstSteps = std::async(std::launch::async, [&] { stepAll(*first); });
        secondSteps = std::async(std::launch::async, [&] { stepAll(*second); });
        // A step past the input time, so the time step holding it is sealed and readable.
        const auto readable = next + 10'000'000;
        while (simulation.getCurrentTime() < readable && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(5ms);
        }
        REQUIRE(simulation.getCurrentTime() >= readable);
        // Each remote write landed at the time its local counterpart did.
        CHECK_EQ(integerOf(valueAt("early", 0).getValue()), 1);
        CHECK_EQ(integerOf(valueAt("earlyLocal", 0).getValue()), 1);
        // Neither has a value before the input time.
        CHECK_EQ(valueAt("command", next - 1).getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(valueAt("commandLocal", next - 1).getError().code, StatusCode::eOutOfRange);
        CHECK_EQ(integerOf(valueAt("command", next).getValue()), 7);
        CHECK_EQ(integerOf(valueAt("commandLocal", next).getValue()), 7);

        // A stopped simulation takes no input from another process, refused as a stopped run refuses input in its own
        // process: StatusCode::ePreconditionFailed, frozen from such a write.
        simulation.stop();
        firstSteps.get();
        secondSteps.get();
        const auto late = data->write(std::string("/Controller"), "late", integer(1));
        REQUIRE_FALSE(late);
        CHECK_EQ(late.getError().code, StatusCode::ePreconditionFailed);
    }

    TEST_CASE("Another process plays, pauses, runs until a time and stops the run when the host accepts control")
    {
        Host host({}, true);
        auto& simulation = *host.simulation;
        REQUIRE(simulation.attachParticipant("producer", false, 1));
        auto producer =
            simulation.bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } })
                .getValue();
        std::future<void> producing;
        const StopOnExit stopOnExit{ simulation };
        producing = std::async(std::launch::async,
                               [&]
                               {
                                   for (auto stepped = producer->step(); stepped && stepped.getValue();
                                        stepped = producer->step())
                                   {
                                   }
                               });
        auto control = remote::RemoteSimulationControl::connect(
                           { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                           .getValue();
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        // Wait for a run state that satisfies a condition, through change-wait reads.
        const auto waitFor = [&](const auto& condition)
        {
            auto state = control->readRunState();
            while (state && !condition(state.getValue()) && std::chrono::steady_clock::now() < deadline)
            {
                state = control->readRunState(state.getValue().version, 200ms);
            }
            REQUIRE(state);
            return state.getValue();
        };

        auto initial = control->readRunState();
        REQUIRE(initial);
        CHECK_EQ(initial.getValue().state, interfaces::SimulationState::ePaused);

        // Play runs until stopped; the host's run makes progress.
        REQUIRE(control->play());
        CHECK_EQ(simulation.getState(), interfaces::SimulationState::eRunning);
        auto running = control->readRunState();
        REQUIRE(running);
        CHECK_EQ(running.getValue().state, interfaces::SimulationState::eRunning);
        CHECK_FALSE(running.getValue().runUntil);
        while (simulation.getCurrentTime() < 50'000'000 && std::chrono::steady_clock::now() < deadline)
        {
            std::this_thread::sleep_for(1ms);
        }

        // Pause holds the run; a change-wait read sees it pause.
        REQUIRE(control->pause());
        const auto paused =
            waitFor([](const auto& state) { return state.state == interfaces::SimulationState::ePaused; });
        REQUIRE(paused.runUntil);
        CHECK_EQ(*paused.runUntil, simulation.getCurrentTime());

        // Run until a time; while paused, a time at or before the current one changes nothing, as the reference
        // control participant answers it.
        REQUIRE(control->runUntil(*paused.runUntil));
        REQUIRE(control->runUntil(*paused.runUntil - 1));
        CHECK_EQ(simulation.getState(), interfaces::SimulationState::ePaused);
        CHECK_EQ(simulation.getCurrentTime(), *paused.runUntil);
        REQUIRE(control->runUntil(*paused.runUntil + 100'000'000));
        const auto reached = waitFor(
            [&](const auto& state) {
                return state.state == interfaces::SimulationState::ePaused &&
                       state.runUntil == *paused.runUntil + 100'000'000;
            });
        CHECK_EQ(simulation.getCurrentTime(), *paused.runUntil + 100'000'000);
        CHECK_GT(reached.version, paused.version);

        // A state and a run-until time in one command are enacted in write order: `paused`, then the run to the
        // time.
        const auto target = "127.0.0.1:" + std::to_string(host.listener->getPort());
        const auto from = simulation.getCurrentTime();
        REQUIRE_EQ(rawCommand(target, "paused", from + 50'000'000).code, ::grpc::StatusCode::OK);
        const auto stepped = waitFor(
            [&](const auto& state)
            { return state.state == interfaces::SimulationState::ePaused && state.runUntil == from + 50'000'000; });
        CHECK_EQ(simulation.getCurrentTime(), from + 50'000'000);
        // No run-until time without a `running` request changes nothing.
        REQUIRE_EQ(rawCommand(target, std::nullopt, std::numeric_limits<int64_t>::max()).code, ::grpc::StatusCode::OK);
        CHECK_EQ(simulation.getState(), interfaces::SimulationState::ePaused);
        // A `running` request toward a time pauses there and is remembered; `failed`, which the host cannot enact, is
        // refused and does not replace it, so no run-until time then resumes the run.
        const auto bounded = simulation.getCurrentTime() + 50'000'000;
        REQUIRE_EQ(rawCommand(target, "running", bounded).code, ::grpc::StatusCode::OK);
        const auto atBound =
            waitFor([&](const auto& state)
                    { return state.state == interfaces::SimulationState::ePaused && state.runUntil == bounded; });
        REQUIRE_EQ(atBound.state, interfaces::SimulationState::ePaused);
        REQUIRE_EQ(atBound.runUntil, bounded);
        REQUIRE_EQ(rawCommand(target, "failed", std::nullopt).code, ::grpc::StatusCode::INVALID_ARGUMENT);
        REQUIRE_EQ(rawCommand(target, std::nullopt, std::numeric_limits<int64_t>::max()).code, ::grpc::StatusCode::OK);
        const auto resumed =
            waitFor([](const auto& state) { return state.state == interfaces::SimulationState::eRunning; });
        CHECK_FALSE(resumed.runUntil);
        REQUIRE_EQ(rawCommand(target, "stopped", std::numeric_limits<int64_t>::max()).code, ::grpc::StatusCode::OK);
        CHECK_GT(stepped.version, reached.version);
        CHECK_EQ(simulation.getState(), interfaces::SimulationState::eCompleted);
        // A command after the run's end answers the run's end.
        const auto afterEnd = rawCommand(target, "running", std::nullopt);
        CHECK_EQ(afterEnd.code, ::grpc::StatusCode::FAILED_PRECONDITION);
        CHECK_EQ(afterEnd.runState, "stopped");
        producing.get();
    }

    TEST_CASE("A change-wait read with nothing new waits, and a stopped run ends for good")
    {
        Host host({}, true);
        auto& simulation = *host.simulation;
        auto control = remote::RemoteSimulationControl::connect(
                           { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                           .getValue();
        const auto deadline = std::chrono::steady_clock::now() + 10s;
        const auto waitFor = [&](const auto& condition)
        {
            auto state = control->readRunState();
            while (state && !condition(state.getValue()) && std::chrono::steady_clock::now() < deadline)
            {
                state = control->readRunState(state.getValue().version, 200ms);
            }
            REQUIRE(state);
            return state.getValue();
        };
        const auto reached =
            waitFor([](const auto& state) { return state.state == interfaces::SimulationState::ePaused; });

        // A change-wait read with nothing new waits, then answers the current state.
        const auto started = std::chrono::steady_clock::now();
        auto unchanged = control->readRunState(reached.version, 100ms);
        REQUIRE(unchanged);
        CHECK_EQ(unchanged.getValue().version, reached.version);
        CHECK(std::chrono::steady_clock::now() - started >= 90ms);

        // Stop ends the run for good.
        REQUIRE(control->stop());
        const auto stopped =
            waitFor([](const auto& state) { return state.state == interfaces::SimulationState::eCompleted; });
        CHECK(stopped.failure.empty());
        CHECK_EQ(simulation.getState(), interfaces::SimulationState::eCompleted);
        CHECK_FALSE(control->play());
    }

    TEST_CASE("A host refuses control commands unless it accepts control")
    {
        Host host({});
        auto control = remote::RemoteSimulationControl::connect(
                           { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                           .getValue();
        CHECK_EQ(control->play().getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(control->readRunState().getError().code, interfaces::StatusCode::eNotSupported);
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        CHECK_EQ(remote::RemoteSimulationControl::connect({ nullptr, "sim", "", 10s }).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("The control client refuses a run-until time of INT64_MAX")
    {
        Host host({}, true);
        auto control = remote::RemoteSimulationControl::connect(
                           { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                           .getValue();
        CHECK_EQ(control->runUntil(std::numeric_limits<int64_t>::max()).getError().code,
                 interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("The control route reports a failed run, and ends a waiting read when the server shuts down")
    {
        Host host({}, true);
        auto control = remote::RemoteSimulationControl::connect(
                           { connectTo("127.0.0.1:" + std::to_string(host.listener->getPort())), "sim", "", 10s })
                           .getValue();
        const auto before = control->readRunState();
        REQUIRE(before);
        // A read waiting for a change ends once the server shuts down.
        auto waiting =
            std::async(std::launch::async, [&] { return control->readRunState(before.getValue().version, 4s); });
        std::this_thread::sleep_for(50ms);
        host.simulation->fail(interfaces::Status{ interfaces::StatusCode::eDataLoss, "host broke", {} });
        const auto failed = waiting.get();
        REQUIRE(failed);
        CHECK_EQ(failed.getValue().state, interfaces::SimulationState::eFailed);
        CHECK_EQ(failed.getValue().failure, "host broke");

        // After the run's end, a read answers the run's end at once, whatever version it saw.
        const auto readStarted = std::chrono::steady_clock::now();
        const auto again = control->readRunState(failed.getValue().version, 4s);
        CHECK(std::chrono::steady_clock::now() - readStarted < 2s);
        REQUIRE(again);
        CHECK_EQ(again.getValue().state, interfaces::SimulationState::eFailed);
        CHECK_EQ(again.getValue().failure, "host broke");
        // A command after the run's end answers the run's end too.
        const auto command = control->play();
        REQUIRE_FALSE(command);

        // A read waiting on a run that has not ended ends once the server shuts down.
        Host other({}, true);
        auto otherControl = remote::RemoteSimulationControl::connect(
                                { connectTo("127.0.0.1:" + std::to_string(other.listener->getPort())), "sim", "", 10s })
                                .getValue();
        const auto current = otherControl->readRunState();
        REQUIRE(current);
        auto parked =
            std::async(std::launch::async, [&] { return otherControl->readRunState(current.getValue().version, 4s); });
        std::this_thread::sleep_for(50ms);
        const auto started = std::chrono::steady_clock::now();
        other.grpcServer->shutdown();
        CHECK_FALSE(parked.get());
        CHECK(std::chrono::steady_clock::now() - started < 2s);
    }

    TEST_CASE("The control route needs the server's access token")
    {
        const std::string token(32, 'k');
        Host host({}, true, token);
        const auto target = "127.0.0.1:" + std::to_string(host.listener->getPort());
        auto stranger = remote::RemoteSimulationControl::connect({ connectTo(target), "sim", "", 10s }).getValue();
        CHECK_FALSE(stranger->play());
        CHECK_FALSE(stranger->readRunState());
        CHECK_EQ(host.simulation->getState(), interfaces::SimulationState::ePaused);
        auto owner = remote::RemoteSimulationControl::connect({ connectTo(target), "sim", token, 10s }).getValue();
        CHECK(owner->readRunState());
    }

    TEST_CASE("The control client reads the run state as the host answers it, and refuses a malformed answer")
    {
        namespace wire = nvidia::omniverse::simulation::worldstate::v1;
        // Answers as an Isaac Sim host does: `__sp:failure` empty while the run has not failed, and the end of the run
        // in trailers of an error status instead of values.
        class ReferenceService final : public wire::WorldStateService::Service
        {
        public:
            /** @brief The run's end the service reports in trailers: none, "failed" or "stopped". */
            std::string ended;
            std::string version = "3";
            std::string runState = "paused";
            bool withRunUntil = true;
            bool runUntilAsDouble = false;
            bool runUntilEmpty = false;
            bool failureUnset = false;
            std::mutex mutex;

            ::grpc::Status ReadWorldState(::grpc::ServerContext* context,
                                          const wire::ReadWorldStateRequest* /*request*/,
                                          wire::ReadWorldStateResponse* response) override
            {
                std::lock_guard<std::mutex> lock(mutex);
                if (!ended.empty())
                {
                    context->AddTrailingMetadata("isaac-component-run-state", ended);
                    if (ended == "failed")
                    {
                        context->AddTrailingMetadata("isaac-simulation-failure-bin", "engine broke");
                    }
                    return ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "the simulation run ended");
                }
                auto* set = response->add_result_sets();
                set->add_attributes("usd-path");
                REQUIRE(protocol::encodeValues(
                    interfaces::Values(interfaces::Values::StringList{ "/__sp" }), *set->add_columns()));
                set->add_attributes("__sp:runState");
                interfaces::Values state(interfaces::Values::StringList{ runState });
                state.setTypeName(std::string("token"));
                REQUIRE(protocol::encodeValues(state, *set->add_columns()));
                if (withRunUntil && runUntilEmpty)
                {
                    set->add_attributes("__sp:runUntilNs");
                    set->add_columns();
                }
                else if (withRunUntil)
                {
                    set->add_attributes("__sp:runUntilNs");
                    REQUIRE(protocol::encodeValues(runUntilAsDouble ?
                                                       interfaces::Values(array::Array(std::vector<double>{ 5.0 })) :
                                                       interfaces::Values(array::Array(std::vector<int64_t>{ 5 })),
                                                   *set->add_columns()));
                }
                set->add_attributes("__sp:failure");
                if (failureUnset)
                {
                    set->add_columns();
                }
                else
                {
                    REQUIRE(protocol::encodeValues(
                        interfaces::Values(interfaces::Values::StringList{ "" }), *set->add_columns()));
                }
                context->AddTrailingMetadata("isaac-component-change-version", version);
                return ::grpc::Status::OK;
            }
        } service;
        int port = 0;
        ::grpc::ServerBuilder builder;
        builder.AddListeningPort("127.0.0.1:0", ::grpc::InsecureServerCredentials(), &port);
        builder.RegisterService(&service);
        auto grpcServer = builder.BuildAndStart();
        REQUIRE(grpcServer);
        auto control =
            remote::RemoteSimulationControl::connect({ connectTo("127.0.0.1:" + std::to_string(port)), "sim", "", 10s })
                .getValue();

        const auto paused = control->readRunState();
        REQUIRE_MESSAGE(paused, (paused ? std::string() : paused.getError().message));
        CHECK_EQ(paused.getValue().state, interfaces::SimulationState::ePaused);
        CHECK_EQ(paused.getValue().runUntil, std::optional<interfaces::Timestamp>(5));
        CHECK(paused.getValue().failure.empty());
        CHECK_EQ(paused.getValue().version, 3);

        // A reply without a run-until time has none.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.withRunUntil = false;
        }
        const auto untimed = control->readRunState();
        REQUIRE(untimed);
        CHECK_EQ(untimed.getValue().state, interfaces::SimulationState::ePaused);
        CHECK_FALSE(untimed.getValue().runUntil);
        // Running without one reads as a run until stopped.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.runState = "running";
        }
        const auto continuous = control->readRunState();
        REQUIRE(continuous);
        CHECK_EQ(continuous.getValue().state, interfaces::SimulationState::eRunning);
        CHECK_FALSE(continuous.getValue().runUntil);
        // A run-until time that is not one int64 is malformed, not absent.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.runState = "paused";
            service.withRunUntil = true;
            service.runUntilAsDouble = true;
        }
        const auto wrongType = control->readRunState();
        REQUIRE_FALSE(wrongType);
        CHECK_EQ(wrongType.getError().code, interfaces::StatusCode::eDataLoss);
        // One that does not decode at all is malformed as well: the host's error, not the caller's.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.runUntilAsDouble = false;
            service.runUntilEmpty = true;
        }
        const auto undecodable = control->readRunState();
        REQUIRE_FALSE(undecodable);
        CHECK_EQ(undecodable.getError().code, interfaces::StatusCode::eDataLoss);
        // So is a failure message that does not decode.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.runUntilEmpty = false;
            service.failureUnset = true;
        }
        const auto unsetFailure = control->readRunState();
        REQUIRE_FALSE(unsetFailure);
        CHECK_EQ(unsetFailure.getError().code, interfaces::StatusCode::eDataLoss);
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.failureUnset = false;
        }

        // A version that is not a number is malformed.
        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.version = "3x";
        }
        const auto malformed = control->readRunState();
        REQUIRE_FALSE(malformed);
        CHECK_EQ(malformed.getError().code, interfaces::StatusCode::eDataLoss);

        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.ended = "failed";
        }
        const auto failed = control->readRunState(3, 100ms);
        REQUIRE(failed);
        CHECK_EQ(failed.getValue().state, interfaces::SimulationState::eFailed);
        CHECK_EQ(failed.getValue().failure, "engine broke");

        {
            std::lock_guard<std::mutex> lock(service.mutex);
            service.ended = "stopped";
        }
        const auto stopped = control->readRunState(3, 100ms);
        REQUIRE(stopped);
        CHECK_EQ(stopped.getValue().state, interfaces::SimulationState::eCompleted);
        CHECK(stopped.getValue().failure.empty());
        grpcServer->Shutdown();
    }

    TEST_CASE("A remote endpoint needs the latency divisor in its binding, and sends it with the latency")
    {
        ScriptedHost host;
        const auto bindWith = [&](int64_t latency, std::optional<int64_t> divisor)
        {
            {
                std::lock_guard<std::mutex> lock(host.service.mutex);
                host.service.latency = latency;
                host.service.latencyDivisor = divisor;
            }
            auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
            auto opened = endpoint->open({ std::chrono::steady_clock::now() + 5s });
            return std::make_pair(endpoint, std::move(opened));
        };

        // A binding without the divisor, or with one below 1, is incomplete.
        auto missing = bindWith(0, std::nullopt).second;
        REQUIRE_FALSE(missing);
        CHECK_EQ(missing.getError().code, StatusCode::eInternalError);
        auto zero = bindWith(0, 0).second;
        REQUIRE_FALSE(zero);
        CHECK_EQ(zero.getError().code, StatusCode::eInternalError);
        // A latency that is not a whole number of nanoseconds is not supported.
        auto fractional = bindWith(3, 2).second;
        REQUIRE_FALSE(fractional);
        CHECK_EQ(fractional.getError().code, StatusCode::eNotSupported);
        // Otherwise the latency is latencyMinNs / latencyMinDivisor.
        auto [endpoint, opened] = bindWith(500, 2);
        REQUIRE(opened);
        CHECK_EQ(endpoint->getBinding().getValue().latencyMin.count(), 250);

        // A step write that carries a latency carries the divisor 1 with it.
        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        interfaces::details::StepWrite step;
        step.latencyMin = interfaces::Duration(40);
        REQUIRE(endpoint->write(step, {}));
        std::lock_guard<std::mutex> lock(host.service.mutex);
        REQUIRE_EQ(host.service.writes.size(), 1u);
        const auto& progress = host.service.writes[0].write(host.service.writes[0].write_size() - 1).update();
        std::vector<std::pair<std::string, int64_t>> columns;
        for (const auto& column : progress.values())
        {
            auto values = protocol::decodeValues(column.values());
            REQUIRE(values);
            columns.emplace_back(
                column.attribute().attribute_name(),
                std::get<array::Array>(values.getValue().getStorage()).get<std::vector<int64_t>>().front());
        }
        CHECK_EQ(columns, std::vector<std::pair<std::string, int64_t>>{ { "__sp:deadlineNs", INT64_MAX },
                                                                        { "__sp:latencyMinNs", 40 },
                                                                        { "__sp:latencyMinDivisor", 1 } });
    }

    TEST_CASE("A remote endpoint sends an output in its step write's payload as it sends one staged before it")
    {
        ScriptedHost host;
        auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(endpoint->open({ std::chrono::steady_clock::now() + 5s }));
        const auto numbers = [](auto data, std::vector<int64_t> shape, std::optional<std::string> typeName = {})
        {
            interfaces::Values values(array::Array(std::move(data)).reshape(array::Shape(std::move(shape))));
            values.setTypeName(std::move(typeName));
            return values;
        };
        interfaces::Values text(interfaces::Values::StringList{ "y" });
        text.setTypeName(std::string("string"));
        struct Sent
        {
            std::string attribute;
            interfaces::Values values;
            // The column's type name, which the host checks against the stored type, and its packed arm.
            std::optional<std::string> typeName;
            std::string arm;
        };
        const std::vector<Sent> sent{
            // A type the caller names travels named, also where the arm alone implies it.
            { "named", numbers(std::vector<double>{ 1, 2, 3 }, { 1, 3 }, "double[]"), "double_array",
              "packed_double_array" },
            { "scalar", numbers(std::vector<float>{ 2 }, { 1 }, "float"), "float", "packed_float" },
            { "text", text, "string", "packed_string" },
            // Untyped values travel unnamed in the arm of untyped values, also flattened tuples.
            { "untyped", numbers(std::vector<double>{ 1, 2, 3 }, { 1, 3 }), std::nullopt, "packed_double_array" },
            { "flat", numbers(std::vector<float>{ 1, 2, 3, 4 }, { 1, 4 }), std::nullopt, "packed_float_array" },
        };
        // Untyped values of rank three are refused before anything is sent: a name could differ from the stored type,
        // as a tuple's of four floating-point components from a quaternion, and fail the run.
        const std::vector<interfaces::Values> refused{
            numbers(std::vector<float>{ 1, 2, 3, 4 }, { 1, 2, 2 }),
            numbers(std::vector<int>{ 1, 2, 3, 4 }, { 1, 1, 4 }),
            numbers(std::vector<float>{ 1, 0, 0, 0 }, { 1, 1, 4 }),
            numbers(std::vector<double>{ 1, 0, 0, 1, 1, 0, 0, 1 }, { 1, 2, 4 }),
            numbers(std::vector<double>{ 1, 2 }, { 1, 2, 1 }),
        };
        const interfaces::Query prim(std::vector<std::string>{ "/A" });
        const auto columns = [&](size_t request)
        {
            std::map<std::string, nvidia::omniverse::simulation::worldstate::v1::ValueColumn> found;
            std::lock_guard<std::mutex> lock(host.service.mutex);
            REQUIRE_GT(host.service.writes.size(), request);
            for (const auto& write : host.service.writes[request].write())
            {
                for (const auto& column : write.update().values())
                {
                    if (column.attribute().attribute_name().rfind("__sp:", 0) != 0)
                    {
                        found[column.attribute().attribute_name()] = column.values();
                    }
                }
            }
            return found;
        };

        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        for (const auto& values : refused)
        {
            const auto staged = endpoint->stageWrite(prim, "refused", values, std::nullopt);
            REQUIRE_FALSE(staged);
            CHECK_EQ(staged.getError().code, StatusCode::eInvalidArgument);
        }
        for (const auto& [attribute, values, typeName, arm] : sent)
        {
            REQUIRE_MESSAGE(endpoint->stageWrite(prim, attribute, values, std::nullopt), attribute);
        }
        REQUIRE(endpoint->write({}, {}));
        const auto staged = columns(0);

        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            host.service.activationTime = 1;
        }
        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        for (const auto& values : refused)
        {
            interfaces::details::StepWrite step;
            step.payload.push_back({ { "/A" }, "refused", values, std::nullopt });
            const auto written = endpoint->write(step, {});
            REQUIRE_FALSE(written);
            CHECK_EQ(written.getError().code, StatusCode::eInvalidArgument);
        }
        interfaces::details::StepWrite step;
        for (const auto& [attribute, values, typeName, arm] : sent)
        {
            step.payload.push_back({ { "/A" }, attribute, values, std::nullopt });
        }
        REQUIRE(endpoint->write(step, {}));
        const auto carried = columns(1);
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            CHECK_EQ(host.service.writes.size(), 2u);
        }

        REQUIRE_EQ(staged.size(), sent.size());
        REQUIRE_EQ(carried.size(), sent.size());
        for (const auto& [attribute, values, typeName, arm] : sent)
        {
            CAPTURE(attribute);
            const auto& column = staged.at(attribute);
            CHECK_EQ(column.SerializeAsString(), carried.at(attribute).SerializeAsString());
            CHECK_EQ(column.has_type_name(), typeName.has_value());
            CHECK_EQ(column.type_name(), typeName.value_or(""));
            CHECK_EQ(nvidia::omniverse::simulation::worldstate::v1::ValueColumn::descriptor()
                         ->FindFieldByNumber(column.packed_case())
                         ->name(),
                     arm);
        }
    }

    TEST_CASE("A remote endpoint's run barrier refused because the host's run retired keeps the run_retired detail")
    {
        ScriptedHost host;
        // As a SimulationServer refuses the barrier when the run it served retired before it read the run's mapping:
        // the refusal of the host's context, with its detail.
        const auto refuse = [](const char* details)
        {
            return [details](::grpc::ServerContext& context)
            {
                context.AddTrailingMetadata(std::string(protocol::g_kStatusCodeMetadata),
                                            std::to_string(static_cast<int>(StatusCode::ePreconditionFailed)));
                if (details)
                {
                    context.AddTrailingMetadata(std::string(protocol::g_kStatusDetailsMetadata), details);
                }
                return ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "The simulation was closed or replaced");
            };
        };
        const auto open = [&](const char* details)
        {
            {
                std::lock_guard<std::mutex> lock(host.service.mutex);
                host.service.barrierAnswer = refuse(details);
            }
            auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
            auto opened = endpoint->open({ std::chrono::steady_clock::now() + 5s });
            REQUIRE_FALSE(opened);
            CHECK_EQ(opened.getError().code, StatusCode::ePreconditionFailed);
            return opened.getError();
        };
        CHECK(interfaces::details::isRunRetired(open("run_retired")));
        // A refusal without the detail carries none.
        CHECK_FALSE(interfaces::details::isRunRetired(open(nullptr)));
    }

    TEST_CASE("A remote endpoint whose host's context left the run's stage is refused at its barrier with run_retired")
    {
        Host host({ interfaces::SimulationViewContext{ "controller", interfaces::RationalRate{ 30, 1 } } });
        REQUIRE(host.simulation->attachParticipant("controller", false, 1));
        StopOnExit stop{ *host.simulation };
        // The run starts, and waits for the controller's first activation.
        auto started =
            std::async(std::launch::async, [&] { return host.simulation->step(interfaces::Duration(25'000'000)); });
        for (int waited = 0; host.simulation->getState() != interfaces::SimulationState::eRunning && waited < 1000;
             ++waited)
        {
            std::this_thread::sleep_for(10ms);
        }
        REQUIRE_EQ(host.simulation->getState(), interfaces::SimulationState::eRunning);
        // The host's context leaves the run's stage, so the run the server served retired while the simulation runs.
        REQUIRE(host.context->close());
        REQUIRE(host.context->create(interfaces::SerializedUsd{ ISAACSIM_TEST_STAGE_HEADER, std::nullopt }));
        REQUIRE(host.context->finalize());
        auto endpoint = host.connect("controller");
        const auto opened = endpoint->open({ std::chrono::steady_clock::now() + 10s });
        REQUIRE_FALSE(opened);
        CHECK_EQ(opened.getError().code, StatusCode::ePreconditionFailed);
        CHECK_MESSAGE(interfaces::details::isRunRetired(opened.getError()), opened.getError().message);
        endpoint->close();
        host.simulation->stop();
        REQUIRE(started.wait_for(10s) == std::future_status::ready);
    }

    TEST_CASE("A remote endpoint read reports the first unanswered prim absent, and other answered prims as an error")
    {
        ScriptedHost host;
        auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(endpoint->open({ std::chrono::steady_clock::now() + 5s }));
        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        const auto answer = [&](std::vector<std::string> paths)
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            host.service.readAnswer =
                [paths](nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse& response)
            {
                auto* set = response.add_result_sets();
                set->add_attributes("usd-path");
                REQUIRE(protocol::encodeValues(interfaces::Values(paths), *set->add_columns()));
                set->add_attributes("m");
                REQUIRE(protocol::encodeValues(
                    interfaces::Values(array::Array(std::vector<int64_t>(paths.size(), 1))), *set->add_columns()));
                return ::grpc::Status::OK;
            };
        };
        const interfaces::Query both(std::vector<std::string>{ "/A", "/B" });

        answer({ "/A" });
        const auto partial = endpoint->read(both, "m", std::nullopt);
        REQUIRE_FALSE(partial);
        CHECK(interfaces::details::isAbsent(partial.getError()));
        CHECK_EQ(std::get<std::string>(partial.getError().details.at("path")), "/B");

        // The same prims in another order, or prims that were not read, are not an absence.
        answer({ "/B", "/A" });
        const auto reordered = endpoint->read(both, "m", std::nullopt);
        REQUIRE_FALSE(reordered);
        CHECK_EQ(reordered.getError().code, StatusCode::eInternalError);
        CHECK_FALSE(interfaces::details::isAbsent(reordered.getError()));

        answer({ "/A", "/B" });
        CHECK(endpoint->read(both, "m", std::nullopt));
    }

    TEST_CASE("A remote endpoint reads several attributes from the sets the service answers")
    {
        using nvidia::omniverse::simulation::worldstate::v1::ReadWorldStateResponse;
        ScriptedHost host;
        auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(endpoint->open({ std::chrono::steady_clock::now() + 5s }));
        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        const auto answer = [&](std::function<void(ReadWorldStateResponse&)> fill)
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            host.service.readAnswer = [fill](ReadWorldStateResponse& response)
            {
                fill(response);
                return ::grpc::Status::OK;
            };
        };
        const std::vector<std::string> both{ "/A", "/B" };
        const auto addSet = [&](ReadWorldStateResponse& response, const std::vector<std::string>& paths,
                                const std::vector<std::pair<std::string, interfaces::Values>>& columns)
        {
            auto* set = response.add_result_sets();
            set->add_attributes("usd-path");
            REQUIRE(protocol::encodeValues(interfaces::Values(paths), *set->add_columns()));
            for (const auto& [name, values] : columns)
            {
                set->add_attributes(name);
                REQUIRE(protocol::encodeValues(values, *set->add_columns()));
            }
            return set;
        };
        const auto ints = [](std::vector<int64_t> rows) { return interfaces::Values(array::Array(std::move(rows))); };
        const auto doubles = [](std::vector<double> rows) { return interfaces::Values(array::Array(std::move(rows))); };

        // Attributes of different value types come in sets of their own, and rows keep the paths' order.
        answer(
            [&](ReadWorldStateResponse& response)
            {
                addSet(response, both, { { "i", ints({ 1, 2 }) } });
                addSet(response, both, { { "d", doubles({ 0.5, 1.5 }) } });
            });
        auto read = endpoint->readAttributes(both, { "d", "i" });
        REQUIRE_MESSAGE(read.hasValue(), (read ? std::string() : read.getError().message));
        CHECK_EQ(std::get<array::Array>(read.getValue()[0].getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 0.5, 1.5 });
        CHECK_EQ(std::get<array::Array>(read.getValue()[1].getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 1, 2 });

        // A repeated attribute name is answered twice, and repeated paths are rows of their own.
        const std::vector<std::string> repeated{ "/A", "/A", "/B" };
        answer([&](ReadWorldStateResponse& response) { addSet(response, repeated, { { "i", ints({ 1, 1, 2 }) } }); });
        auto twice = endpoint->readAttributes(repeated, { "i", "i" });
        REQUIRE(twice);
        REQUIRE_EQ(twice.getValue().size(), 2u);
        CHECK_EQ(std::get<array::Array>(twice.getValue()[0].getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 1, 1, 2 });
        CHECK_EQ(std::get<array::Array>(twice.getValue()[1].getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 1, 1, 2 });

        // An attribute in two sets is held with different types.
        answer(
            [&](ReadWorldStateResponse& response)
            {
                addSet(response, { "/A" }, { { "i", ints({ 1 }) } });
                addSet(response, { "/B" }, { { "i", doubles({ 1.0 }) } });
            });
        auto split = endpoint->readAttributes(both, { "i" });
        REQUIRE_FALSE(split);
        CHECK_EQ(split.getError().code, StatusCode::eInvalidArgument);
        CHECK_FALSE(interfaces::details::isAbsent(split.getError()));

        // A column that does not decode is an internal error, not an absence.
        answer(
            [&](ReadWorldStateResponse& response)
            {
                auto* set = addSet(response, both, {});
                set->add_attributes("i");
                set->add_columns();
            });
        auto broken = endpoint->readAttributes(both, { "i" });
        REQUIRE_FALSE(broken);
        CHECK_EQ(broken.getError().code, StatusCode::eInternalError);
        CHECK_FALSE(interfaces::details::isAbsent(broken.getError()));

        // An attribute nobody answered is absent at the first prim.
        answer([&](ReadWorldStateResponse& response) { addSet(response, both, { { "i", ints({ 1, 2 }) } }); });
        auto none = endpoint->readAttributes(both, { "i", "n" });
        REQUIRE_FALSE(none);
        CHECK(interfaces::details::isAbsent(none.getError()));
        CHECK_EQ(std::get<std::string>(none.getError().details.at(std::string(interfaces::details::g_kAbsentPathDetail))),
                 "/A");

        // Read keeping what the service answered: the holders of each attribute in the order read, repeats kept, and
        // the prims without it.
        const std::vector<std::string> four{ "/A", "/B", "/A", "/C" };
        answer(
            [&](ReadWorldStateResponse& response)
            {
                addSet(response, { "/A", "/A", "/C" }, { { "i", ints({ 1, 1, 3 }) } });
                addSet(response, { "/B" }, { { "d", doubles({ 2.5 }) } });
            });
        auto present = endpoint->readAttributesPresent(four, { "i", "d", "n", "i" });
        REQUIRE_MESSAGE(present.hasValue(), (present ? std::string() : present.getError().message));
        REQUIRE_EQ(present.getValue().size(), 4u);
        CHECK_EQ(present.getValue()[0].paths, std::vector<std::string>{ "/A", "/A", "/C" });
        CHECK_EQ(std::get<array::Array>(present.getValue()[0].values.getStorage()).get<std::vector<int64_t>>(),
                 std::vector<int64_t>{ 1, 1, 3 });
        CHECK_EQ(present.getValue()[0].absent, std::vector<std::string>{ "/B" });
        CHECK_EQ(present.getValue()[1].paths, std::vector<std::string>{ "/B" });
        CHECK_EQ(std::get<array::Array>(present.getValue()[1].values.getStorage()).get<std::vector<double>>(),
                 std::vector<double>{ 2.5 });
        CHECK_EQ(present.getValue()[1].absent, std::vector<std::string>{ "/A", "/A", "/C" });
        CHECK(present.getValue()[2].paths.empty());
        CHECK_EQ(present.getValue()[2].absent, four);
        CHECK_EQ(present.getValue()[3].paths, present.getValue()[0].paths);
        // A read that needs every prim fails at the first without the attribute.
        auto strict = endpoint->readAttributes(four, { "i" });
        REQUIRE_FALSE(strict);
        CHECK(interfaces::details::isAbsent(strict.getError()));
        CHECK_EQ(
            std::get<std::string>(strict.getError().details.at(std::string(interfaces::details::g_kAbsentPathDetail))),
            "/B");
        // Holders out of the order read are not a partial answer.
        answer(
            [&](ReadWorldStateResponse& response) {
                addSet(response, { "/C", "/A" }, { { "i", ints({ 3, 1 }) } });
            });
        auto reordered = endpoint->readAttributesPresent(four, { "i" });
        REQUIRE_FALSE(reordered);
        CHECK_EQ(reordered.getError().code, StatusCode::eInternalError);
        // Holders with different types still fail the read, naming the attribute.
        answer(
            [&](ReadWorldStateResponse& response)
            {
                addSet(response, { "/A" }, { { "i", ints({ 1 }) } });
                addSet(response, { "/B" }, { { "i", doubles({ 1.0 }) } });
            });
        auto mixed = endpoint->readAttributesPresent(both, { "i" });
        REQUIRE_FALSE(mixed);
        CHECK_EQ(mixed.getError().code, StatusCode::eInvalidArgument);
        CHECK_FALSE(interfaces::details::isAbsent(mixed.getError()));
        CHECK_EQ(std::get<std::string>(mixed.getError().details.at(std::string(remote::g_kMixedTypesDetail))), "i");

        // An attribute is selected by name.
        for (const std::string& name : { std::string(), std::string("usd-path") })
        {
            auto invalid = endpoint->readAttributes(both, { "i", name });
            REQUIRE_FALSE(invalid);
            CHECK_EQ(invalid.getError().code, StatusCode::eInvalidArgument);
            CHECK_NE(invalid.getError().message.find("'" + name + "'"), std::string::npos);
        }
    }

    TEST_CASE(
        "A remote endpoint latches a terminal answer, names it on its activation reads, and maps a "
        "configuration error")
    {
        ScriptedHost host;
        auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(endpoint->open({ std::chrono::steady_clock::now() + 5s }));
        REQUIRE(endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s }));
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            host.service.writeAnswer = [](::grpc::ServerContext& context)
            {
                context.AddTrailingMetadata("isaac-component-write-outcome", "terminal");
                return ::grpc::Status(::grpc::StatusCode::INTERNAL, "the World State epoch is terminal");
            };
        }
        auto written = endpoint->write({}, {});
        REQUIRE_FALSE(written);
        CHECK_EQ(written.getError().code, StatusCode::eInternalError);
        // The terminal answer ends the participant: later step writes and staging fail without reaching the host.
        auto again = endpoint->write({}, {});
        REQUIRE_FALSE(again);
        CHECK_EQ(again.getError().code, StatusCode::eInternalError);
        CHECK_FALSE(endpoint->stageWrite(interfaces::Query(std::vector<std::string>{ "/A" }), "m", integer(1), {}));
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            CHECK_EQ(host.service.writes.size(), 1u);
            // The host answers the run's end to the terminal view's activation read.
            host.service.activationAnswer = [](::grpc::ServerContext& context)
            {
                context.AddTrailingMetadata("isaac-component-run-state", "stopped");
                return ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "the simulation run stopped");
            };
        }
        auto ended = endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s });
        REQUIRE_FALSE(ended);
        CHECK_EQ(ended.getError().code, StatusCode::eStopped);
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            CHECK_EQ(host.service.viewTerminals, std::vector<std::string>{ "", "terminal" });
        }

        // An unresolved answer that first arrives on an activation read latches as well.
        auto other = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(other->open({ std::chrono::steady_clock::now() + 5s }));
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            host.service.viewTerminals.clear();
            host.service.activationAnswer = [](::grpc::ServerContext& context)
            {
                context.AddTrailingMetadata("isaac-component-write-outcome", "unresolved");
                return ::grpc::Status(::grpc::StatusCode::UNKNOWN, "unresolved");
            };
        }
        CHECK_EQ(other->waitForActivation({ std::chrono::steady_clock::now() + 5s }).getError().code,
                 StatusCode::eAmbiguousWrite);
        CHECK_EQ(other->waitForActivation({ std::chrono::steady_clock::now() + 5s }).getError().code,
                 StatusCode::eAmbiguousWrite);
        CHECK_EQ(other->write({}, {}).getError().code, StatusCode::eAmbiguousWrite);
        {
            std::lock_guard<std::mutex> lock(host.service.mutex);
            CHECK_EQ(host.service.viewTerminals, std::vector<std::string>{ "", "unresolved" });
            // A host without the status code trailer reports a configuration error by name.
            host.service.activationAnswer = [](::grpc::ServerContext& context)
            {
                context.AddTrailingMetadata("isaac-component-endpoint-error", "invalid_configuration");
                return ::grpc::Status(::grpc::StatusCode::FAILED_PRECONDITION, "the rate does not match");
            };
        }
        auto third = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
        REQUIRE(third->open({ std::chrono::steady_clock::now() + 5s }));
        CHECK_EQ(third->waitForActivation({ std::chrono::steady_clock::now() + 5s }).getError().code,
                 StatusCode::eInvalidArgument);
    }

    TEST_CASE("A remote endpoint refuses an activation whose time is not a whole int64")
    {
        ScriptedHost host;
        for (const auto* time : { "9223372036854775808", "", "5ns" })
        {
            {
                std::lock_guard<std::mutex> lock(host.service.mutex);
                host.service.activationAnswer = [time](::grpc::ServerContext& context)
                {
                    context.AddTrailingMetadata("isaac-component-activation-time-ns", time);
                    return ::grpc::Status::OK;
                };
            }
            auto endpoint = remote::RemoteExecutionEndpoint::connect(endpointConfig(host.target, "physics")).getValue();
            REQUIRE(endpoint->open({ std::chrono::steady_clock::now() + 5s }));
            const auto activated = endpoint->waitForActivation({ std::chrono::steady_clock::now() + 5s });
            REQUIRE_FALSE(activated);
            CHECK_EQ(activated.getError().code, StatusCode::eInternalError);
        }
    }
}
