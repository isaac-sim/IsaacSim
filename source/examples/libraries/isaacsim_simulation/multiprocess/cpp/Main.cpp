// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/context/remote/RemoteExecutionEndpoint.hpp>
#include <isaacsim/server/simulation/SimulationServer.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/transport/grpc/GrpcConnection.hpp>
#include <isaacsim/transport/grpc/GrpcListener.hpp>

#include <chrono>
#include <cstdlib>
#include <exception>
#include <future>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace context = isaacsim::context::local;
namespace server = isaacsim::server::simulation;
namespace remote = isaacsim::context::remote;
namespace transport = isaacsim::transport::grpc;

namespace
{

constexpr const char* g_kSimulationId = "multiprocess";

interfaces::Values integer(int value)
{
    return interfaces::Values(array::Array(std::vector<int>{ value }));
}

int readInteger(const interfaces::IData& data, const char* path, const char* attribute)
{
    const auto values = data.read(std::string(path), attribute).getValue();
    // A view reads one value per prim, and a context one per prim in a column of one: item() reads either.
    return std::get<array::Array>(values.getStorage()).item<int>();
}

/** @brief The participant process: a 30 Hz controller that steps a simulation running in the host process. */
void runController(const std::string& address)
{
    // The endpoint calls the host over a gRPC connection, and names the simulation and the participant the host
    // attached; the host decides its rate.
    remote::RemoteExecutionEndpointConfig config;
    config.connection = transport::GrpcConnection::create({ address }).getValue();
    config.simulationId = g_kSimulationId;
    config.participantId = "controller";
    auto endpoint = remote::RemoteExecutionEndpoint::connect(config).getValue();
    // The same SimulationView an in-process component uses, so the loop below is unchanged.
    auto controller = runtime::SimulationView::create(endpoint).getValue();
    int activations = 0;
    try
    {
        while (controller->step().getValue())
        {
            const int command = readInteger(*controller, "/Sensor", "observation") * 10;
            controller->write(std::string("/Controller"), "command", integer(command)).getValue();
            std::cout << controller->getCurrentTime() << " ns controller: command=" << command << '\n';
            ++activations;
        }
    }
    catch (const std::exception& error)
    {
        // Tell the host, so the run fails now instead of waiting for this participant.
        (void)endpoint->participantFailed(error.what());
        throw;
    }
    std::cout << "controller=" << activations << " activations" << std::endl;
}

/** @brief The host process: owns the stage and the run, steps a 60 Hz producer, and serves the controller. */
void runHost(const std::string& self)
{
    // The server also serves the run's data through this context, so it is shared.
    const auto localContext = context::makeLocalContext();
    localContext->create().getValue();
    localContext->definePrim({ "/Sensor", "/Controller" }, "Xform").getValue();
    localContext->finalize().getValue();
    auto simulation = runtime::makeSimulation(localContext->getStageId()).getValue();
    simulation->create().getValue();
    simulation->attachParticipant("producer", false, 1).getValue();
    // The controller is attached here like any participant, but steps in another process.
    simulation->attachParticipant("controller", false, 2).getValue();

    // Serve the run to other processes over gRPC, on a free port. The host binds each remote participant on its first
    // request.
    auto listener = transport::GrpcListener::create({ "127.0.0.1:0" }).getValue();
    server::SimulationServerConfig config;
    config.simulationId = g_kSimulationId;
    config.listeners = { listener };
    config.bindParticipant = runtime::makeEndpointBinder(simulation, interfaces::RationalRate{ 30, 1 }).getValue();
    auto grpcServer = server::SimulationServer::start(simulation, localContext, config).getValue();
    const std::string address = "127.0.0.1:" + std::to_string(listener->getPort());

    // Start the controller's process. On another machine, run this program with `--participant <host:port>`.
    std::string command = "\"" + self + "\" --participant " + address;
#ifdef _WIN32
    // cmd.exe strips the outer quotes of a command that starts with one.
    command = "\"" + command + "\"";
#endif
    auto participant = std::async(std::launch::async, [command] { return std::system(command.c_str()); });

    auto producer =
        simulation->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } }).getValue();
    auto producing =
        std::async(std::launch::async,
                   [&]
                   {
                       int count = 0;
                       while (producer->step().getValue())
                       {
                           producer->write(std::string("/Sensor"), "observation", integer(++count)).getValue();
                       }
                       return count;
                   });
    // The run waits for the controller's process at every one of its activations.
    auto running = std::async(std::launch::async, [&] { return simulation->step(interfaces::Duration(100'000'000)); });
    // A controller process that exits early, for example one that cannot start, fails the run instead of stalling it.
    std::optional<int> participantExit;
    while (running.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready)
    {
        if (!participantExit && participant.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        {
            participantExit = participant.get();
            if (*participantExit != 0)
            {
                simulation->fail(
                    interfaces::Status{ interfaces::StatusCode::eInternalError, "The controller's process failed", {} });
            }
        }
    }
    const auto stepped = running.get();
    simulation->stop();
    const int produced = producing.get();
    if (!participantExit)
    {
        participantExit = participant.get();
    }
    stepped.getValue();
    if (*participantExit != 0)
    {
        throw std::runtime_error("The controller's process failed");
    }
    std::cout << "final command=" << readInteger(*localContext, "/Controller", "command") << '\n';
    std::cout << "producer=" << produced << " activations" << std::endl;
    grpcServer->shutdown();
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc == 3 && std::string(argv[1]) == "--participant")
        {
            runController(argv[2]);
        }
        else
        {
            runHost(argv[0]);
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Multiprocess example failed: " << error.what() << '\n';
        return 1;
    }
}
