// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/context/local/LocalContext.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>

#include <array>
#include <exception>
#include <future>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace runtime = isaacsim::simulation;
namespace context = isaacsim::context::local;

namespace
{

interfaces::Values integer(int value)
{
    return interfaces::Values(array::Array(std::vector<int>{ value }));
}

int readInteger(runtime::SimulationView& view, const char* path, const char* attribute)
{
    const auto values = view.read(std::string(path), attribute).getValue();
    return std::get<array::Array>(values.getStorage()).get<std::vector<int>>().front();
}

void run()
{
    // Author the stage before the simulation starts; the components exchange data through its attributes.
    // Declared before the simulation, the context closes its stage after the simulation that borrows it.
    context::LocalContext localContext;
    localContext.create().getValue();
    localContext.definePrim({ "/Sensor", "/Controller" }, "Xform").getValue();
    // Move the authored stage to OVStage, which the simulation borrows.
    localContext.finalize().getValue();
    auto simulation = runtime::makeSimulation(localContext.getStageId()).getValue();
    simulation->create().getValue();
    simulation->attachParticipant("producer", false, 1).getValue();
    simulation->attachParticipant("controller", true, 2, { "producer" }).getValue();
    simulation->attachParticipant("reporter", false, 3).getValue();
    auto producer =
        simulation->bindView(interfaces::SimulationViewContext{ "producer", interfaces::RationalRate{ 60, 1 } }).getValue();
    auto controller = simulation->bindView(interfaces::SimulationViewContext{ "controller" }).getValue();
    auto reporter =
        simulation->bindView(interfaces::SimulationViewContext{ "reporter", interfaces::RationalRate{ 30, 1 } }).getValue();

    // Counters for the summary; component data lives on the stage.
    int producerCount = 0;
    std::vector<int> commands;
    std::vector<int> reportedCommands;
    std::array<std::future<void>, 3> workers;
    std::exception_ptr failure;
    auto launch = [&](auto component)
    {
        return std::async(
            std::launch::async,
            [&, component]
            {
                try
                {
                    component();
                }
                catch (const std::exception& error)
                {
                    simulation->fail(interfaces::Status{ interfaces::StatusCode::eInternalError, error.what() });
                    throw;
                }
            });
    };
    try
    {
        workers[0] = launch(
            [&]
            {
                while (producer->step().getValue())
                {
                    ++producerCount;
                    if (producerCount % 4 != 2)
                    {
                        // Writing is the publication that triggers the reactive controller.
                        producer->write(std::string("/Sensor"), "observation", integer(producerCount)).getValue();
                        std::cout << producer->getCurrentTime() << " ns producer: observation=" << producerCount << '\n';
                    }
                    else
                    {
                        std::cout << producer->getCurrentTime() << " ns producer: NoOutput\n";
                    }
                }
            });
        workers[1] = launch(
            [&]
            {
                while (controller->step().getValue())
                {
                    const int command = readInteger(*controller, "/Sensor", "observation") * 10;
                    controller->write(std::string("/Controller"), "command", integer(command)).getValue();
                    commands.push_back(command);
                    std::cout << controller->getCurrentTime() << " ns controller: command=" << command << '\n';
                }
            });
        workers[2] = launch(
            [&]
            {
                while (reporter->step().getValue())
                {
                    const int command = readInteger(*reporter, "/Controller", "command");
                    reportedCommands.push_back(command);
                    std::cout << reporter->getCurrentTime() << " ns reporter: command=" << command << '\n';
                }
            });
        simulation->step(interfaces::Duration(100'000'000)).getValue();
    }
    catch (...)
    {
        failure = std::current_exception();
    }
    simulation->stop();
    for (auto& worker : workers)
    {
        if (worker.valid())
        {
            try
            {
                worker.get();
            }
            catch (...)
            {
                if (!failure)
                {
                    failure = std::current_exception();
                }
            }
        }
    }
    if (failure)
    {
        std::rethrow_exception(failure);
    }
    // The owner reads the result through its context after the run, one value per prim in a column of one.
    const auto finalCommand = localContext.read(std::string("/Controller"), "command").getValue();
    std::cout << "final command=" << std::get<array::Array>(finalCommand.getStorage()).item<int>() << '\n';

    if (simulation->getCurrentTime() != 100'000'000)
    {
        throw std::runtime_error("Bounded run did not reach its target");
    }
    std::cout << "producer=" << producerCount << " activations, controller=" << commands.size()
              << " activations, reporter=" << reportedCommands.size() << " activations\n";
}

} // namespace

int main()
{
    try
    {
        run();
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "Orchestration example failed: " << error.what() << '\n';
        return 1;
    }
}
