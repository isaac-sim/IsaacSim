// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "isaacsim/physics/registration/Physics.hpp"

#include "SimulationRegistry.hpp"

#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

SimulationId registerSimulation(const SimulationBackend& simulation, const std::string& simulationName)
{
    return getSimulationRegistry().registerSimulation(simulation, simulationName);
}

void unregisterSimulation(const SimulationId& simulationId)
{
    getSimulationRegistry().unregisterSimulation(simulationId);
}

const SimulationBackend* getSimulation(const SimulationId& simulationId)
{
    return getSimulationRegistry().getSimulation(simulationId);
}

std::string getSimulationName(const SimulationId& simulationId)
{
    return getSimulationRegistry().getSimulationName(simulationId);
}

size_t getSimulationCount()
{
    return getSimulationRegistry().getSimulationCount();
}

std::vector<SimulationId> getSimulationIds()
{
    return getSimulationRegistry().getSimulationIds();
}

std::vector<SimulationEntry> getSimulationEntries()
{
    return getSimulationRegistry().getSimulationEntries();
}

std::vector<SimulationInfo> getSimulationInfos()
{
    return getSimulationRegistry().getSimulationInfos();
}

std::optional<SimulationEntry> getSimulationEntry(const SimulationId& simulationId)
{
    return getSimulationRegistry().getSimulationEntry(simulationId);
}

void activateSimulation(const SimulationId& simulationId)
{
    getSimulationRegistry().activateSimulation(simulationId);
}

void deactivateSimulation(const SimulationId& simulationId)
{
    getSimulationRegistry().deactivateSimulation(simulationId);
}

bool isSimulationActive(const SimulationId& simulationId)
{
    return getSimulationRegistry().isSimulationActive(simulationId);
}

SimulationId getActiveSimulationId(const std::string& simulationName)
{
    // Every match is counted rather than returning the first: activation is not exclusive, so several
    // simulations can carry one name, and the registry is unordered. Returning whichever the map happened to
    // yield first would bind callers to a different simulation between runs.
    std::vector<SimulationId> matches;
    for (const SimulationInfo& info : getSimulationRegistry().getSimulationInfos())
    {
        if (info.isActive && info.simulationName == simulationName)
        {
            matches.push_back(info.id);
        }
    }
    if (matches.size() > 1)
    {
        throw std::runtime_error("getActiveSimulationId: " + std::to_string(matches.size()) +
                                 " active simulations named '" + simulationName +
                                 "'; the caller must identify one rather than this choosing");
    }
    return matches.empty() ? g_kInvalidSimulationId : matches.front();
}

SubscriptionId subscribeSimulationRegistryEvents(OnSimulationRegistryEventFunction onEvent)
{
    return getSimulationRegistry().subscribeSimulationRegistryEvents(std::move(onEvent));
}

void unsubscribeSimulationRegistryEvents(SubscriptionId subscriptionId)
{
    getSimulationRegistry().unsubscribeSimulationRegistryEvents(subscriptionId);
}

} // namespace registration
} // namespace physics
} // namespace isaacsim
