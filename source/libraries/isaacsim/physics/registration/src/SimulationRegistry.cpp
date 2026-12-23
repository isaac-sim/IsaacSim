// SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "SimulationRegistry.hpp"

#include "NoDestructor.hpp"

#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>

#include <cstddef>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <utility>
#include <vector>

namespace
{
const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics.registration");
}

namespace isaacsim
{
namespace physics
{
namespace registration
{

SimulationRegistry& getSimulationRegistry()
{
    // Process-lifetime singleton, intentionally never destroyed. Registered simulations hold callbacks that own
    // Python objects, and at process exit this destructor would run after Py_Finalize(), where releasing them
    // calls into the finalized interpreter. The destructor has no other side effects (no events are emitted).
    static details::NoDestructor<SimulationRegistry> s_registry;
    return *s_registry;
}

SimulationRegistry::SimulationRegistry() : m_nextSimulationId(0), m_nextSubscriptionId(0)
{
}

std::vector<std::shared_ptr<const OnSimulationRegistryEventFunction>> SimulationRegistry::_snapshotSubscriptions() const
{
    std::vector<std::shared_ptr<const OnSimulationRegistryEventFunction>> subscriptions;
    subscriptions.reserve(m_simulationRegistryEventCallbacks.size());
    for (const auto& subscription : m_simulationRegistryEventCallbacks)
    {
        subscriptions.push_back(subscription.second);
    }
    return subscriptions;
}

void SimulationRegistry::_deliver(const Delivery& delivery)
{
    for (const auto& subscription : delivery.subscriptions)
    {
        try
        {
            (*subscription)(delivery.type, delivery.simulationId, delivery.simulationName);
        }
        catch (const std::exception& error)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Simulation registry event callback threw: {}", error.what());
        }
        catch (...)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Simulation registry event callback threw an unknown exception");
        }
    }
}

SimulationId SimulationRegistry::registerSimulation(const SimulationBackend& simulation, const std::string& simulationName)
{
    // Copied before the lock is taken, as copying a Python-backed table takes the interpreter lock, and kept here too,
    // so a failed insertion releases only a reference under the lock.
    const auto table = std::make_shared<const SimulationBackend>(simulation);
    Delivery delivery{ SimulationRegistryEventType::eSimulationRegistered, g_kInvalidSimulationId, simulationName, {} };
    {
        std::unique_lock<std::shared_mutex> lock(m_mutex);
        // Everything that can throw comes before the change, so a change always reports its event.
        delivery.subscriptions = _snapshotSubscriptions();
        const SimulationId simulationId = m_nextSimulationId;
        m_simulations.emplace(simulationId, SimulationRecord{ table, simulationName, true });
        ++m_nextSimulationId;
        delivery.simulationId = simulationId;
    }
    _deliver(delivery);
    return delivery.simulationId;
}

void SimulationRegistry::unregisterSimulation(const SimulationId& simulationId)
{
    Delivery delivery{ SimulationRegistryEventType::eSimulationUnregistered, simulationId, {}, {} };
    std::optional<SimulationRecord> removed;
    {
        std::unique_lock<std::shared_mutex> lock(m_mutex);
        const SimulationMap::iterator simulationIterator = m_simulations.find(simulationId);
        if (simulationIterator != m_simulations.end())
        {
            delivery.subscriptions = _snapshotSubscriptions();
            removed.emplace(std::move(simulationIterator->second));
            m_simulations.erase(simulationIterator);
            delivery.simulationName = std::move(removed->simulationName);
        }
    }
    if (!removed)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "SimulationRegistry::unregisterSimulation: simulation not found");
        return;
    }
    _deliver(delivery);
}

const SimulationBackend* SimulationRegistry::getSimulation(const SimulationId& simulationId) const
{
    {
        std::shared_lock<std::shared_mutex> lock(m_mutex);
        const SimulationMap::const_iterator simulationIterator = m_simulations.find(simulationId);
        if (simulationIterator != m_simulations.end())
        {
            return simulationIterator->second.simulation.get();
        }
    }
    // Logged without the lock, as a host's log consumer may take the interpreter lock.
    ISAACSIM_LOG_ERROR(g_kLogger, "SimulationRegistry::getSimulation: simulation not found");
    return nullptr;
}

std::string SimulationRegistry::getSimulationName(const SimulationId& simulationId) const
{
    {
        std::shared_lock<std::shared_mutex> lock(m_mutex);
        const SimulationMap::const_iterator simulationIterator = m_simulations.find(simulationId);
        if (simulationIterator != m_simulations.end())
        {
            return simulationIterator->second.simulationName;
        }
    }
    ISAACSIM_LOG_ERROR(g_kLogger, "SimulationRegistry::getSimulationName: simulation not found");
    return {};
}

size_t SimulationRegistry::getSimulationCount() const
{
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    return m_simulations.size();
}

std::vector<SimulationId> SimulationRegistry::getSimulationIds() const
{
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    std::vector<SimulationId> simulationIds;
    simulationIds.reserve(m_simulations.size());
    for (const SimulationMap::value_type& simulation : m_simulations)
    {
        simulationIds.push_back(simulation.first);
    }
    return simulationIds;
}

std::vector<SimulationEntry> SimulationRegistry::getSimulationEntries() const
{
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    std::vector<SimulationEntry> entries;
    entries.reserve(m_simulations.size());
    for (const SimulationMap::value_type& simulation : m_simulations)
    {
        entries.push_back(
            SimulationEntry{ { simulation.first, simulation.second.simulationName, simulation.second.isActive },
                             simulation.second.simulation });
    }
    return entries;
}

std::optional<SimulationEntry> SimulationRegistry::getSimulationEntry(const SimulationId& simulationId) const
{
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    const SimulationMap::const_iterator simulationIterator = m_simulations.find(simulationId);
    if (simulationIterator == m_simulations.end())
    {
        return std::nullopt;
    }
    return SimulationEntry{ { simulationIterator->first, simulationIterator->second.simulationName,
                              simulationIterator->second.isActive },
                            simulationIterator->second.simulation };
}

std::vector<SimulationInfo> SimulationRegistry::getSimulationInfos() const
{
    std::shared_lock<std::shared_mutex> lock(m_mutex);
    std::vector<SimulationInfo> infos;
    infos.reserve(m_simulations.size());
    for (const SimulationMap::value_type& simulation : m_simulations)
    {
        infos.push_back(SimulationInfo{ simulation.first, simulation.second.simulationName, simulation.second.isActive });
    }
    return infos;
}

void SimulationRegistry::activateSimulation(const SimulationId& simulationId)
{
    _setActive(simulationId, true);
}

void SimulationRegistry::deactivateSimulation(const SimulationId& simulationId)
{
    _setActive(simulationId, false);
}

void SimulationRegistry::_setActive(const SimulationId& simulationId, bool active)
{
    Delivery delivery{ active ? SimulationRegistryEventType::eSimulationActivated :
                                SimulationRegistryEventType::eSimulationDeactivated,
                       simulationId,
                       {},
                       {} };
    bool found = false;
    {
        std::unique_lock<std::shared_mutex> lock(m_mutex);
        if (const auto simulationIterator = m_simulations.find(simulationId); simulationIterator != m_simulations.end())
        {
            // Everything that can throw comes before the change, so a change always reports its event.
            delivery.simulationName = simulationIterator->second.simulationName;
            delivery.subscriptions = _snapshotSubscriptions();
            simulationIterator->second.isActive = active;
            found = true;
        }
    }
    if (!found)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, active ? "SimulationRegistry::activateSimulation: simulation not found" :
                                               "SimulationRegistry::deactivateSimulation: simulation not found");
        return;
    }
    _deliver(delivery);
}

bool SimulationRegistry::isSimulationActive(const SimulationId& simulationId) const
{
    {
        std::shared_lock<std::shared_mutex> lock(m_mutex);
        const SimulationMap::const_iterator simulationIterator = m_simulations.find(simulationId);
        if (simulationIterator != m_simulations.end())
        {
            return simulationIterator->second.isActive;
        }
    }
    ISAACSIM_LOG_ERROR(g_kLogger, "SimulationRegistry::isSimulationActive: simulation not found");
    return false;
}

SubscriptionId SimulationRegistry::subscribeSimulationRegistryEvents(OnSimulationRegistryEventFunction onEvent)
{
    if (!onEvent)
    {
        ISAACSIM_LOG_ERROR(g_kLogger, "SimulationRegistry::subscribeSimulationRegistryEvents: onEvent is empty");
        return g_kInvalidSubscriptionId;
    }
    // Kept here too, so a failed insertion releases only a reference under the lock.
    const auto subscription = std::make_shared<const OnSimulationRegistryEventFunction>(std::move(onEvent));
    std::unique_lock<std::shared_mutex> lock(m_mutex);
    const SubscriptionId subscriptionId = SubscriptionId(m_nextSubscriptionId);
    m_simulationRegistryEventCallbacks.emplace(subscriptionId, subscription);
    ++m_nextSubscriptionId;
    return subscriptionId;
}

void SimulationRegistry::unsubscribeSimulationRegistryEvents(SubscriptionId subscriptionId)
{
    if (subscriptionId == g_kInvalidSubscriptionId)
    {
        ISAACSIM_LOG_ERROR(
            g_kLogger, "SimulationRegistry::unsubscribeSimulationRegistryEvents: subscriptionId is invalid");
        return;
    }
    // Destroyed after the lock is released, as a Python-backed callback takes the interpreter lock to be released.
    std::shared_ptr<const OnSimulationRegistryEventFunction> removed;
    {
        std::unique_lock<std::shared_mutex> lock(m_mutex);
        const auto subscription = m_simulationRegistryEventCallbacks.find(subscriptionId);
        if (subscription == m_simulationRegistryEventCallbacks.end())
        {
            return;
        }
        removed = std::move(subscription->second);
        m_simulationRegistryEventCallbacks.erase(subscription);
    }
}

} // namespace registration
} // namespace physics
} // namespace isaacsim
