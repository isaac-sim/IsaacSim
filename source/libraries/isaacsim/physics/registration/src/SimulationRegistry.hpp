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

#pragma once

#include <isaacsim/physics/registration/Physics.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

/**
 * @brief Registry entry for one registered simulation.
 */
struct SimulationRecord
{
    /**
     * @brief Copy of the registered simulation function table, shared so that a snapshot taken under the registry's
     * lock copies only a pointer: copying a Python-backed table takes the interpreter lock.
     */
    std::shared_ptr<const SimulationBackend> simulation;

    /** @brief Name the simulation was registered under. */
    std::string simulationName;

    /** @brief Whether the simulation is active. */
    bool isActive;
};

/** @brief Registered simulations keyed by identifier. */
using SimulationMap = std::unordered_map<SimulationId, SimulationRecord, SimulationIdHash>;

/** @brief Registry event callbacks keyed by subscription identifier. */
using SimulationRegistryEventSubscribersMap =
    std::unordered_map<SubscriptionId, std::shared_ptr<const OnSimulationRegistryEventFunction>, SubscriptionIdHash>;

/**
 * @class SimulationRegistry
 * @brief Stores registered simulations and dispatches registry events.
 * @details
 * Operations on an unregistered simulation identifier log an error. Every call is synchronized by one shared mutex,
 * under which no callback runs and no function table is copied or destroyed, since a Python-backed one takes the
 * interpreter lock: tables and callbacks are held by shared pointers, which snapshots copy instead. Each change
 * delivers its own event on its own thread, after releasing the lock, to the subscriptions present when it was made.
 */
class SimulationRegistry
{
public:
    /**
     * @brief Creates an empty registry.
     */
    SimulationRegistry();

    /**
     * @brief Destroys the registry.
     */
    ~SimulationRegistry() = default;

    /**
     * @brief Registers an active simulation and emits @c SimulationRegistryEventType::eSimulationRegistered.
     *
     * @param[in] simulation The simulation function table to copy into the registry.
     * @param[in] simulationName The name to register the simulation under.
     * @return The identifier assigned to the simulation.
     */
    SimulationId registerSimulation(const SimulationBackend& simulation, const std::string& simulationName);

    /**
     * @brief Unregisters a simulation and emits @c SimulationRegistryEventType::eSimulationUnregistered.
     *
     * Logs an error and does nothing if @p simulationId is not registered.
     *
     * @param[in] simulationId The identifier of the simulation to unregister.
     */
    void unregisterSimulation(const SimulationId& simulationId);

    /**
     * @brief Returns a registered simulation.
     *
     * @param[in] simulationId The identifier of the simulation to get.
     * @return A registry-owned pointer to the simulation, valid until it is unregistered, or @c nullptr (with an
     *         error logged) if @p simulationId is not registered.
     */
    const SimulationBackend* getSimulation(const SimulationId& simulationId) const;

    /**
     * @brief Returns the name of a registered simulation.
     *
     * @param[in] simulationId The identifier of the simulation.
     * @return The simulation name, or an empty string (with an error logged) if @p simulationId is not registered.
     */
    std::string getSimulationName(const SimulationId& simulationId) const;

    /**
     * @brief Returns the number of registered simulations.
     *
     * @return The number of registered simulations.
     */
    size_t getSimulationCount() const;

    /**
     * @brief Returns the identifiers of the registered simulations.
     *
     * @return The identifiers, in no particular order.
     */
    std::vector<SimulationId> getSimulationIds() const;

    /**
     * @brief Returns every registered simulation as one consistent view.
     *
     * @return One entry per registered simulation, in no particular order.
     */
    std::vector<SimulationEntry> getSimulationEntries() const;

    /**
     * @brief Returns every registered simulation's identity and activation as one consistent view.
     *
     * @return One entry per registered simulation, in no particular order.
     */
    std::vector<SimulationInfo> getSimulationInfos() const;

    /**
     * @brief Returns one registered simulation with its function tables.
     *
     * @param[in] simulationId The identifier of the simulation.
     * @return The entry, which keeps the tables alive, or no value if @p simulationId is not registered.
     */
    std::optional<SimulationEntry> getSimulationEntry(const SimulationId& simulationId) const;

    /**
     * @brief Marks a simulation active and emits @c SimulationRegistryEventType::eSimulationActivated.
     *
     * The event is emitted even if the simulation was already active. Logs an error and does nothing if
     * @p simulationId is not registered.
     *
     * @param[in] simulationId The identifier of the simulation to activate.
     */
    void activateSimulation(const SimulationId& simulationId);

    /**
     * @brief Marks a simulation inactive and emits @c SimulationRegistryEventType::eSimulationDeactivated.
     *
     * The event is emitted even if the simulation was already inactive. Logs an error and does nothing if
     * @p simulationId is not registered.
     *
     * @param[in] simulationId The identifier of the simulation to deactivate.
     */
    void deactivateSimulation(const SimulationId& simulationId);

    /**
     * @brief Reports whether a simulation is active.
     *
     * @param[in] simulationId The identifier of the simulation to check.
     * @return @c true if the simulation is registered and active; @c false otherwise. An unregistered identifier
     *         also logs an error.
     */
    bool isSimulationActive(const SimulationId& simulationId) const;

    /**
     * @brief Subscribes to simulation registry events.
     *
     * @param[in] onEvent The callback to invoke for each registry event.
     * @return The subscription identifier for unsubscribing, or @c g_kInvalidSubscriptionId (with an error logged) if
     *         @p onEvent is empty.
     */
    SubscriptionId subscribeSimulationRegistryEvents(OnSimulationRegistryEventFunction onEvent);

    /**
     * @brief Unsubscribes from simulation registry events.
     *
     * An unknown identifier is ignored; @c g_kInvalidSubscriptionId logs an error.
     *
     * @param[in] subscriptionId The subscription identifier returned when subscribing.
     */
    void unsubscribeSimulationRegistryEvents(SubscriptionId subscriptionId);

private:
    /**
     * @brief Guards every member below. Callbacks run, and the simulation function tables that a removal releases are
     * destroyed, after it is released, so it is never held while foreign code runs.
     */
    mutable std::shared_mutex m_mutex;

    /** @brief Identifier assigned to the next registered simulation. */
    size_t m_nextSimulationId;

    /** @brief Registered simulations. */
    SimulationMap m_simulations;

    /** @brief Registry event subscriptions. */
    SimulationRegistryEventSubscribersMap m_simulationRegistryEventCallbacks;

    /** @brief Identifier assigned to the next subscription. */
    size_t m_nextSubscriptionId;

    /** @brief A registry change to report, with the subscriptions present when it was made. */
    struct Delivery
    {
        /** @brief What changed. */
        SimulationRegistryEventType type;

        /** @brief The simulation that changed. */
        SimulationId simulationId;

        /** @brief The simulation's name. */
        std::string simulationName;

        /** @brief The subscriptions to call. */
        std::vector<std::shared_ptr<const OnSimulationRegistryEventFunction>> subscriptions;
    };

    /**
     * @brief Marks a simulation active or inactive and emits the matching event, or logs an error if it is not
     * registered.
     *
     * @param[in] simulationId The identifier of the simulation.
     * @param[in] active Whether the simulation becomes active.
     */
    void _setActive(const SimulationId& simulationId, bool active);

    /**
     * @brief Copies the current subscriptions. The caller holds the registry's lock.
     * @return Shared pointers to the subscribed callbacks.
     */
    std::vector<std::shared_ptr<const OnSimulationRegistryEventFunction>> _snapshotSubscriptions() const;

    /**
     * @brief Calls each subscription of a change, without the registry's lock, logging and discarding callback
     * exceptions.
     * @param[in] delivery The change and the subscriptions present when it was made.
     */
    static void _deliver(const Delivery& delivery);
};

/**
 * @brief Returns the process-owned simulation registry.
 *
 * @return A reference to the simulation registry singleton.
 */
SimulationRegistry& getSimulationRegistry();

} // namespace registration
} // namespace physics
} // namespace isaacsim
