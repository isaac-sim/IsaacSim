// SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

/**
 * @file
 * @brief Simulation registry: registration, lookup, activation, and registry events for physics simulations.
 *
 * @details The simulation registry is synchronized: its functions may be called from several threads at once. Each
 *          call sees the registry as it was at one instant; a sequence of calls, such as getSimulationIds() and then
 *          isSimulationActive() for each identifier, may see changes made meanwhile, which getSimulationEntries()
 *          and getSimulationInfos() avoid by reporting every simulation in one view. Each change delivers its event
 *          on the thread that made it, after releasing the registry's lock, to the subscribers present when it was
 *          made, so a callback may call the registry; a change a callback makes is delivered within that callback,
 *          before the remaining subscribers receive the event being delivered, so a later subscriber may receive the
 *          nested change's event first, such as an unregistration before the registration it follows. Apart from
 *          those nested changes, each subscriber receives the changes made on one thread in their order. Callbacks
 *          for changes made on different threads may run at the same time and in any order, so a subscriber that
 *          needs an order across threads synchronizes itself. The pointer that getSimulation() returns stays valid
 *          only until the simulation is unregistered.
 */

#include "Types.hpp"
#include "simulator/Simulator.hpp"

#include <isaacsim/physics/registration/Export.h>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

/**
 * @brief Types of events emitted by the simulation registry.
 *
 * Registry events are emitted after the associated registry action completes.
 */
enum class SimulationRegistryEventType : uint32_t
{
    /** @brief A new simulation was registered. */
    eSimulationRegistered,

    /** @brief A simulation was unregistered. Its identifier is no longer valid when the callback runs. */
    eSimulationUnregistered,

    /**
     * @brief A simulation activation request completed.
     *
     * Registration creates an active simulation without emitting this event. An explicit activation request emits
     * the event even when the simulation was already active.
     */
    eSimulationActivated,

    /**
     * @brief A simulation deactivation request completed.
     *
     * An explicit deactivation request emits the event even when the simulation was already inactive.
     */
    eSimulationDeactivated,
};

/**
 * @brief Callback invoked after a simulation registry event.
 *
 * @param[in] eventType The type of registry event.
 * @param[in] simulationId The identifier of the affected simulation.
 * @param[in] simulationName The name of the affected simulation.
 *
 * @note References passed to the callback remain valid only for the duration of the callback invocation.
 * @note Exceptions raised by the callback are caught and logged by the registry and do not propagate to the registry
 *       operation that emitted the event.
 */
using OnSimulationRegistryEventFunction = std::function<void(
    SimulationRegistryEventType eventType, const SimulationId& simulationId, const std::string& simulationName)>;

/**
 * @brief Registers a simulation with the physics system.
 *
 * The simulation is initially active. Registration emits an
 * @c SimulationRegistryEventType::eSimulationRegistered event.
 * The registry copies @p simulation; the caller does not need to retain the original function-table object.
 *
 * @param[in] simulation The simulation function table to register.
 * @param[in] simulationName The human-readable simulation name.
 * @return The identifier assigned to the registered simulation.
 */
ISAACSIM_PHYSICS_REGISTRATION_API SimulationId registerSimulation(const SimulationBackend& simulation,
                                                                  const std::string& simulationName);

/**
 * @brief Unregisters a simulation from the physics system.
 *
 * Unregistration emits an @c SimulationRegistryEventType::eSimulationUnregistered event. If @p simulationId is not
 * registered, the function logs an error and does nothing.
 *
 * @param[in] simulationId The identifier of the simulation to unregister.
 */
ISAACSIM_PHYSICS_REGISTRATION_API void unregisterSimulation(const SimulationId& simulationId);

/**
 * @brief A registered simulation's identity and activation, as getSimulationInfos() reports it.
 */
struct SimulationInfo
{
    /** @brief The simulation identifier. */
    SimulationId id;

    /** @brief The name the simulation was registered under. */
    std::string simulationName;

    /** @brief Whether the simulation was active. */
    bool isActive = false;
};

/**
 * @brief A registered simulation with its function tables, as getSimulationEntries() reports it.
 */
struct SimulationEntry : SimulationInfo
{
    /** @brief The registered function tables, which this entry keeps alive after the simulation is unregistered. */
    std::shared_ptr<const SimulationBackend> simulation;
};

/**
 * @brief Retrieves a registered simulation.
 *
 * @param[in] simulationId The simulation identifier.
 * @return A non-owning, registry-owned pointer to the simulation, or @c nullptr if @p simulationId is not registered.
 *         The caller must not delete the pointer. A non-null pointer remains valid until @p simulationId is
 *         unregistered. When another thread may unregister the simulation, use getSimulationEntries(), whose
 *         entries keep the tables alive.
 */
ISAACSIM_PHYSICS_REGISTRATION_API const SimulationBackend* getSimulation(const SimulationId& simulationId);

/**
 * @brief Retrieves the name of a registered simulation.
 *
 * @param[in] simulationId The simulation identifier.
 * @return The simulation name, or an empty string if @p simulationId is not registered.
 */
ISAACSIM_PHYSICS_REGISTRATION_API std::string getSimulationName(const SimulationId& simulationId);

/**
 * @brief Returns the number of registered simulations.
 *
 * @return The number of simulations currently registered with the physics system.
 */
ISAACSIM_PHYSICS_REGISTRATION_API size_t getSimulationCount();

/**
 * @brief Gets the identifiers of all registered simulations.
 *
 * @return The registered simulation identifiers, in unspecified order.
 */
ISAACSIM_PHYSICS_REGISTRATION_API std::vector<SimulationId> getSimulationIds();

/**
 * @brief Gets every registered simulation, with its name, activation and function tables, as one consistent view.
 *
 * @return One entry per registered simulation, in unspecified order. Each entry keeps its function tables alive after
 *         another thread unregisters the simulation; what the tables' callbacks refer to stays the backend's to keep
 *         valid, as a call made through a table taken before the unregistration may still be in progress.
 */
ISAACSIM_PHYSICS_REGISTRATION_API std::vector<SimulationEntry> getSimulationEntries();

/**
 * @brief Gets every registered simulation's identity and activation, as one consistent view, without sharing its
 * function tables.
 * @details Unlike getSimulationEntries(), the caller never becomes the last owner of a simulation's tables, whose
 * release may take the Python interpreter lock, so it may be called while holding another lock.
 *
 * @return One entry per registered simulation, in unspecified order.
 */
ISAACSIM_PHYSICS_REGISTRATION_API std::vector<SimulationInfo> getSimulationInfos();

/**
 * @brief Gets one registered simulation with its name, activation and function tables, without logging when it is not
 * registered.
 *
 * @param[in] simulationId The simulation identifier.
 * @return The entry, which keeps its function tables alive as getSimulationEntries() entries do, or no value if
 *         @p simulationId is not registered.
 */
ISAACSIM_PHYSICS_REGISTRATION_API std::optional<SimulationEntry> getSimulationEntry(const SimulationId& simulationId);

/**
 * @brief Activates a registered simulation.
 *
 * @param[in] simulationId The simulation identifier.
 *
 * @note A registered simulation emits @c SimulationRegistryEventType::eSimulationActivated even if it was already
 *       active. If @p simulationId is not registered, the function logs an error, emits no event, and does nothing.
 */
ISAACSIM_PHYSICS_REGISTRATION_API void activateSimulation(const SimulationId& simulationId);

/**
 * @brief Deactivates a registered simulation.
 *
 * @param[in] simulationId The simulation identifier.
 *
 * @note A registered simulation emits @c SimulationRegistryEventType::eSimulationDeactivated even if it was already
 *       inactive. If @p simulationId is not registered, the function logs an error, emits no event, and does
 *       nothing.
 */
ISAACSIM_PHYSICS_REGISTRATION_API void deactivateSimulation(const SimulationId& simulationId);

/**
 * @brief Reports whether a registered simulation is active.
 *
 * @param[in] simulationId The simulation identifier.
 * @return @c true if the simulation is registered and active; otherwise, @c false.
 */
ISAACSIM_PHYSICS_REGISTRATION_API bool isSimulationActive(const SimulationId& simulationId);

/**
 * @brief Retrieves the active simulation registered under a given name.
 *
 * Names are matched exactly, including case.
 *
 * @param[in] simulationName The simulation name to match.
 * @return The identifier of the active simulation registered under @p simulationName, or
 *         @c g_kInvalidSimulationId when no such simulation is active.
 * @throws std::runtime_error If more than one active simulation carries that name.
 */
ISAACSIM_PHYSICS_REGISTRATION_API SimulationId getActiveSimulationId(const std::string& simulationName);

/**
 * @brief Subscribes to simulation registry events.
 *
 * @param[in] onEvent The callback to invoke for registry events, on the thread of each change, after the change.
 *                    Callbacks for changes made on different threads may run at the same time and in any order, and an
 *                    event may describe a simulation that has changed or been unregistered since.
 * @return A subscription identifier for use with @c unsubscribeSimulationRegistryEvents(), or
 *         @c g_kInvalidSubscriptionId if @p onEvent is empty.
 */
ISAACSIM_PHYSICS_REGISTRATION_API SubscriptionId
subscribeSimulationRegistryEvents(OnSimulationRegistryEventFunction onEvent);

/**
 * @brief Unsubscribes from simulation registry events.
 *
 * @param[in] subscriptionId The identifier returned by @c subscribeSimulationRegistryEvents(). An unknown identifier
 *                           is ignored; @c g_kInvalidSubscriptionId logs an error.
 *
 * @note Event dispatch snapshots the subscription set before invoking callbacks. Removing a subscription does not
 *       cancel an invocation that is already present in such a snapshot, which another thread may still make after
 *       this returns, so a callback's captured state must outlive the subscription, for example by shared ownership.
 */
ISAACSIM_PHYSICS_REGISTRATION_API void unsubscribeSimulationRegistryEvents(SubscriptionId subscriptionId);
} // namespace registration
} // namespace physics
} // namespace isaacsim
