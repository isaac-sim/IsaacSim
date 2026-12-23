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

#include "BindingsPhysics.hpp"
#include "NanobindHelpers.hpp"

#include <isaacsim/physics/manager/PhysicsSimulation.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;

namespace
{
// Keepalive for caller-owned objects backing attached stages.
// A borrowed native instance must outlive its attachment, so the simulation holds
// a reference to each such Python owner until it can confirm the stage is detached
// -- a downstream caller can drop its own reference without freeing it under us.
// Kept engine-agnostic: owners are opaque here.
//
// FailedDirty cannot say WHICH stage remains attached -- the new one (a dirty
// rollback) or a previous one (a re-initialize whose detach of the old stage
// failed) -- so the keepAlive holds a set of owners, not a single slot, and drops
// owners only on positive detach confirmation: Ok (previous stages detached, keep
// only the new owner) or a fully successful close (everything detached, drop all).
// A dirty failure at worst over-holds a not-yet-freed owner until the next such
// event. Leaked on purpose; a static-storage nb object would be destroyed during
// interpreter teardown, after Python has finalized.
nb::list& getAttachedStageOwners()
{
    static nb::list* s_owners = new nb::list();
    return *s_owners;
}
} // namespace

void isaacsim::physics::manager::details::bindPhysicsSimulation(nb::module_& module)
{
    using namespace isaacsim::physics::manager;
    using namespace isaacsim::physics::registration;

    module.def(
        "initialize",
        [](uintptr_t ovstage, const char* usdIdentifier, nb::object owner)
        {
            const InitializeResult result = initialize(reinterpret_cast<void*>(ovstage), usdIdentifier);
            if (result == InitializeResult::eOk)
            {
                getAttachedStageOwners() = nb::list();
                if (!owner.is_none())
                {
                    getAttachedStageOwners().append(owner);
                }
            }
            else if (result == InitializeResult::eFailedDirty && !owner.is_none())
            {
                getAttachedStageOwners().append(owner);
            }
            return result == InitializeResult::eOk;
        },
        nb::arg("ovstage"), nb::arg("usd_identifier"), nb::arg("owner") = nb::none(),
        R"doc(Attach a USD stage to all active physics simulations.

If a backend fails, backends that already attached are closed. Exceptions raised by backend callbacks are reported as
a False result.

Args:
    ovstage: Address of the caller-owned OVStage instance, or 0.
    usd_identifier: Numeric USD stage-cache identifier such as ``"123"``, or an empty string.
    owner: Python object that keeps ``ovstage`` alive, or None. The module keeps a reference to it when the call
        succeeds, or when cleanup after a failure cannot confirm that the stage detached; a failure whose cleanup
        detached cleanly keeps no reference. Kept references are released when a later ``initialize`` succeeds or
        ``close`` returns True, so owners from earlier dirty failures can stay alive until then.

Returns:
    True if every active backend attached the stage; otherwise False, also when no backend is active.)doc");
    module.def(
        "close",
        []()
        {
            const bool closed = isaacsim::physics::manager::close();
            if (closed)
            {
                getAttachedStageOwners() = nb::list();
            }
            return closed;
        },
        R"doc(Detach the current stage from all active physics simulations.

Backends without a close callback are skipped. Exceptions raised by a backend close callback propagate and skip later
backends.

Returns:
    True if every backend that took part closed and detached its stage, in which case the module releases the stage
    owners passed to ``initialize``. False if a backend reported a detach failure; call again to retry.)doc");
    module.def("get_attached_stage", &getAttachedStage, R"doc(Return the identifier of the attached USD stage.

Exceptions raised by the backend query propagate.

Returns:
    The stage-cache identifier reported by an active backend that exposes the query, or 0 if none does. When several
    do, which one answers is unspecified. 0 can also mean a stage without a stage-cache identifier is attached.)doc");
    module.def("simulate_asynchronously", &simulateAsynchronously, nb::arg("elapsed_time"), nb::arg("current_time"),
               R"doc(Start an asynchronous simulation step on every active simulation.

Call ``fetch_results`` to complete the step. Exceptions raised by a backend propagate and skip later backends.

Args:
    elapsed_time: Step duration in seconds.
    current_time: Current simulation time in seconds.)doc");
    module.def("simulate", &simulate, nb::arg("elapsed_time"), nb::arg("current_time"),
               R"doc(Run one synchronous simulation step on every active simulation.

The step is complete when the call returns; do not call ``fetch_results`` for it. Exceptions raised by a backend
propagate and skip later backends.

Args:
    elapsed_time: Step duration in seconds.
    current_time: Current simulation time in seconds.)doc");
    module.def("fetch_results", &fetchResults, R"doc(Wait for the pending asynchronous step and fetch its results.

Blocks until every active simulation finishes. Exceptions raised by a backend propagate and skip later backends.)doc");
    module.def("check_results", &checkResults, R"doc(Return whether pending asynchronous simulation results are ready.

Only active simulations are queried; those that do not expose the query are not considered. Exceptions raised by a
backend propagate and skip later backends.

Returns:
    True if every simulation that answers reports ready; False if any reports not ready.)doc");
    module.def("publish_transforms_to_stage", &publishTransformsToStage,
               R"doc(Publish the latest simulated transforms to the stages attached to active simulations.

Exceptions raised by a backend propagate and skip later backends.

Returns:
    True if at least one active backend took part and every active backend published; False if no backend took
    part, a backend does not support publication, or a backend reported failure.)doc");
    module.def("flush_changes", &flushChanges, R"doc(Ask every active simulation to process buffered USD changes.

A backend may ignore the request. Exceptions raised by a backend propagate and skip later backends.)doc");
    module.def("pause_change_tracking", &pauseChangeTracking, nb::arg("pause"),
               R"doc(Pause or resume USD change tracking for all active simulations.

Exceptions raised by a backend propagate and skip later backends.

Args:
    pause: True to pause change tracking; False to resume it.)doc");
    module.def("is_change_tracking_paused", &isChangeTrackingPaused, nb::arg("simulation_id"),
               R"doc(Return whether USD change tracking is paused for a simulation.

The simulation may be queried while inactive but must stay registered. Exceptions raised by the backend query
propagate.

Args:
    simulation_id: Simulation to query.

Returns:
    True if tracking is paused; False if it is active, the simulation is unknown, or the query is not exposed.)doc");
    module.def(
        "subscribe_physics_contact_report_events",
        [](OnContactReportEventFunction onEvent)
        {
            const SubscriptionId id = subscribePhysicsContactReportEvents(std::move(onEvent));
            return PythonSubscription(
                id, [](SubscriptionId subscriptionId) { unsubscribePhysicsContactReportEvents(subscriptionId); });
        },
        nb::arg("on_event"), R"doc(Subscribe to contact-report events from registered simulations.

The subscription goes to every registered simulation that supports contact reports, active or not. Exceptions raised by
a backend subscription callback propagate; a backend that accepted the subscription before the exception may keep it
live without a returned handle.

Args:
    on_event: Called with each contact report.

Returns:
    Subscription handle that unsubscribes when destroyed or when ``unsubscribe`` is called. Its ``valid`` is False if
    no backend accepted the subscription.)doc");
    module.def("get_simulation_time_steps_per_second", &getSimulationTimeStepsPerSecond, nb::arg("simulation_id"),
               nb::arg("stage_id"), nb::arg("scene_path"),
               R"doc(Return the steps per second the simulation backend reports for a physics scene.

Backends may ignore ``stage_id`` and ``scene_path`` and report a fixed rate. The simulation may be queried while
inactive but must stay registered. Exceptions raised by the backend query propagate.

Args:
    simulation_id: Simulation to query.
    stage_id: USD stage-cache identifier of the stage containing the scene.
    scene_path: Encoded USD path of the physics scene, or 0 for the first available scene.

Returns:
    Simulation steps per second, or 0 if the simulation is unknown or does not expose the query.)doc");
    module.def("get_simulation_timestamp", &getSimulationTimestamp, nb::arg("simulation_id"),
               R"doc(Return the step timestamp of a simulation.

The timestamp increases with each step; a backend may reset it when a stage is attached or initialized.

The simulation may be queried while inactive but must stay registered. Exceptions raised by the backend query
propagate.

Args:
    simulation_id: Simulation to query.

Returns:
    The timestamp, or 0 if the simulation is unknown or does not expose the query.)doc");
    module.def("get_simulation_step_count", &getSimulationStepCount, nb::arg("simulation_id"),
               R"doc(Return the physics step count reported by a simulation.

The count resets when a new simulation starts. A backend may count a step when it starts, before asynchronous work
completes. The simulation may be queried while inactive but must stay registered. Exceptions raised by the backend query
propagate.

Args:
    simulation_id: Simulation to query.

Returns:
    The step count, or 0 if the simulation is unknown or does not expose the query.)doc");
    module.def(
        "subscribe_physics_on_step_events",
        [](bool preStep, int order, OnPhysicsStepEventFunction onUpdate)
        {
            const SubscriptionId id = subscribePhysicsOnStepEvents(preStep, order, std::move(onUpdate));
            return PythonSubscription(
                id, [](SubscriptionId subscriptionId) { unsubscribePhysicsOnStepEvents(subscriptionId); });
        },
        nb::arg("pre_step"), nb::arg("order"), nb::arg("on_update"),
        R"doc(Subscribe to ordered callbacks before or after each physics step.

The subscription goes to every registered simulation that supports step events, active or not. Do not subscribe or
unsubscribe step events from within ``on_update``. Exceptions raised by a backend subscription callback propagate; a
backend that accepted the subscription before the exception may keep it live without a returned handle.

Args:
    pre_step: True to call ``on_update`` before each step; False to call it after each step.
    order: Lower values run earlier.
    on_update: Called for each matching step event.

Returns:
    Subscription handle that unsubscribes when destroyed or when ``unsubscribe`` is called. Its ``valid`` is False if
    no backend accepted the subscription.)doc");
    module.def(
        "is_capable_of_simulating",
        [](SimulationId simulationId, const std::vector<std::string>& schemaNames)
        {
            std::vector<const char*> schemaNamePointers;
            schemaNamePointers.reserve(schemaNames.size());
            for (const auto& name : schemaNames)
            {
                schemaNamePointers.push_back(name.c_str());
            }
            // Value-initialize so entries a backend leaves unwritten read as unsupported.
            auto isCapableOutput = std::make_unique<bool[]>(schemaNames.size());
            const bool success = isCapableOfSimulating(
                simulationId, schemaNamePointers.data(), schemaNamePointers.size(), isCapableOutput.get());
            if (!success)
            {
                return std::make_pair(false, std::vector<bool>{});
            }
            return std::make_pair(
                true, std::vector<bool>(isCapableOutput.get(), isCapableOutput.get() + schemaNames.size()));
        },
        nb::arg("simulation_id"), nb::arg("schema_names"),
        R"doc(Return whether a simulation supports each requested USD schema.

The simulation may be queried while inactive but must stay registered. Exceptions raised by a C++ backend query
propagate. If a Python backend's callback raises or returns a malformed value, the error is reported as unraisable
and the result is ``(False, [])``. Names a successful backend does not report on are returned as unsupported.

Args:
    simulation_id: Simulation to query.
    schema_names: USD schema type or applied-schema API names.

Returns:
    ``(success, capable)``. ``success`` is True if the backend completed the query; ``capable`` then holds one bool
    per name, and is empty otherwise.)doc");
}
