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
#include "isaacsim/physics/manager/PhysicsEvent.hpp"
#include "isaacsim/physics/manager/PhysicsManager.hpp"

// Completes EntityView for the create_entity return-value caster.
#include <isaacsim/physics/manager/EntityView.hpp> // IWYU pragma: keep
#include <nanobind/stl/optional.h>

#include <cstdint>
#include <memory>
#include <utility>

namespace nb = nanobind;
using namespace isaacsim::physics::manager;

NB_MODULE(_bindings, module)
{
    module.doc() = "Manage physics simulations, scene queries, and tensor views.";

    // Register the shared vocabulary before any manager signatures refer to it. This keeps generated annotations in
    // Python syntax and lets manager functions reuse the canonical registration-module types.
    nb::module_::import_("isaacsim.physics.registration.bindings._bindings");

    // PhysicsEvent.hpp
    nb::enum_<PhysicsEvent>(module, "PhysicsEvent", "Identify a physics manager lifecycle event.")
        .value("PHYSICS_PRE_STEP", PhysicsEvent::ePhysicsPreStep, "Before a simulation step begins.")
        .value("PHYSICS_POST_STEP", PhysicsEvent::ePhysicsPostStep, "After a simulation step completes.")
        .value("PHYSICS_SETUP", PhysicsEvent::ePhysicsSetup,
               "Reserved; never emitted. ``register_callback`` returns 0 for this event.")
        .value("PHYSICS_INITIALIZED", PhysicsEvent::ePhysicsInitialized, "After simulation initialization completes.")
        .value("PHYSICS_INVALIDATED", PhysicsEvent::ePhysicsInvalidated, "After simulation state is invalidated.");

    // PhysicsManager.hpp
    nb::class_<PhysicsManager>(module, "PhysicsManager", "Coordinate registered physics simulation backends.")
        .def_static("get_instance", &PhysicsManager::getInstance, nb::rv_policy::reference,
                    "Return the process-wide physics manager. The manager remains owned by the module.")
        .def("is_initialized", &PhysicsManager::isInitialized, "Return whether physics simulation is initialized.")
        .def("setup", &PhysicsManager::setup, nb::arg("delta_time") = 1.0f / 60.0f,
             R"doc(Set the physics time step and reset the simulated time and step count to zero.

Args:
    delta_time: Physics time step in seconds.)doc")
        .def(
            "initialize",
            [](PhysicsManager& self, uintptr_t ovstage, int64_t usdStageId)
            { return self.initialize(reinterpret_cast<void*>(ovstage), usdStageId); },
            nb::arg("ovstage"), nb::arg("usd_stage_id"),
            R"doc(Attach a stage to every active physics simulation.

On success, mark the manager initialized, reset the simulated time and step count to zero, and run the
``PHYSICS_INITIALIZED`` callbacks. If a backend fails, backends that already attached are closed. That cleanup can
fail, so keep the stage alive until ``invalidate`` returns True.

Args:
    ovstage: Address of the caller-owned OVStage instance, or 0.
    usd_stage_id: USD stage-cache identifier of the stage to attach.

Returns:
    True if every active backend attached the stage; False if no simulation is registered, none is active, or a
    backend failed.)doc")
        .def("invalidate", &PhysicsManager::invalidate,
             R"doc(Close all attached stages and mark the manager uninitialized.

On success, reset the simulated time and step count to zero and run the ``PHYSICS_INVALIDATED`` callbacks. Exceptions
from a backend close callback propagate.

Returns:
    True if every backend closed and detached its stage. False if a backend failed to detach; the manager then stays
    initialized, the stage must stay alive, and the call can be retried.)doc")
        .def("step", &PhysicsManager::step, nb::kw_only(), nb::arg("steps") = 1, nb::arg("callback") = nb::none(),
             R"doc(Run synchronous physics steps on every active simulation.

Each step advances the simulated time by the configured time step. Exceptions from a backend or from ``callback``
propagate; steps completed before the exception stay counted.

Args:
    steps: Number of steps to run. Zero or a negative value runs no step.
    callback: Called after each step as ``callback(completed_steps, steps)``, where ``completed_steps`` starts at 1.
        Return False to stop early.

Returns:
    Number of steps run.

Raises:
    RuntimeError: If the manager is not initialized.)doc")
        .def("publish_transforms_to_stage", &PhysicsManager::publishTransformsToStage,
             R"doc(Publish the latest simulated transforms to the stages attached to active backends.

Exceptions from a backend publication callback propagate.

Returns:
    True if at least one active backend took part and every active backend published; False if no backend took
    part, a backend does not support publication, or a backend reported failure.

Raises:
    RuntimeError: If the manager is not initialized.)doc")
        .def("get_simulated_time", &PhysicsManager::getSimulatedTime,
             "Return the simulated time in seconds since the last setup, or successful initialize or invalidate.")
        .def("get_simulated_physics_step_count", &PhysicsManager::getSimulatedPhysicsStepCount,
             "Return the physics-step count since the last setup, or successful initialize or invalidate.")
        .def(
            "register_callback",
            [](PhysicsManager& self, nb::callable callback, PhysicsEvent event, int order)
            {
                // The manager is a static object destroyed after interpreter exit, and backends may copy or drop
                // step callbacks without the GIL; one GilSafeCallable holder releases the callable safely in both.
                auto holder =
                    std::make_shared<isaacsim::physics::registration::details::GilSafeCallable>(std::move(callback));
                return self.registerCallback(
                    [holder](SimulationEventPayload payload)
                    {
                        nb::gil_scoped_acquire globalInterpreterLockGuard;
                        holder->function(std::move(payload));
                    },
                    event, order);
            },
            nb::arg("callback"), nb::arg("event"), nb::kw_only(), nb::arg("order") = 0,
            nb::sig("def register_callback(self, callback: collections.abc.Callable[[collections.abc.Mapping[str, "
                    "float | int]], None], event: PhysicsEvent, *, order: int = 0) -> int"),
            R"doc(Register a callback for a physics event.

For ``PHYSICS_PRE_STEP`` and ``PHYSICS_POST_STEP``, the payload holds ``elapsed_time`` (float, seconds since the
previous step), ``scene_path`` (int, encoded USD scene path), and ``simulation_id`` (int); the step subscription goes to
every registered simulation that supports step events, active or not. Exceptions raised by a backend subscription
callback propagate, and a backend that accepted the subscription before the exception may keep it live without a
returned identifier.

``PHYSICS_INITIALIZED`` and ``PHYSICS_INVALIDATED`` callbacks receive an empty dict after a successful ``initialize``
or ``invalidate``, and when a Physics participant attaches or releases its engine; exceptions they raise are logged,
not propagated. They may be registered and removed from any thread, also from inside such a callback. Do not register
or remove step callbacks from inside a step callback.

Args:
    callback: Called with the payload dict.
    event: Event to subscribe to.
    order: Lower values run earlier. Equal values run in registration order; for step events this holds for the
        shipped OvPhysX and Newton backends, and a custom backend decides the order of equal values.

Returns:
    Callback identifier, or 0 if the event is ``PHYSICS_SETUP`` or no backend accepted the step subscription.)doc")
        .def("deregister_callback", &PhysicsManager::deregisterCallback, nb::arg("uid"),
             R"doc(Remove the callback with the given identifier.

Lifecycle callbacks may be removed from any thread; step callbacks as ``register_callback`` describes. A
``PHYSICS_INITIALIZED`` or ``PHYSICS_INVALIDATED`` dispatch that took its callbacks before this call, on this thread or
another, may still call the callback after this returns.

Args:
    uid: Identifier returned by ``register_callback``.

Returns:
    True if the callback was removed; False if the identifier is unknown or the backend failed to unsubscribe.)doc")
        .def("deregister_all_callbacks", &PhysicsManager::deregisterAllCallbacks,
             R"doc(Remove every registered physics callback, step and lifecycle.

Lifecycle callbacks may be removed from any thread; step callbacks as ``register_callback`` describes. A lifecycle
dispatch that took its callbacks before this call may still call them after this returns.)doc")
        .def("get_registered_physics_engines", &PhysicsManager::getRegisteredPhysicsEngines,
             R"doc(Return the registered physics engines.

Returns:
    ``(name, is_active)`` pairs, with each name lowercased. Simulations with an empty name are omitted.)doc")
        .def("switch_physics_engine", &PhysicsManager::switchPhysicsEngine, nb::arg("engine"),
             nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Activate one registered physics engine and deactivate all others.

The switch is not atomic: it releases the interpreter lock, and other threads may change the registry or step
physics between the deactivations and the activation.

Args:
    engine: Engine name, matched case-insensitively.

Returns:
    True if a registered engine has the name; False otherwise, in which case no engine changes state.)doc")
        .def("create_entity", &PhysicsManager::createEntity,
             nb::sig("def create_entity(self, *, simulation_name: str, entity_type: str, "
                     "paths: str | collections.abc.Sequence[str], options: collections.abc.Mapping[str, "
                     "None | bool | int | float | str | collections.abc.Sequence[str] | collections.abc.Sequence[int]]"
                     " | None = None) -> EntityView | None"),
             nb::kw_only(), nb::arg("simulation_name"), nb::arg("entity_type"), nb::arg("paths"),
             nb::arg("options") = nb::none(),
             R"doc(Create an entity view with a registered entity factory.

Exceptions raised by the factory propagate.

Args:
    simulation_name: Simulation name the factory is registered under, matched exactly (case-sensitively).
    entity_type: Entity type to create.
    paths: Prim-path pattern or list of prim-path patterns to include.
    options: Engine-defined construction options, or None for the engine's defaults.

Returns:
    The entity view, or None if the factory returns none.

Raises:
    IndexError: If no factory is registered for ``simulation_name`` and ``entity_type``.
    RuntimeError: If the factory returns a view that is not an ``EntityView``.)doc")
        .def("resolve_entity_types", &PhysicsManager::resolveEntityTypes, nb::kw_only(), nb::arg("simulation_name"),
             nb::arg("paths"),
             R"doc(Return the entity types able to wrap a set of prim paths.

Exceptions raised by the resolver propagate.

Args:
    simulation_name: Simulation name the entity-type resolver is registered under, matched exactly (case-sensitively).
    paths: Prim-path pattern or list of prim-path patterns to classify, as one selection.

Returns:
    Entity types, such as ``"articulation"`` or ``"rigid-body"``, whose view can wrap all the paths; an empty list
    if none can.

Raises:
    IndexError: If no entity-type resolver is registered for ``simulation_name``.
    TypeError: If a Python resolver returns a value that is not a list of str.)doc");

    bindPythonSubscription(module);
    details::bindPhysicsSceneQuery(module);
    details::bindPhysicsSimulation(module);
    details::bindPhysicsParticipant(module);
    details::bindTensorViews(module);
}
