# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Register Newton simulation callbacks with the physics registration API."""

from __future__ import annotations

import functools
import threading

from isaacsim.common.logging import Logger
from isaacsim.physics.registration import (
    SimulationBackend,
    SimulationId,
    get_simulation_ids,
    get_simulation_name,
    k_invalid_simulation_id,
    register_simulation,
    unregister_simulation,
)

from .execution import NewtonExecution
from .newton_config import NewtonConfig
from .newton_stage import NewtonStage
from .simulation_functions import NewtonSimulationFunctions
from .tensors.entity_factories import DEFAULT_SIMULATION_NAME

_log = Logger("isaacsim.physics_engines.newton.impl")


# Newton simulations holding the population of each name, keyed as the stage library matches names (ASCII letters
# case-insensitively); the last one to unregister removes it. Guarded by _population_lock.
_population_holders: dict[str, int] = {}
_population_lock = threading.Lock()


def _population_key(simulation_name: str) -> str:
    """Return the key the stage library registers a population name under.

    Args:
        simulation_name: Registration name.

    Returns:
        The name with ASCII letters in lowercase.

    """
    return "".join(character.lower() if character.isascii() else character for character in simulation_name)


def _register_population(simulation_name: str) -> bool:
    """Register the OVStage population of the data ovnewton reads under a simulation's name.

    Stages imported while it is registered hold the data from the start; a simulation that runs this engine on a
    stage imported earlier populates it before initialization. Simulations that share a name share the registration.

    Args:
        simulation_name: Name the simulation is registered under, which a physics participant selects it by.

    Returns:
        True if this simulation holds the registration; False if ovnewton is unavailable.

    """
    try:
        from isaacsim.physics_engines.runtime import setup

        setup()
        import ovnewton
    except (ImportError, RuntimeError) as error:
        # Without ovnewton the engine cannot build a model either; NewtonStage reports that when it attaches.
        _log.warning(f"Newton population is unavailable: {error}")
        return False
    from isaacsim.usd.ovstage import register_population

    key = _population_key(simulation_name)
    with _population_lock:
        if not _population_holders.get(key):
            register_population(simulation_name, ovnewton.population_desc())
        _population_holders[key] = _population_holders.get(key, 0) + 1
    return True


def _unregister_population(simulation_name: str) -> None:
    """Release one simulation's hold on the population of its name, removing it with the last holder.

    Args:
        simulation_name: Name the population was registered under.

    """
    from isaacsim.usd.ovstage import unregister_population

    key = _population_key(simulation_name)
    with _population_lock:
        _population_holders[key] -= 1
        if not _population_holders[key]:
            del _population_holders[key]
            unregister_population(simulation_name)


class NewtonSimulationRegistry:
    """Manage a Newton stage and its registered simulation callbacks.

    Args:
        config: Newton backend configuration. Defaults are used when omitted.
        simulation_name: Name used to register the simulation.

    """

    def __init__(self, config: NewtonConfig | None = None, simulation_name: str | None = None) -> None:
        self.stage = NewtonStage(config)
        # Naming a simulation is what lets several coexist: entity factories resolve their stage by an exact
        # name match, so distinct names keep them apart. The default is the name the tensor factories are
        # registered under at import, so the two agree without relying on a case-insensitive match.
        self.simulation_name = simulation_name or DEFAULT_SIMULATION_NAME
        # Set when this registry registered the tensor factories itself. Teardown keys on it rather than on
        # the name, so a simulation never removes registrations another owner made.
        self.owns_tensor_factories = False
        self.sim_fns = NewtonSimulationFunctions(self.stage)
        self.simulation: SimulationBackend | None = None
        self.simulation_id: SimulationId | None = None
        # Set when this registry holds the population of its simulation name; teardown releases it.
        self.owns_population = False

    def register(self) -> SimulationId:
        """Register the Newton simulation callbacks.

        Returns:
            The assigned simulation identifier.

        Raises:
            RuntimeError: If the registration API rejects the simulation.

        """
        self.simulation = SimulationBackend()
        # Bind the stage, not the registry: the native SimulationBackend keeps the factory, and a
        # reference back to this registry would form a cycle the garbage collector cannot see.
        self.simulation.execution_factory = functools.partial(NewtonExecution, self.stage)

        # SimulationFunctions
        s = self.simulation.simulation_functions
        s.initialize = self.sim_fns.initialize
        s.close = self.sim_fns.close
        s.get_attached_stage = self.sim_fns.get_attached_stage
        s.has_attached_stage = self.sim_fns.has_attached_stage
        s.simulate_asynchronously = self.sim_fns.simulate_asynchronously
        s.simulate = self.sim_fns.simulate
        s.fetch_results = self.sim_fns.fetch_results
        s.check_results = self.sim_fns.check_results
        s.flush_changes = self.sim_fns.flush_changes
        s.pause_change_tracking = self.sim_fns.pause_change_tracking
        s.is_change_tracking_paused = self.sim_fns.is_change_tracking_paused
        s.subscribe_physics_contact_report_events = self.sim_fns.subscribe_physics_contact_report_events
        s.unsubscribe_physics_contact_report_events = self.sim_fns.unsubscribe_physics_contact_report_events
        s.get_simulation_time_steps_per_second = self.sim_fns.get_simulation_time_steps_per_second
        s.get_simulation_timestamp = self.sim_fns.get_simulation_timestamp
        s.get_simulation_step_count = self.sim_fns.get_simulation_step_count
        s.subscribe_physics_on_step_events = self.sim_fns.subscribe_physics_on_step_events
        s.unsubscribe_physics_on_step_events = self.sim_fns.unsubscribe_physics_on_step_events
        s.is_capable_of_simulating = self.sim_fns.is_capable_of_simulating

        sim_id = register_simulation(self.simulation, self.simulation_name)

        if sim_id == k_invalid_simulation_id:
            raise RuntimeError("Newton: register_simulation returned k_invalid_simulation_id")
        try:
            self.owns_population = _register_population(self.simulation_name)
        except BaseException:
            unregister_simulation(sim_id)
            raise

        self.simulation_id = sim_id
        self.sim_fns.simulation_id = sim_id
        # Tell the stage its own SimulationId so `simulate_asynchronously` can
        # populate `PhysicsStepContext.simulation_id` when invoking
        # pre/post step subscribers — the only way a consumer
        # subscribed across multiple engines can tell whose callback
        # is firing.
        try:
            self.stage._simulation_id = int(sim_id)
        except (TypeError, AttributeError):  # pragma: no cover - defensive
            self.stage._simulation_id = 0
        _log.info(f"Registered Newton backend (id={sim_id})")
        return sim_id

    def unregister(self) -> None:
        """Detach any directly attached stage and unregister the simulation if it is registered.

        Raises:
            Exception: If detaching the stage or removing tensor factories fails. The simulation and its tensor
                factories stay registered so the call can be retried.

        """
        if self.simulation_id is None:
            return
        # The physics manager cannot close an engine that is no longer registered, so release the caller's stage
        # now. A participant releases its stage through its own close().
        if not self.stage.participant_owned:
            self.sim_fns.close()
        # Unregistration callbacks may immediately register a replacement under this name. Release our
        # factories first so the replacement can own its factories and retain them after this call returns.
        if self.owns_tensor_factories:
            from .tensors import unregister_from_umbrella

            unregister_from_umbrella(self.simulation_name)
            self.owns_tensor_factories = False
        if self.owns_population:
            _unregister_population(self.simulation_name)
            self.owns_population = False
        unregister_simulation(self.simulation_id)
        _log.info(f"Unregistered Newton backend (id={self.simulation_id})")
        self.simulation_id = None
        self.simulation = None


# Module-level convenience handles -------------------------------------------

# Global registry keyed by the SimulationId's integer payload. The Newton entity
# factories look up the engine's stage by this int; callers that hold a
# `SimulationId` object can pass either the object or `sim_id.id`
# interchangeably (see `_resolve_key`).
_active: dict[int, NewtonSimulationRegistry] = {}
# Serializes registration so a configured participant's name check and registration are not interleaved with
# another registration under the same name.
_registration_lock = threading.RLock()


def _resolve_key(simulation_id: SimulationId | int) -> int:
    """Convert a simulation identifier to its integer registry key.

    Args:
        simulation_id: Simulation identifier object or integer payload.

    Returns:
        Integer payload used as the active-registry key.

    """
    if hasattr(simulation_id, "id"):
        return int(simulation_id.id)
    return int(simulation_id)


def register(config: NewtonConfig | None = None, simulation_name: str | None = None) -> SimulationId:
    """Create and register a Newton simulation.

    Args:
        config: Newton backend configuration.
        simulation_name: Name to register the simulation and its tensor factories under. Pass a distinct name
            per simulation to run several at once; omit it for a single simulation under the default name.

    Returns:
        The assigned simulation identifier. Pass it to :func:`unregister`.

    Raises:
        RuntimeError: If the physics registration API rejects the simulation.

    """
    with _registration_lock:
        reg = NewtonSimulationRegistry(config, simulation_name)
        sim_id = reg.register()
        _active[_resolve_key(sim_id)] = reg
        try:
            from .tensors import register_with_umbrella

            reg.owns_tensor_factories = register_with_umbrella(reg.simulation_name)
        except BaseException:
            reg.unregister()
            _active.pop(_resolve_key(sim_id), None)
            raise
        return sim_id


def unregister(simulation_id: SimulationId | int) -> None:
    """Unregister a Newton simulation.

    Args:
        simulation_id: Registered simulation identifier or its integer payload.

    Raises:
        Exception: If detaching a directly attached stage or removing tensor factories fails. The simulation and
            its tensor factories stay registered so the call can be retried.

    """
    key = _resolve_key(simulation_id)
    reg = _active.get(key)
    if reg is None:
        return
    reg.unregister()
    _active.pop(key, None)


def get_registry(simulation_id: SimulationId | int) -> NewtonSimulationRegistry | None:
    """Look up an active Newton registry by simulation identifier.

    Args:
        simulation_id: Registered simulation identifier or its integer payload.

    Returns:
        Active registry for the identifier, or None when the simulation is not registered.

    """
    return _active.get(_resolve_key(simulation_id))


class _OwnedNewtonExecution(NewtonExecution):
    """Keep a configured participant's registration until execution cleanup succeeds."""

    def __init__(self, registry: NewtonSimulationRegistry) -> None:
        self._owned_simulation_id: SimulationId | None = None
        super().__init__(registry.stage)
        self._owned_simulation_id = registry.simulation_id

    def __del__(self) -> None:
        # A participant releases the registration through close(), or through its destructor if it never
        # attached. This covers callers of NewtonConfig.create_execution() that drop the execution unclosed.
        try:
            self.close()
        except Exception as error:
            _log.error(f"Failed to close configured Newton execution: {error}")

    def simulation_id(self) -> int | None:
        """Report the simulation this execution registered and steps.

        A physics participant binds the engine writes of its run to this simulation when it attaches, so they reach
        it whichever engine the process selects meanwhile.

        Returns:
            The simulation identifier, or None once the registration was released.

        """
        return int(self._owned_simulation_id.id) if self._owned_simulation_id is not None else None

    def close(self) -> None:
        """Release execution resources before removing this participant's registration.

        A failed close retains the registration so the caller can retry cleanup.
        """
        super().close()
        if self._owned_simulation_id is not None:
            unregister(self._owned_simulation_id)
            self._owned_simulation_id = None


def _create_owned_execution(config: NewtonConfig) -> NewtonExecution:
    """Register a private Newton stage and transfer its registration to one execution.

    Args:
        config: Newton configuration used to register the private stage.

    Returns:
        Execution that owns the new registration and removes it when closed.

    Raises:
        RuntimeError: A simulation named ``newton`` (case-insensitive) is already registered, or the physics
            registration API rejects the simulation.

    """
    # Registry callbacks can release the GIL between checking a name and completing registration.
    with _registration_lock:
        for simulation_id in get_simulation_ids():
            if get_simulation_name(simulation_id).casefold() == DEFAULT_SIMULATION_NAME.casefold():
                raise RuntimeError(
                    "Cannot create configured Newton participant: simulation name 'newton' is already registered. "
                    "Close the existing participant or unregister the explicitly registered simulation first."
                )
        simulation_id = register(config)
        try:
            return _OwnedNewtonExecution(_active[_resolve_key(simulation_id)])
        except BaseException:
            unregister(simulation_id)
            raise
