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

"""Exercise configured Newton participants and their owned registration lifecycle."""

from __future__ import annotations

import gc
import importlib
import pickle
import threading
import time
import weakref
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from copy import copy, deepcopy
from dataclasses import asdict, dataclass, field, replace

import isaacsim.physics.registration as physics_registration
import isaacsim.simulation as runtime
import pytest
from isaacsim.common.exceptions import StatusError
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.physics_engines.newton import (
    NewtonConfig,
    get_registry,
    register,
    unregister,
)
from isaacsim.physics_engines.newton.impl.execution import NewtonExecution
from isaacsim.physics_engines.newton.impl.tensors import entity_factories
from isaacsim.physics_engines.runtime import setup
from isaacsim.usd.ovstage import get_stage_pointer
from isaacsim_test import SIMULATION_STAGE_HEADER

registration = importlib.import_module("isaacsim.physics_engines.newton.impl.register_simulation")

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Sphere "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
) {
    double radius = 0.1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


def _config(engine: str = "newton") -> PhysicsConfig:
    config = PhysicsConfig()
    config.engine = engine
    config.rate = RationalRate(60)
    config.engine_config = NewtonConfig(device="cpu", use_cuda_graph=False, num_substeps=2)
    return config


def _simulation_names() -> list[str]:
    return [physics_registration.get_simulation_name(sim_id) for sim_id in physics_registration.get_simulation_ids()]


@pytest.fixture(autouse=True)
def restore_registrations():
    previous = set(registration._active)
    yield
    for key in set(registration._active) - previous:
        unregister(key)


def test_configured_participant_runs_sequential_cpu_simulations() -> None:
    """Register from each config, share tensor state, simulate, and restore the registry on close."""
    from isaacsim.physics.manager import create_entity

    baseline = _simulation_names()
    for index in range(2):
        config = _config("NeWtOn")
        context = make_usd_context(Backend.OVSTAGE)
        try:
            context.create_from_string(_SCENE)
            participant = make_physics(config)
            assert _simulation_names().count("newton") == 1
            owned = next(reg for reg in registration._active.values() if reg.simulation_name == "newton")
            assert owned.stage.config is config.engine_config
            # The first step JIT-compiles Newton's CPU kernels, which can exceed the default activation timeout.
            with (
                closing(make_local_context(context.stage_id, Backend.OVSTAGE)) as reader,
                runtime.make_simulation(
                    context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
                ) as simulation,
            ):
                simulation.create()
                simulation.attach_participant("physics", participant, position=1)
                try:
                    simulation.step(500_000_000)
                    view = create_entity("newton", "rigid-body", ["/Body"], device="cpu")
                    assert list(view.paths) == ["/Body"]
                    assert owned.stage.initialized and owned.stage.step_count > 0
                    pose = reader.read("/Body", "omni:fabric:worldMatrix", time=simulation.current_time)
                    published = pose.numpy().reshape(4, 4)
                    assert published[3, 2] < 1.9
                    assert published[3, 2] == pytest.approx(owned.stage.get_body_position("/Body")[2], abs=1.0e-5)
                finally:
                    simulation.stop()
            assert not owned.stage.participant_owned
            assert not owned.stage.has_attached_stage()
        finally:
            context.close()
        assert _simulation_names() == baseline, f"Sequential invocation {index} retained a registration"


def test_configured_physics_publishes_every_fourth_activation() -> None:
    """Compare Newton's current pose to the shared stage between 30 Hz outputs."""
    config = _config()
    config.rate = RationalRate(120)
    config.hierarchy_computation_model = "cpu"
    context = make_usd_context(Backend.OVSTAGE)
    try:
        context.create_from_string(_SCENE)
        with closing(make_physics(config)) as participant:
            owned = next(reg for reg in registration._active.values() if reg.simulation_name == "newton")
            with (
                closing(make_local_context(context.stage_id, Backend.OVSTAGE)) as reader,
                runtime.make_simulation(
                    context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
                ) as simulation,
            ):
                simulation.create()
                simulation.attach_participant("physics", participant, position=1, output_rate=RationalRate(30))

                def published_height() -> float:
                    pose = reader.read("/Body", "omni:fabric:worldMatrix", time=simulation.current_time)
                    return pose.numpy().reshape(4, 4)[3, 2]

                simulation.step_to(1)
                initial = published_height()
                simulation.step_to(26_000_000)
                assert owned.stage.step_count == 3
                assert owned.stage.get_body_position("/Body")[2] < initial
                assert published_height() == initial
                simulation.step_to(34_000_000)
                assert owned.stage.step_count == 4
                assert published_height() == pytest.approx(owned.stage.get_body_position("/Body")[2], abs=1.0e-5)
                simulation.stop()
    finally:
        context.close()


def test_publication_after_a_removed_body_counts_as_structure(monkeypatch: pytest.MonkeyPatch) -> None:
    """Record a publication that writes a body again after a view removed it as a structure break of the stage.

    Args:
        monkeypatch: Records the ordinal of each Newton publication.
    """
    outputs: list[int] = []
    execute = NewtonExecution.execute

    def recording_execute(
        self: NewtonExecution, time_ns: int, elapsed_ns: int, input_ordinal: int, output_ordinal: int | None
    ) -> bool:
        if output_ordinal is not None:
            outputs.append(output_ordinal)
        return execute(self, time_ns, elapsed_ns, input_ordinal, output_ordinal)

    monkeypatch.setattr(NewtonExecution, "execute", recording_execute)
    context = make_usd_context(Backend.OVSTAGE)
    try:
        context.create_from_string(_SCENE)
        with closing(make_physics(_config())) as participant:
            with runtime.make_simulation(
                context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation:
                simulation.create()
                simulation.attach_participant("editor", position=1)
                simulation.attach_participant("physics", participant, position=2)
                editor = simulation.bind_view(runtime.SimulationViewContext("editor", rate=RationalRate(60)))
                simulation.play()
                try:
                    for _ in range(3):
                        assert editor.step()
                    # The body leaves the stage but stays in Newton, whose next publication writes its pose again.
                    editor.remove_prim("/Body")
                    assert editor.step()
                    # Physics waits for this activation, so its newest output is the one that followed the removal.
                    output = outputs[-1]
                    record = editor.read("/_IsaacSimStageInputs", "_isaacsim:stageInputWatermarks").numpy().reshape(-1)
                    # The publication gave the removed body its pose again.
                    editor.read("/Body", "omni:xform")
                finally:
                    simulation.stop()
    finally:
        context.close()
    assert record.tolist()[:1] == [1]
    # The publication reports existing values, which raise only the pose break, but the removal in its input window
    # makes it a structure break at the same ordinal. Change-range reads miss none of its writes.
    assert record[1] >= output
    assert record[2] < output
    assert record[3] == output
    assert record[4] == output


@pytest.mark.parametrize("configured", [False, True])
@pytest.mark.parametrize("hierarchy_model", ["auto", "cpu", "gpu"])
def test_shared_hierarchy_config_reaches_loaded_and_configured_newton(
    configured: bool, hierarchy_model: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Copy hierarchy selection into each Newton execution before initialization.

    Args:
        configured: Whether the participant owns its Newton registration.
        hierarchy_model: Requested hierarchy evaluation model.
        monkeypatch: Fixture for recording configuration before the solver initializes.
    """
    recorded = []

    def initialize(
        self: NewtonExecution, stage_pointer: int, stage_id: int, input_ordinal: int, output_ordinal: int
    ) -> None:
        recorded.append(self._hierarchy_computation_model)

    monkeypatch.setattr(NewtonExecution, "initialize", initialize)
    monkeypatch.setattr(NewtonExecution, "execute", lambda *args: False)
    baseline = _simulation_names()
    config = _config()
    config.hierarchy_computation_model = hierarchy_model
    simulation_id = None
    if not configured:
        config.engine_config = None
        simulation_id = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    context = make_usd_context(Backend.OVSTAGE)
    try:
        context.create_from_string(_SCENE)
        with closing(make_physics(config)) as participant:
            # The shared participant snapshots the requested model, independently of later caller edits.
            config.hierarchy_computation_model = "gpu" if hierarchy_model == "cpu" else "cpu"
            with runtime.make_simulation(context.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", participant, position=1)
                simulation.step_to(1)
                simulation.stop()
        assert recorded == [hierarchy_model]
    finally:
        if simulation_id is not None:
            unregister(simulation_id)
        context.close()
    assert _simulation_names() == baseline


@pytest.mark.parametrize("configured", [False, True])
@pytest.mark.parametrize("enabled", [True, False])
def test_shared_publication_config_reaches_loaded_and_configured_newton(
    configured: bool, enabled: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Copy the transform publication choice into each Newton execution before initialization.

    Args:
        configured: Whether the participant owns its Newton registration.
        enabled: Requested transform publication.
        monkeypatch: Fixture for recording configuration before the solver initializes.
    """
    recorded = []

    def initialize(
        self: NewtonExecution, stage_pointer: int, stage_id: int, input_ordinal: int, output_ordinal: int
    ) -> None:
        recorded.append(self._publish_transforms)

    monkeypatch.setattr(NewtonExecution, "initialize", initialize)
    monkeypatch.setattr(NewtonExecution, "execute", lambda *args: False)
    baseline = _simulation_names()
    config = _config()
    config.publish_transforms = enabled
    simulation_id = None
    if not configured:
        config.engine_config = None
        simulation_id = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    context = make_usd_context(Backend.OVSTAGE)
    try:
        context.create_from_string(_SCENE)
        with closing(make_physics(config)) as participant:
            config.publish_transforms = not enabled
            with runtime.make_simulation(context.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", participant, position=1)
                simulation.step_to(1)
                simulation.stop()
        assert recorded == [enabled]
    finally:
        if simulation_id is not None:
            unregister(simulation_id)
        context.close()
    assert _simulation_names() == baseline


@pytest.mark.parametrize("enabled", [True, False], ids=["published", "unpublished"])
def test_physics_steps_trigger_reactive_participants_with_or_without_publication(enabled: bool) -> None:
    """Trigger a reactive participant after every physics step, also when no transform reaches the stage.

    Args:
        enabled: Requested transform publication.
    """
    config = _config()
    config.publish_transforms = enabled
    context = make_usd_context(Backend.OVSTAGE)
    observed: list[int] = []
    try:
        context.create_from_string(_SCENE)
        with closing(make_physics(config)) as participant:
            owned = next(reg for reg in registration._active.values() if reg.simulation_name == "newton")
            # The first step JIT-compiles Newton's CPU kernels, which can exceed the default activation timeout.
            with (
                closing(make_local_context(context.stage_id, Backend.OVSTAGE)) as reader,
                runtime.make_simulation(
                    context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
                ) as simulation,
            ):
                simulation.create()
                simulation.attach_participant("physics", participant, position=1)
                simulation.attach_participant("observer", reactive=True, position=2, trigger_producers=["physics"])
                view = simulation.bind_view(runtime.SimulationViewContext("observer"))

                def observe() -> None:
                    while view.step():
                        observed.append(view.current_time)

                worker = threading.Thread(target=observe)
                worker.start()
                try:
                    simulation.step(100_000_000)
                    pose = reader.read("/Body", "omni:fabric:worldMatrix", time=simulation.current_time)
                    published = pose.numpy().reshape(4, 4)
                    assert owned.stage.step_count == 6
                    assert owned.stage.get_body_position("/Body")[2] < 1.99
                finally:
                    simulation.stop()
                    worker.join()
            assert (published[3, 2] < 1.99) == enabled
    finally:
        context.close()
    # The time-zero bootstrap, then one trigger per integrating step at 60 Hz.
    assert observed == [round(step * 1_000_000_000 / 60) for step in range(7)]


def test_configured_participant_retains_config_after_callers_release_it() -> None:
    """The owned registration keeps the caller's config alive until the participant is released."""
    config = _config()
    expected = config.engine_config
    retained = weakref.ref(expected)
    participant = make_physics(config)
    del expected, config
    gc.collect()
    assert retained() is not None
    owned = next(reg for reg in registration._active.values() if reg.simulation_name == "newton")
    assert owned.stage.config is retained()
    assert owned.stage.config.num_substeps == 2
    del participant, owned
    gc.collect()
    assert retained() is None
    assert "newton" not in _simulation_names()


def test_native_config_preserves_dataclass_copy_operations() -> None:
    """NewtonConfig keeps dataclass conversions and copy semantics while acting as a native EngineConfig."""
    config = NewtonConfig(device="cpu", num_substeps=3)
    assert isinstance(config, physics_registration.EngineConfig)
    assert asdict(config)["num_substeps"] == 3
    replaced = replace(config, device="cuda:0")
    assert replaced.device == "cuda:0" and replaced.num_substeps == 3
    shallow = copy(config)
    assert shallow == config and shallow is not config
    assert shallow.solver is config.solver
    deep = deepcopy(config)
    assert deep == config and deep is not config
    assert deep.solver is not config.solver
    assert deep.collision is not config.collision
    execution = deep.create_execution("newton")
    execution.close()


@dataclass
class _RequiredFieldConfig(NewtonConfig):
    """Configuration subclass whose extra field has no default."""

    label: str = field(kw_only=True)


@pytest.mark.parametrize("protocol", range(pickle.HIGHEST_PROTOCOL + 1))
def test_native_config_round_trips_through_pickle(protocol: int) -> None:
    """Pickling restores fields, nested settings, and the native engine-configuration interface."""
    config = NewtonConfig(device="cpu", num_substeps=3)
    config.solver.iterations = 7
    restored = pickle.loads(pickle.dumps(config, protocol=protocol))
    assert type(restored) is NewtonConfig
    assert restored == config and restored is not config
    assert restored.solver is not config.solver
    execution = restored.create_execution("newton")
    try:
        physics_config = PhysicsConfig()
        physics_config.engine_config = restored
        assert physics_config.engine_config is restored
    finally:
        execution.close()


@pytest.mark.parametrize(
    "duplicate",
    [copy, deepcopy, lambda config: pickle.loads(pickle.dumps(config))],
    ids=["copy", "deepcopy", "pickle"],
)
def test_config_subclass_with_required_field_can_be_duplicated(
    duplicate: Callable[[NewtonConfig], NewtonConfig],
) -> None:
    """Duplicating a subclass keeps its type and fields without calling its constructor."""
    config = _RequiredFieldConfig(label="arm", num_substeps=2)
    duplicated = duplicate(config)
    assert type(duplicated) is _RequiredFieldConfig
    assert duplicated == config and duplicated is not config
    execution = duplicated.create_execution("newton")
    try:
        physics_config = PhysicsConfig()
        physics_config.engine_config = duplicated
        assert physics_config.engine_config is duplicated
    finally:
        execution.close()


@pytest.mark.parametrize("through_participant", [False, True])
def test_dropping_uninitialized_configured_execution_removes_registration(
    through_participant: bool,
) -> None:
    """Dropping an unattached participant or unclosed execution removes its registration."""
    baseline = _simulation_names()
    execution = make_physics(_config()) if through_participant else NewtonConfig().create_execution("newton")
    assert "newton" in _simulation_names()
    del execution
    gc.collect()
    assert _simulation_names() == baseline


@pytest.mark.parametrize("name", ["newton", "NeWtOn"])
def test_configured_participant_rejects_existing_explicit_registration(
    name: str,
) -> None:
    """A configured participant does not take over a 'newton' registration made through register()."""
    config = NewtonConfig(device="cpu")
    simulation_id = register(config, simulation_name=name)
    registry = get_registry(simulation_id)
    try:
        baseline = _simulation_names()
        with pytest.raises(StatusError, match="already registered"):
            make_physics(_config())
        assert _simulation_names() == baseline
        assert get_registry(simulation_id) is registry
        assert registry.stage.config is config
    finally:
        unregister(simulation_id)
    assert get_registry(simulation_id) is None


def test_explicit_registration_with_another_name_survives_configured_cleanup() -> None:
    """Closing a configured execution leaves registrations under other names untouched."""
    simulation_id = register(simulation_name="configured-newton-independent")
    registry = get_registry(simulation_id)
    execution = NewtonConfig().create_execution("newton")
    execution.close()
    assert get_registry(simulation_id) is registry
    assert "configured-newton-independent" in _simulation_names()
    unregister(simulation_id)


def test_two_live_configured_participants_cannot_share_registration() -> None:
    """Only one configured execution can own the 'newton' registration at a time."""
    execution = NewtonConfig().create_execution("newton")
    try:
        with pytest.raises(RuntimeError, match="already registered"):
            NewtonConfig().create_execution("NEWTON")
        assert _simulation_names().count("newton") == 1
    finally:
        execution.close()
    next_execution = NewtonConfig().create_execution("NEWTON")
    next_execution.close()


def test_concurrent_configured_creation_cannot_register_twice(monkeypatch: pytest.MonkeyPatch) -> None:
    """Concurrent configured creation registers 'newton' once and rejects the second creator."""
    entered_registration = threading.Event()
    release_registration = threading.Event()
    entered_second_factory = threading.Event()
    original = registration.register
    original_simulation_ids = registration.get_simulation_ids
    name_checks = []

    def paused_register(*args: object, **kwargs: object) -> object:
        entered_registration.set()
        assert release_registration.wait(timeout=5)
        return original(*args, **kwargs)

    def counted_simulation_ids() -> object:
        name_checks.append(threading.get_ident())
        return original_simulation_ids()

    def create_second() -> NewtonExecution:
        entered_second_factory.set()
        return NewtonConfig().create_execution("newton")

    monkeypatch.setattr(registration, "register", paused_register)
    monkeypatch.setattr(registration, "get_simulation_ids", counted_simulation_ids)
    with ThreadPoolExecutor(max_workers=2) as workers:
        first = workers.submit(NewtonConfig().create_execution, "newton")
        assert entered_registration.wait(timeout=5)
        second = workers.submit(create_second)
        try:
            assert entered_second_factory.wait(timeout=5)
            # The second creator must wait for the first registration instead of checking the name meanwhile.
            time.sleep(0.2)
            assert len(name_checks) == 1
        finally:
            release_registration.set()
        execution = first.result(timeout=5)
        try:
            with pytest.raises(RuntimeError, match="already registered"):
                second.result(timeout=5)
            assert _simulation_names().count("newton") == 1
        finally:
            execution.close()


def test_configured_participant_rejects_an_engine_mismatch_without_registering() -> None:
    """A NewtonConfig requested for another engine fails before registering anything."""
    baseline = _simulation_names()
    with pytest.raises(StatusError, match="cannot configure engine"):
        make_physics(_config("physx"))
    assert _simulation_names() == baseline


def test_failed_initialization_can_close_and_release_registration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """An execution whose initialization failed still releases its stage and registration on close()."""
    setup()
    import ovstage

    baseline = _simulation_names()
    execution = NewtonConfig(device="cpu", use_cuda_graph=False).create_execution("newton")
    engine = execution._stage
    monkeypatch.setattr(engine, "initialize", lambda *args, **kwargs: False)
    with ovstage.Stage("configured-newton-failed-initialize") as stage:
        with pytest.raises(RuntimeError, match="could not build"):
            execution.initialize(get_stage_pointer(stage), 0, 0, 1)
        assert engine.participant_owned
        execution.close()
        assert not engine.participant_owned
        assert _simulation_names() == baseline
    execution.close()


def test_failed_execution_close_keeps_registration_until_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A failed execution close() keeps the registration so a retry can release it."""
    execution = NewtonConfig().create_execution("newton")
    registry = next(reg for reg in registration._active.values() if reg.stage is execution._stage)
    simulation_id = registry.simulation_id
    original = NewtonExecution.close

    def fail_close(self: NewtonExecution) -> None:
        raise RuntimeError("Injected execution close failure")

    monkeypatch.setattr(NewtonExecution, "close", fail_close)
    with pytest.raises(RuntimeError, match="Injected execution close failure"):
        execution.close()
    assert get_registry(simulation_id) is registry
    assert "newton" in _simulation_names()
    monkeypatch.setattr(NewtonExecution, "close", original)
    execution.close()
    assert get_registry(simulation_id) is None
    execution.close()


def test_failed_unregister_keeps_registry_for_retry(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A failed stage detach during unregister() keeps the registration for a retry."""
    simulation_id = register(simulation_name="configured-newton-retry")
    registry = get_registry(simulation_id)
    original = registry.sim_fns.close

    def fail_close() -> None:
        raise RuntimeError("Injected registry close failure")

    monkeypatch.setattr(registry.sim_fns, "close", fail_close)
    with pytest.raises(RuntimeError, match="Injected registry close failure"):
        unregister(simulation_id)
    assert get_registry(simulation_id) is registry
    assert "configured-newton-retry" in _simulation_names()
    monkeypatch.setattr(registry.sim_fns, "close", original)
    unregister(simulation_id)
    assert get_registry(simulation_id) is None


def test_unregister_callback_replacement_keeps_its_owned_tensor_factories() -> None:
    """A replacement registered from an unregistration callback keeps the tensor factories it owns."""
    name = "configured-newton-event-replacement"
    simulation_id = register(simulation_name=name)
    replacements = []

    def replace_on_unregister(event_type: object, event_id: object, event_name: str) -> None:
        if (
            event_type == physics_registration.SimulationRegistryEventType.SIMULATION_UNREGISTERED
            and event_id == simulation_id
            and event_name == name
        ):
            replacements.append(register(simulation_name=name))

    _subscription = physics_registration.subscribe_simulation_registry_events(replace_on_unregister)
    try:
        unregister(simulation_id)
    finally:
        _subscription = None
    assert len(replacements) == 1
    replacement = replacements[0]
    assert get_registry(simulation_id) is None
    assert get_registry(replacement).owns_tensor_factories
    assert physics_registration.get_registry().has_entity(name, "rigid-body")
    unregister(replacement)
    assert not physics_registration.get_registry().has_entity(name, "rigid-body")
    assert name not in entity_factories._REGISTERED


def test_failed_tensor_cleanup_keeps_registered_simulation_for_retry(monkeypatch: pytest.MonkeyPatch) -> None:
    """A failed tensor-factory cleanup keeps the simulation and its factories registered for a retry."""
    from isaacsim.physics_engines.newton.impl import tensors

    name = "configured-newton-tensor-cleanup-retry"
    simulation_id = register(simulation_name=name)
    registry = get_registry(simulation_id)
    original = tensors.unregister_from_umbrella

    def fail_cleanup(simulation_name: str) -> None:
        raise RuntimeError("Injected tensor cleanup failure")

    monkeypatch.setattr(tensors, "unregister_from_umbrella", fail_cleanup)
    with pytest.raises(RuntimeError, match="Injected tensor cleanup failure"):
        unregister(simulation_id)
    assert get_registry(simulation_id) is registry
    assert name in _simulation_names()
    assert registry.owns_tensor_factories
    assert physics_registration.get_registry().has_entity(name, "rigid-body")
    monkeypatch.setattr(tensors, "unregister_from_umbrella", original)
    unregister(simulation_id)
    assert get_registry(simulation_id) is None
    assert not physics_registration.get_registry().has_entity(name, "rigid-body")


def test_execution_construction_failure_rolls_back_registration(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A failure while constructing the owned execution removes the registration it created."""
    baseline = _simulation_names()

    def fail_execution(*args: object) -> None:
        raise RuntimeError("Injected execution construction failure")

    monkeypatch.setattr(registration, "_OwnedNewtonExecution", fail_execution)
    with pytest.raises(RuntimeError, match="Injected execution construction failure"):
        NewtonConfig().create_execution("newton")
    assert _simulation_names() == baseline
    assert all(reg.simulation_name != "newton" for reg in registration._active.values())


def test_tensor_registration_failure_rolls_back_partial_factories(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """A partial tensor-factory registration failure removes the simulation and the factories it added."""
    name = "configured-newton-tensor-failure"
    baseline = _simulation_names()
    original = physics_registration.register_entity
    count = 0

    def fail_second_entity(*args: object, **kwargs: object) -> object:
        nonlocal count
        count += 1
        if count == 2:
            raise RuntimeError("Injected tensor registration failure")
        return original(*args, **kwargs)

    monkeypatch.setattr(physics_registration, "register_entity", fail_second_entity)
    with pytest.raises(RuntimeError, match="Injected tensor registration failure"):
        register(simulation_name=name)
    assert _simulation_names() == baseline
    assert name not in entity_factories._REGISTERED
    assert all(reg.simulation_name != name for reg in registration._active.values())
    for entity in ("articulation", "rigid-body", "rigid-contact"):
        assert not physics_registration.get_registry().has_entity(name, entity)
    monkeypatch.setattr(physics_registration, "register_entity", original)
    simulation_id = register(simulation_name=name)
    assert physics_registration.get_registry().has_entity(name, "rigid-body")
    unregister(simulation_id)
