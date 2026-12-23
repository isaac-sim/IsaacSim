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

"""Test the physics simulation data context."""

import time
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from threading import Event, Lock

import isaacsim.physics.manager as physics_manager
import isaacsim.physics.registration as registration
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.common.interfaces import IContext, IPrim, IStage
from isaacsim.context.physics import (
    PhysicsContext,
    StatusCode,
    StatusError,
    make_physics_context,
)
from isaacsim.physics.manager import PhysicsManager

_ENGINE = "simulation-physics-python-test"
_PATHS = ["/World/A", "/World/B"]

_written: dict[str, object] = {}
_attached_stage = {"id": 0}


class _MockBodyView(physics_manager.EntityView):
    """Entity view with one single-buffer, one multi-buffer operation and metadata."""

    device_name = "cpu"

    def __init__(self, paths: list[str]) -> None:
        super().__init__(paths)
        self.count = len(paths)
        shape = [self.count, 3]
        spec = registration.TensorSpecification(
            dtype=wp.float32,
            shape_hint=shape,
            device=self.device_name,
            has_uniform_rows=True,
        )
        transforms = wp.ones(shape, dtype=wp.float32, device=self.device_name)
        _written["borrowed"] = transforms
        pair = [
            wp.full(shape, 2.0, dtype=wp.float32, device=self.device_name),
            wp.full(shape, 3.0, dtype=wp.float32, device=self.device_name),
        ]
        _written["borrowed_pair"] = pair
        self._register_implementation(
            "transforms",
            registration.ImplementationKind.Get,
            lambda indices, out: transforms,
            spec,
        )
        self._register_implementation(
            "transforms",
            registration.ImplementationKind.Set,
            lambda data, indices: _written.update(transforms=wp.from_dlpack(data).numpy()),
            spec,
        )
        self._register_multi_implementation(
            "pair",
            registration.ImplementationKind.Get,
            lambda indices, out: pair,
            spec,
        )
        self._register_multi_implementation(
            "pair",
            registration.ImplementationKind.Set,
            lambda data, indices: _written.update(pair=[wp.from_dlpack(item).numpy() for item in data]),
            spec,
        )
        self._register_metadata("dof-names", lambda: ["joint_0", "joint_1"])


@contextmanager
def _mock_engine() -> Iterator[None]:
    """Register the mock engine as the active engine, with its entity factory, while the context is entered.

    Yields:
        Control while the mock engine is registered.

    """
    _written.clear()
    simulation = registration.SimulationBackend()
    simulation.simulation_functions.get_attached_stage = lambda: _attached_stage["id"]
    simulation_id = registration.register_simulation(simulation, _ENGINE)
    assert PhysicsManager.get_instance().switch_physics_engine(_ENGINE)
    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "body", lambda paths, options=None: _MockBodyView(paths))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["body"])
    try:
        yield
    finally:
        registry.unregister_entity_type_resolver(_ENGINE)
        registry.unregister_entity(_ENGINE, "body")
        registration.unregister_simulation(simulation_id)
        _attached_stage["id"] = 0


@pytest.fixture
def engine() -> Iterator[None]:
    """Register the mock engine as the active engine, with its entity factory, for the duration of a test.

    Yields:
        Control while the mock engine is registered.

    """
    with _mock_engine():
        yield


def test_context_is_a_stage() -> None:
    """Verify the context derives from the stage interface and the factory constructs it."""
    assert isinstance(make_physics_context(), PhysicsContext)
    assert issubclass(PhysicsContext, IStage)
    assert issubclass(PhysicsContext, IContext)
    assert issubclass(PhysicsContext, IPrim)


def test_read_and_write(engine: None) -> None:
    """Verify selections read and write single-buffer, multi-buffer and metadata attributes.

    Args:
        engine: Mock engine supplied by the test fixture.

    """
    context = PhysicsContext()
    transforms = context.read(_PATHS, "transforms")
    assert isinstance(transforms, wp.array)
    np.testing.assert_array_equal(transforms.numpy(), np.ones((2, 3), dtype=np.float32))
    context.write(_PATHS, "transforms", np.full((2, 3), 5, dtype=np.float32))
    np.testing.assert_array_equal(_written["transforms"], np.full((2, 3), 5, dtype=np.float32))
    # A list of arrays is rows of one array, not multi-array values
    context.write(_PATHS, "transforms", [np.full(3, 6, dtype=np.float32)] * 2)
    np.testing.assert_array_equal(_written["transforms"], np.full((2, 3), 6, dtype=np.float32))

    pair = context.read(_PATHS, "pair")
    assert isinstance(pair, tuple)
    assert [item.numpy()[0, 0] for item in pair] == [2, 3]
    context.write(
        _PATHS,
        "pair",
        (wp.zeros((2, 3), dtype=wp.float32), wp.ones((2, 3), dtype=wp.float32)),
    )
    assert [item[0, 0] for item in _written["pair"]] == [0, 1]

    assert context.read(_PATHS, "dof-names") == [["joint_0", "joint_1"]] * 2
    assert context.read(_PATHS, "prim-paths") == _PATHS
    np.testing.assert_array_equal(context.read(_PATHS, "transforms:shape").numpy(), [[3], [3]])


def test_context_over_a_stage_uses_the_engine_only_while_it_simulates_that_stage(engine: None) -> None:
    """Verify a context over a stage refuses an engine attached to another stage, and uses one that reports none.

    Args:
        engine: Mock engine supplied by the test fixture.

    """
    context = make_physics_context(stage_id=7)
    ones = np.ones((2, 3), dtype=np.float32)
    _attached_stage["id"] = 7
    np.testing.assert_array_equal(context.read(_PATHS, "transforms").numpy(), ones)
    _attached_stage["id"] = 8
    with pytest.raises(StatusError) as refused:
        context.read(_PATHS, "transforms")
    assert refused.value.code == StatusCode.PRECONDITION_FAILED
    with pytest.raises(StatusError) as refused:
        context.write(_PATHS, "transforms", np.full((2, 3), 5, dtype=np.float32))
    assert refused.value.code == StatusCode.PRECONDITION_FAILED
    assert "transforms" not in _written
    np.testing.assert_array_equal(make_physics_context().read(_PATHS, "transforms").numpy(), ones)
    np.testing.assert_array_equal(make_physics_context(stage_id=None).read(_PATHS, "transforms").numpy(), ones)
    _attached_stage["id"] = 0
    np.testing.assert_array_equal(context.read(_PATHS, "transforms").numpy(), ones)


def test_batch_reads_return_what_single_reads_return(engine: None) -> None:
    """Read numeric, multi-buffer, metadata and text attributes in one batch, each as a single read returns it.

    Args:
        engine: Mock engine supplied by the test fixture.

    """
    context = PhysicsContext()
    attributes = ["transforms", "pair", "dof-names", "prim-paths", "physics-entity-types", "usd-prim-type"]
    batch = context.read_batch(_PATHS, attributes)
    assert len(batch) == len(attributes)
    for attribute, value in zip(attributes, batch, strict=True):
        single = context.read(_PATHS, attribute)
        assert type(value) is type(single), attribute
        if isinstance(single, wp.array):
            np.testing.assert_array_equal(value.numpy(), single.numpy())
        elif isinstance(single, tuple):
            assert len(value) == len(single)
            for item, expected in zip(value, single, strict=True):
                np.testing.assert_array_equal(item.numpy(), expected.numpy())
        else:
            assert value == single, attribute
    assert batch[2] == [["joint_0", "joint_1"]] * 2
    assert batch[3] == _PATHS


@pytest.mark.parametrize(
    "device",
    [
        "cpu",
        pytest.param(
            "cuda:0",
            marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA device required"),
        ),
    ],
)
def test_numeric_batch(engine: None, device: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Read numeric columns in order and submit disjoint rows to one engine setter.

    Args:
        engine: Mock engine supplied by the test fixture.
        device: Device of the tensor lent by the engine.
        monkeypatch: Selects the test device for the mock view.

    """
    monkeypatch.setattr(_MockBodyView, "device_name", device)
    context = PhysicsContext()
    shape, transforms = context.read_batch(_PATHS, ["transforms:shape", "transforms"])
    assert transforms.device == wp.get_device(device)
    np.testing.assert_array_equal(shape.numpy(), [[3], [3]])
    np.testing.assert_array_equal(transforms.numpy(), np.ones((2, 3)))
    _written["borrowed"].fill_(4)
    np.testing.assert_array_equal(transforms.numpy(), np.ones((2, 3)))
    # Each buffer of a multi-buffer value is a copy too.
    (pair,) = context.read_batch(_PATHS, ["pair"])
    assert all(item.device == wp.get_device(device) for item in pair)
    for buffer in _written["borrowed_pair"]:
        buffer.fill_(9)
    assert [item.numpy()[0, 0] for item in pair] == [2, 3]
    table = context.read_attributes(_PATHS, ["transforms", "missing"])
    assert table.paths == _PATHS
    assert table.columns[1].rows == [None, None]
    assert table.columns[0].rows[0].device.is_cpu
    np.testing.assert_array_equal(table.columns[0].rows[0].numpy(), [4, 4, 4])

    context.write_batch([([_PATHS[0]], "transforms", [1, 2, 3]), ([_PATHS[1]], "transforms", [4, 5, 6])])
    np.testing.assert_array_equal(_written["transforms"], [[1, 2, 3], [4, 5, 6]])


@pytest.mark.parametrize(
    "device",
    [
        "cpu",
        pytest.param(
            "cuda:0",
            marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA device required"),
        ),
    ],
)
@pytest.mark.parametrize("paths", [_PATHS, _PATHS[:1]], ids=["in-engine-order", "one-path"])
def test_a_single_read_owns_its_arrays_on_the_engine_device(
    engine: None, device: str, paths: list[str], monkeypatch: pytest.MonkeyPatch
) -> None:
    """A single read copies a buffer the engine lends and reuses, on the engine's device, as a batch does.

    Args:
        engine: Mock engine supplied by the test fixture.
        device: Device of the tensors lent by the engine.
        paths: Paths whose rows the engine serves in order, so no reordering copies them.
        monkeypatch: Selects the test device for the mock view.

    """
    monkeypatch.setattr(_MockBodyView, "device_name", device)
    context = PhysicsContext()
    transforms = context.read(paths, "transforms")
    pair = context.read(paths, "pair")
    assert transforms.device == wp.get_device(device)
    assert all(item.device == wp.get_device(device) for item in pair)
    # The engine updates the buffers it lent, as a write or a step does.
    _written["borrowed"].fill_(4)
    for buffer in _written["borrowed_pair"]:
        buffer.fill_(9)
    np.testing.assert_array_equal(transforms.numpy(), np.ones((len(paths), 3)))
    assert [item.numpy()[0, 0] for item in pair] == [2, 3]
    # A later read returns the engine's new values.
    np.testing.assert_array_equal(context.read(paths, "transforms").numpy(), np.full((len(paths), 3), 4))


def test_rigid_body_scalar_fields(engine: None) -> None:
    """Read and write schema fields through the rigid-body view in context units and shapes.

    Args:
        engine: Active mock physics engine.
    """
    enabled = "physics:rigidBodyEnabled"
    disabled = "physxRigidBody:disableGravity"
    mass = "rigid-body:masses"
    names = {
        enabled: "disable-simulations",
        disabled: "disable-gravities",
        mass: "masses",
    }
    storage = {
        "disable-simulations": np.array([1, 0], dtype=np.uint8),
        "disable-gravities": np.array([0, 1], dtype=np.uint8),
        "masses": np.array([3, 4], dtype=np.float32),
    }

    class ScalarView(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths)
            self.count = len(paths)
            rows = [_PATHS.index(path) for path in paths]
            for field, values in storage.items():
                spec = registration.TensorSpecification(
                    dtype=wp.float32 if field == "masses" else wp.uint8,
                    shape_hint=[len(rows)],
                    device="cpu",
                )
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Get,
                    lambda indices, out, values=values: values[rows],
                    spec,
                )
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Set,
                    lambda data, indices, values=values: values.__setitem__(rows, wp.from_dlpack(data).numpy()),
                    spec,
                )

    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", lambda paths, options=None: ScalarView(paths))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["body", "rigid-body"])
    try:
        context = PhysicsContext()
        ordered = _PATHS[::-1]
        flags, gravities, masses = context.read_batch(ordered, list(names))
        np.testing.assert_array_equal(flags.numpy(), [[True], [False]])
        np.testing.assert_array_equal(gravities.numpy(), [[True], [False]])
        np.testing.assert_array_equal(masses.numpy(), [[4.0], [3.0]])
        repeated = [ordered[0], ordered[1], ordered[0]]
        np.testing.assert_array_equal(context.read(repeated, mass).numpy(), [[4.0], [3.0], [4.0]])
        np.testing.assert_array_equal(context.read(repeated, enabled).numpy(), [[True], [False], [True]])
        context.write_batch([([_PATHS[1]], enabled, False), ([_PATHS[0]], enabled, True)])
        context.write(_PATHS, disabled, False)
        context.write(_PATHS, mass, 2.0)
        for field, expected in (
            (enabled, [0, 1]),
            (disabled, [0, 0]),
            (mass, [2.0, 2.0]),
        ):
            np.testing.assert_array_equal(storage[names[field]], expected)
        np.testing.assert_array_equal(context.read(_PATHS, enabled).numpy(), [[True], [False]])
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


@pytest.mark.parametrize("uniform", [True, False], ids=["whole-selection", "per-prim"])
def test_a_table_row_of_a_value_per_prim_holds_one_element(engine: None, uniform: bool) -> None:
    """A getter of one value per prim, shape ``(prims,)``, gives table rows of one element, as the batch gives them.

    Both table paths are covered: a getter that guarantees uniform rows reads the whole selection, and another reads
    each prim on its own.

    Args:
        engine: Active mock physics engine.
        uniform: Whether the getter guarantees uniform, unpadded rows.
    """
    storage = np.array([5, 6], dtype=np.float32)

    class ScalarView(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths)
            self.count = len(paths)
            rows = [_PATHS.index(path) for path in paths]
            spec = registration.TensorSpecification(
                dtype=wp.float32, shape_hint=[len(rows)], device="cpu", has_uniform_rows=uniform
            )
            self._register_implementation(
                "scalars", registration.ImplementationKind.Get, lambda indices, out: storage[rows], spec
            )

    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "scalar", lambda paths, options=None: ScalarView(paths))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["scalar"])
    try:
        context = PhysicsContext()
        ordered = _PATHS[::-1]
        np.testing.assert_array_equal(context.read(ordered, "scalars").numpy(), [6, 5])
        (batch,) = context.read_batch(ordered, ["scalars"])
        assert batch.numpy().shape == (2,)
        (column,) = context.read_attributes(ordered, ["scalars"]).columns
        assert [row.numpy().tolist() for row in column.rows] == [[6.0], [5.0]]
    finally:
        registry.unregister_entity(_ENGINE, "scalar")


def test_scoped_updates_follow_requested_paths(engine: None) -> None:
    """Update selected articulation components when the engine returns rows in a different order.

    Args:
        engine: Active mock physics engine.
    """
    limits = np.array([[1, 2], [3, 4]], dtype=np.float32)
    poses = np.zeros((2, 7), dtype=np.float32)
    poses[:, 6] = 1

    class View(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            native_paths = sorted(set(paths))
            super().__init__(native_paths)
            self.count = len(native_paths)
            rows = [_PATHS.index(path) for path in native_paths]
            for field, values in (
                ("dof-positions", limits),
                ("root-transforms", poses),
            ):
                spec = registration.TensorSpecification(
                    dtype=wp.float32,
                    shape_hint=[len(rows), values.shape[1]],
                    device="cpu",
                    has_uniform_rows=True,
                )
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Get,
                    lambda indices, out, v=values: v[rows],
                    spec,
                )
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Set,
                    lambda data, indices, v=values: v.__setitem__(rows, wp.from_dlpack(data).numpy()),
                    spec,
                )

    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "articulation", lambda paths, options=None: View(paths))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["articulation"])
    try:
        context = PhysicsContext()
        paths = _PATHS[::-1]
        field = "articulation:dof-positions"
        np.testing.assert_array_equal(context.read(paths, field).numpy(), [[3, 4], [1, 2]])
        np.testing.assert_array_equal(
            context.read([paths[0], paths[1], paths[0]], field).numpy(),
            [[3, 4], [1, 2], [3, 4]],
        )
        (dense,) = context.read_batch(paths, [field])
        np.testing.assert_array_equal(dense.numpy(), [[3, 4], [1, 2]])
        with pytest.raises(StatusError) as write_only:
            context.read_batch(paths, [field, field + ":masked"])
        assert write_only.value.code == StatusCode.NOT_SUPPORTED
        context.write(
            paths,
            field + ":masked",
            np.array([[[9, 1], [0, 0]], [[0, 0], [7, 1]]], np.float32),
        )
        np.testing.assert_array_equal(limits, [[1, 7], [9, 4]])
        pose = "articulation:root-transforms"
        context.write(paths, pose, np.array([[1, 2, 3], [4, 5, 6]], np.float32))
        context.write_batch([(paths, pose, np.array([[1, 0, 0, 0], [0, 1, 0, 0]], np.float32))])
        np.testing.assert_array_equal(poses, [[4, 5, 6, 0, 1, 0, 0], [1, 2, 3, 1, 0, 0, 0]])
    finally:
        registry.unregister_entity(_ENGINE, "articulation")


class _VelocityView(physics_manager.EntityView):
    """Rigid-body view whose packed velocity getter and setter call a hook before they use the rows."""

    def __init__(self, paths: list[str], rows: np.ndarray, hook: Callable[[], None]) -> None:
        super().__init__(paths)
        self.count = len(paths)
        self._rows = rows
        self._hook = hook
        spec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[self.count, 6], device="cpu", has_uniform_rows=True
        )
        self._register_implementation("velocities", registration.ImplementationKind.Get, self._read, spec)
        self._register_implementation("velocities", registration.ImplementationKind.Set, self._write, spec)

    def _read(self, indices: object, out: object) -> np.ndarray:
        self._hook()
        return self._rows

    def _write(self, data: object, indices: object) -> None:
        self._hook()
        np.copyto(self._rows, wp.from_dlpack(data).numpy())


def _hold_the_engine_in_a_callback() -> None:
    """Hold each kind of data call open in its engine callback: the same thread is refused, another thread waits."""
    with _mock_engine():
        for active_call in ("snapshot", "partial-write", "velocity-read", "scalar-write"):
            _hold_one_call_in_a_callback(active_call)


def _hold_one_call_in_a_callback(active_call: str) -> None:
    entered = Event()
    resume = Event()
    observed = np.zeros((2, 6), dtype=np.float32)
    first = PhysicsContext()
    second = PhysicsContext()

    def unavailable(call: Callable[[], object]) -> None:
        with pytest.raises(StatusError) as busy:
            call()
        assert busy.value.code == StatusCode.UNAVAILABLE
        assert dict(busy.value.details).get("physics_owned")

    def hold() -> None:
        if not entered.is_set():
            # A Python callback may reenter a context on the same thread, which cannot wait for its own call.
            unavailable(lambda: second.read(_PATHS, "physics:velocity"))
            unavailable(lambda: second.write(_PATHS, "physics:velocity", observed[:, :3]))
            unavailable(lambda: second.read_batch(_PATHS, ["physics:angularVelocity"]))
            unavailable(lambda: second.read_attributes(_PATHS, ["velocities"]))
            unavailable(lambda: second.write_batch([(_PATHS, "physics:velocity", 1.0)]))
            # Only the rigid-body catalog exposes masses, so the other scope is absent without the engine.
            unavailable(lambda: second.read(_PATHS, "rigid-body:masses"))
            with pytest.raises(StatusError) as absent:
                second.read(_PATHS, "articulation:masses")
            assert absent.value.code == StatusCode.INVALID_ARGUMENT
            # The catalog omits unpublished topology too, but only a view can tell whether physics simulates the
            # articulation, so it stays unavailable rather than absent.
            unavailable(lambda: second.read(_PATHS, "articulation:dof-paths"))
            with pytest.raises(StatusError) as missing:
                second.write(_PATHS, "articulation:masses", 1.0)
            assert missing.value.code == StatusCode.NOT_FOUND
            entered.set()
            assert resume.wait(timeout=10)

    registry = registration.get_registry()
    registry.register_entity(
        _ENGINE,
        "rigid-body",
        lambda paths, options=None: _VelocityView(paths, observed, hold),
        attributes={"velocities", "masses"},
    )
    registry.register_entity(
        _ENGINE,
        "articulation",
        lambda paths, options=None: None,
        attributes={"dof-positions"},
    )
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["rigid-body"])
    try:
        with ThreadPoolExecutor(max_workers=2) as workers:
            if active_call == "partial-write":
                active = workers.submit(first.write, _PATHS, "physics:velocity", 2.0)
            elif active_call == "scalar-write":
                active = workers.submit(first.write, _PATHS, "velocities", np.full((2, 6), 2.0, dtype=np.float32))
            elif active_call == "snapshot":
                active = workers.submit(first.read_batch, _PATHS, ["velocities", "physics:angularVelocity"])
            else:
                active = workers.submit(first.read, _PATHS, "physics:velocity")
            started = Event()
            waiting = None

            def contend() -> None:
                started.set()
                second.write(_PATHS, "physics:angularVelocity", 180.0)

            try:
                assert entered.wait(timeout=10)
                # A read that needs no engine does not wait for it.
                assert second.read(_PATHS, "usd-prim-type") == ["", ""]
                # A call on another thread waits for the engine instead of failing.
                waiting = workers.submit(contend)
                assert started.wait(timeout=10)
                time.sleep(0.2)
                assert not waiting.done()
            finally:
                resume.set()
            active.result(timeout=10)
            assert waiting is not None
            waiting.result(timeout=10)
        np.testing.assert_allclose(observed[:, :3], 2.0 if active_call.endswith("write") else 0.0)
        np.testing.assert_allclose(observed[:, 3:], np.pi)
    finally:
        registry.unregister_entity(_ENGINE, "articulation")
        registry.unregister_entity(_ENGINE, "rigid-body")


def test_a_call_in_an_engine_callback_is_refused_and_one_on_another_thread_waits() -> None:
    """Check that calls on the thread of an active call are refused and calls on other threads wait for it."""
    isaacsim_test.run_in_subprocess(__file__, "_hold_the_engine_in_a_callback")


def test_threads_take_the_engine_one_call_at_a_time(engine: None) -> None:
    """Make every kind of data call from several threads: all succeed, and no two are in the engine together.

    Args:
        engine: Active mock physics engine.

    """
    lock = Lock()
    inside = {"count": 0, "overlaps": 0, "entries": 0}
    second_entry = Event()
    rows = np.zeros((2, 6), dtype=np.float32)

    def enter() -> None:
        with lock:
            inside["count"] += 1
            inside["entries"] += 1
            inside["overlaps"] += inside["count"] > 1
            first = inside["entries"] == 1
            if not first:
                second_entry.set()
        try:
            # The first engine entry waits for another one, which an engine shared between calls lets in.
            if first:
                second_entry.wait(timeout=1)
        finally:
            with lock:
                inside["count"] -= 1

    def resolve(paths: list[str]) -> list[str]:
        enter()
        return ["rigid-body"]

    def create(paths: list[str], options: object = None) -> _VelocityView:
        enter()
        return _VelocityView(paths, rows, enter)

    calls = (
        lambda context: context.read(_PATHS, "physics:velocity"),
        lambda context: context.read_batch(_PATHS, ["velocities", "physics:angularVelocity"]),
        lambda context: context.read_attributes(_PATHS, ["velocities"]),
        lambda context: context.write(_PATHS, "velocities", np.ones((2, 6), dtype=np.float32)),
        lambda context: context.write(_PATHS, "physics:velocity", 2.0),
        lambda context: context.write_batch([(_PATHS, "physics:angularVelocity", 1.0)]),
    )

    def work(index: int) -> None:
        for round_index in range(10):
            # A new context each time, so every call also resolves entity types and creates a view.
            calls[(index + round_index) % len(calls)](PhysicsContext())

    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", create, attributes={"velocities"})
    registry.register_entity_type_resolver(_ENGINE, resolve)
    try:
        with ThreadPoolExecutor(max_workers=len(calls)) as workers:
            for future in [workers.submit(work, index) for index in range(len(calls))]:
                future.result(timeout=60)
        assert inside["entries"] > len(calls)
        assert inside["overlaps"] == 0
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


class _RotatedBodyView(physics_manager.EntityView):
    """Entity view that stores its rows in the requested order rotated left by one, as an engine may.

    A rotation of three or more rows is not its own inverse, unlike a reversal of two, so it tells a gather of engine
    rows apart from a scatter of requested rows.
    """

    def __init__(self, paths: list[str], rows: dict[str, list[float]], rotate: bool = True) -> None:
        self.order = paths[1:] + paths[:1] if rotate else list(paths)
        super().__init__(paths, resolved_prim_paths=self.order)
        self.count = len(paths)
        self.rows = rows
        spec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[len(paths), 6], device="cpu", has_uniform_rows=True
        )
        self._register_implementation("velocities", registration.ImplementationKind.Get, self._get, spec)
        self._register_implementation("velocities", registration.ImplementationKind.Set, self._set, spec)
        # One per-entity buffer and one contact buffer, whose rows are not entities.
        self._register_multi_implementation(
            "contacts",
            registration.ImplementationKind.Get,
            lambda indices, out: [np.ones((self.count, 1), dtype=np.float32), np.ones((5, 3), dtype=np.float32)],
            registration.TensorSpecification(dtype=wp.float32, device="cpu"),
        )
        self._register_multi_implementation(
            "contacts",
            registration.ImplementationKind.Set,
            lambda data, indices: None,
            registration.TensorSpecification(dtype=wp.float32, device="cpu"),
        )

    def _get(self, indices: object, out: object) -> np.ndarray:
        return np.array([self.rows[path] for path in self.order], dtype=np.float32)

    def _set(self, data: object, indices: object) -> None:
        for path, row in zip(self.order, wp.from_dlpack(data).numpy(), strict=True):
            self.rows[path] = row.tolist()


def test_single_and_batch_access_use_requested_row_order(engine: None) -> None:
    """Read and write rows in the requested order through single and batch calls, whatever the engine's order.

    Args:
        engine: Active mock physics engine.

    """
    paths = ["/World/A", "/World/B", "/World/C"]
    rows = {path: [float(index + 1)] * 6 for index, path in enumerate(paths)}
    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", lambda paths, options=None: _RotatedBodyView(paths, rows))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["rigid-body"])
    try:
        context = PhysicsContext()
        expected = np.array([rows[path] for path in paths])
        assert context.read(paths, "prim-paths") == paths
        np.testing.assert_array_equal(context.read(paths, "velocities").numpy(), expected)
        np.testing.assert_array_equal(context.read_batch(paths, ["velocities"])[0].numpy(), expected)
        np.testing.assert_array_equal(context.read(paths, "physics:velocity").numpy(), expected[:, :3])

        values = np.array([[10.0] * 6, [20.0] * 6, [30.0] * 6], dtype=np.float32)
        context.write(paths, "velocities", values)
        assert [rows[path] for path in paths] == values.tolist()
        context.write_batch([(paths, "velocities", values * 2)])
        assert [rows[path] for path in paths] == (values * 2).tolist()
        context.write(paths, "physics:velocity", values[:, :3] * 3)
        assert [rows[path][:3] for path in paths] == (values[:, :3] * 3).tolist()
        context.write_batch([])

        # A multi-buffer operation's buffers need not have one row per entity, so their rows cannot be reordered.
        contacts = (np.ones((3, 1), dtype=np.float32), np.ones((5, 3), dtype=np.float32))
        for call in (
            lambda: context.read(paths, "contacts"),
            lambda: context.write(paths, "contacts", contacts),
            lambda: context.write_batch([(paths, "contacts", contacts)]),
        ):
            with pytest.raises(StatusError) as unordered:
                call()
            assert unordered.value.code == StatusCode.NOT_SUPPORTED
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


@pytest.mark.parametrize("rotate", [False, True], ids=["engine-order", "rotated"])
def test_misfit_values_are_invalid_in_either_row_order(engine: None, rotate: bool) -> None:
    """Report values that do not fit a setter's rows as invalid, whether or not the rows need reordering.

    Args:
        engine: Active mock physics engine.
        rotate: Whether the engine orders its rows differently from the requested paths.

    """
    paths = ["/World/A", "/World/B", "/World/C"]
    rows = {path: [0.0] * 6 for path in paths}
    registry = registration.get_registry()
    registry.register_entity(
        _ENGINE, "rigid-body", lambda paths, options=None: _RotatedBodyView(paths, rows, rotate=rotate)
    )
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["rigid-body"])
    try:
        with pytest.raises(StatusError) as misfit:
            PhysicsContext().write(paths, "velocities", np.ones((2, 6), dtype=np.float32))
        assert misfit.value.code == StatusCode.INVALID_ARGUMENT
        assert rows == {path: [0.0] * 6 for path in paths}
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


class _SortedRotatedView(physics_manager.EntityView):
    """Entity view whose rows are its sorted selection rotated left by one, whatever order the selection lists."""

    def __init__(self, paths: list[str], rows: dict[str, list[float]]) -> None:
        ordered = sorted(paths)
        self.order = ordered[1:] + ordered[:1]
        super().__init__(paths, resolved_prim_paths=self.order)
        self.count = len(paths)
        self.rows = rows
        spec = registration.TensorSpecification(
            dtype=wp.float32, shape_hint=[self.count, 6], device="cpu", has_uniform_rows=True
        )
        self._register_implementation(
            "velocities",
            registration.ImplementationKind.Get,
            lambda indices, out: np.array([self.rows[path] for path in self.order], np.float32),
            spec,
        )
        self._register_implementation("velocities", registration.ImplementationKind.Set, self._set, spec)

    def _set(self, data: object, indices: object) -> None:
        for path, row in zip(self.order, wp.from_dlpack(data).numpy(), strict=True):
            self.rows[path] = row.tolist()


def test_multi_group_batch_writes_follow_each_group_order(engine: None) -> None:
    """Commit groups listed in any order to the engine rows of their prims, for full and component writes.

    Args:
        engine: Active mock physics engine.

    """
    paths = ["/A", "/B", "/C", "/D"]
    rows = {path: [0.0] * 6 for path in paths}
    registry = registration.get_registry()
    registry.register_entity(_ENGINE, "rigid-body", lambda selection, options=None: _SortedRotatedView(selection, rows))
    registry.register_entity_type_resolver(_ENGINE, lambda selection: ["rigid-body"])
    try:
        context = PhysicsContext()
        context.write_batch(
            [
                (["/C", "/A"], "velocities", np.array([[3] * 6, [1] * 6], np.float32)),
                (["/D", "/B"], "velocities", np.array([[4] * 6, [2] * 6], np.float32)),
            ]
        )
        assert {path: rows[path][0] for path in paths} == {"/A": 1, "/B": 2, "/C": 3, "/D": 4}
        context.write_batch(
            [
                (["/D", "/A"], "physics:velocity", np.array([[40] * 3, [10] * 3], np.float32)),
                (["/C"], "physics:angularVelocity", np.array([[180.0] * 3], np.float32)),
            ]
        )
        assert rows["/D"][:3] == [40] * 3 and rows["/A"][:3] == [10] * 3 and rows["/C"][:3] == [3] * 3
        np.testing.assert_allclose(rows["/C"][3:], np.pi)
        assert rows["/B"] == [2] * 6
        linear = context.read_batch(["/D", "/B", "/A", "/C"], ["physics:velocity"])[0].numpy()
        assert linear[:, 0].tolist() == [40, 2, 10, 3]
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


def test_entity_types(engine: None) -> None:
    """Verify the resolved entity types read for each path, and that they are read-only.

    Args:
        engine: Mock engine supplied by the test fixture.

    """
    context = PhysicsContext()
    assert context.read(_PATHS, "physics-entity-types") == [["body"], ["body"]]
    with pytest.raises(StatusError) as error:
        context.write(_PATHS, "physics-entity-types", np.zeros((2, 1)))
    assert error.value.code == StatusCode.INVALID_ARGUMENT


def test_failures_before_a_view_serves_the_name_are_not_owned_by_physics() -> None:
    """Leave failures without an active engine to another provider, in single and batch reads alike."""
    context = PhysicsContext()
    for call in (
        lambda: context.read(["/A"], "positions"),
        lambda: context.read_batch(["/A"], ["positions"]),
        lambda: context.read_attributes(["/A"], ["positions"]),
        lambda: context.read_batch(["/A"], ["prim-paths"]),
    ):
        with pytest.raises(StatusError) as failure:
            call()
        assert "physics_owned" not in dict(failure.value.details)


def test_prims_are_reported_as_existing() -> None:
    """Verify prim types read as empty names, which report each path as existing without an engine."""
    assert PhysicsContext().read(_PATHS, "usd-prim-type") == ["", ""]


def test_finalize_does_nothing() -> None:
    """Verify finalizing succeeds without a transition and can be called again."""
    context = PhysicsContext()
    context.finalize()
    context.finalize()


def test_failures(engine: None) -> None:
    """Verify failures raise StatusError with the documented codes.

    Args:
        engine: Mock engine supplied by the test fixture.

    """
    context = PhysicsContext()
    with pytest.raises(StatusError) as error:
        context.read(_PATHS, "physics-entity:body:transforms")
    assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    with pytest.raises(StatusError) as error:
        context.read(_PATHS, "missing")
    assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    with pytest.raises(StatusError) as error:
        context.read(_PATHS, "transforms", time=0)
    assert error.value.code == StatusCode.NOT_SUPPORTED
    with pytest.raises(StatusError) as error:
        context.write(_PATHS, "dof-names", np.zeros((2, 1)))
    assert error.value.code == StatusCode.INVALID_ARGUMENT


def test_stage_operations_are_not_supported() -> None:
    """Verify the inherited stage and prim operations report that physics provides data access only."""
    context = make_physics_context()
    for operation in (
        lambda: context.create(),
        lambda: context.create("stage.usda"),
        lambda: context.create_from_string("#usda 1.0\n"),
        lambda: context.close(),
        lambda: context.save(),
        lambda: context.export_to_string(),
        lambda: context.add_reference_to_stage("stage.usda", _PATHS, "Xform"),
        lambda: context.set_variant_selection(_PATHS, {"Physics": "physx"}),
        lambda: context.define_prim(_PATHS, "Xform"),
        lambda: context.remove_api(_PATHS, "PhysicsRigidBodyAPI"),
        lambda: context.set_prim_attribute_connections(_PATHS, "inputs:value", [[], []]),
    ):
        with pytest.raises(StatusError) as error:
            operation()
        assert error.value.code == StatusCode.NOT_SUPPORTED


def _register_view(entity: str, factory: Callable[[list[str]], physics_manager.EntityView]) -> None:
    registration.get_registry().register_entity(_ENGINE, entity, lambda paths, options=None: factory(paths))


def test_unsupported_engine_operations_leave_schema_names_to_the_stage(
    engine: None,
) -> None:
    """Report schema names that the engine registers only as unsupported as missing, not as owned by physics.

    Args:
        engine: Active mock physics engine.
    """
    unsupported = registration.TensorSpecification(dtype=wp.float32, shape_hint=[], supports=False)

    class View(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths)
            self.count = len(paths)
            for field in ("disable-simulations", "masses"):
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Get,
                    lambda indices, out: out,
                    unsupported,
                )
                self._register_implementation(
                    field,
                    registration.ImplementationKind.Set,
                    lambda data, indices: None,
                    unsupported,
                )

    registry = registration.get_registry()
    _register_view("rigid-body", View)
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["rigid-body"])
    try:
        context = PhysicsContext()
        for paths in (_PATHS[:1], _PATHS):
            for attribute in ("physics:rigidBodyEnabled", "rigid-body:masses"):
                with pytest.raises(StatusError) as read:
                    context.read(paths, attribute)
                assert read.value.code == StatusCode.INVALID_ARGUMENT and "absent" in read.value.details
                assert "physics_owned" not in dict(read.value.details)
                with pytest.raises(StatusError) as write:
                    context.write(paths, attribute, 1.0)
                assert write.value.code == StatusCode.NOT_FOUND
                assert "physics_owned" not in dict(write.value.details)
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


def test_velocity_reads_repeat_rows_of_repeated_paths(engine: None) -> None:
    """Read each repeated body once, as for scalar fields, from an engine that lists one row per listing.

    Args:
        engine: Active mock physics engine.
    """
    velocities = {
        "/World/A": [1, 2, 3, 0.1, 0.2, 0.3],
        "/World/B": [4, 5, 6, 0.4, 0.5, 0.6],
    }

    class View(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths, resolved_prim_paths=paths)
            self.count = len(paths)
            spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=[self.count, 6], device="cpu")
            data = np.array([velocities[path] for path in paths], dtype=np.float32)
            self._register_implementation(
                "velocities",
                registration.ImplementationKind.Get,
                lambda indices, out: data,
                spec,
            )

    registry = registration.get_registry()
    _register_view("rigid-body", View)
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["rigid-body"])
    try:
        context = PhysicsContext()
        repeated = ["/World/B", "/World/A", "/World/B"]
        np.testing.assert_allclose(
            context.read(repeated, "physics:velocity").numpy(),
            [[4, 5, 6], [1, 2, 3], [4, 5, 6]],
        )
        np.testing.assert_allclose(
            context.read(repeated, "physics:angularVelocity").numpy(),
            np.degrees([[0.4, 0.5, 0.6], [0.1, 0.2, 0.3], [0.4, 0.5, 0.6]]),
            rtol=1e-5,
        )
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")


def test_scoped_names_select_their_entity(engine: None) -> None:
    """Read the same operation name from the articulation and rigid-body views of one prim through scoped names.

    Args:
        engine: Active mock physics engine.
    """

    def view_type(value: float, width: int) -> type[physics_manager.EntityView]:
        class View(physics_manager.EntityView):
            def __init__(self, paths: list[str]) -> None:
                super().__init__(paths)
                self.count = len(paths)
                shape = [self.count, width]
                spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=shape, device="cpu")
                data = np.full(shape, value, dtype=np.float32)
                self._register_implementation(
                    "masses",
                    registration.ImplementationKind.Get,
                    lambda indices, out: data,
                    spec,
                )

        return View

    registry = registration.get_registry()
    _register_view("articulation", view_type(1.0, 3))
    _register_view("rigid-body", view_type(2.0, 1))
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["articulation", "rigid-body"])
    try:
        context = PhysicsContext()
        np.testing.assert_array_equal(context.read(_PATHS, "articulation:masses").numpy(), np.ones((2, 3)))
        np.testing.assert_array_equal(context.read(_PATHS, "rigid-body:masses").numpy(), np.full((2, 1), 2.0))
        # An unscoped name takes the first entity type that serves it.
        np.testing.assert_array_equal(context.read(_PATHS, "masses").numpy(), np.ones((2, 3)))
    finally:
        registry.unregister_entity(_ENGINE, "rigid-body")
        registry.unregister_entity(_ENGINE, "articulation")


def test_masked_update_pairs_every_selected_entity(engine: None) -> None:
    """Refuse one masked row for several articulations, since a mask pairs each element of each entity with a flag.

    Args:
        engine: Active mock physics engine.
    """
    positions = np.array([[1, 2], [3, 4]], dtype=np.float32)

    class View(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths, resolved_prim_paths=paths)
            self.count = len(paths)
            spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=[self.count, 2], device="cpu")
            self._register_implementation(
                "dof-positions",
                registration.ImplementationKind.Get,
                lambda indices, out: positions,
                spec,
            )
            self._register_implementation(
                "dof-positions",
                registration.ImplementationKind.Set,
                lambda data, indices: positions.__setitem__(slice(None), wp.from_dlpack(data).numpy()),
                spec,
            )

    registry = registration.get_registry()
    _register_view("articulation", View)
    registry.register_entity_type_resolver(_ENGINE, lambda paths: ["articulation"])
    try:
        context = PhysicsContext()
        with pytest.raises(StatusError) as error:
            context.write(
                _PATHS,
                "articulation:dof-positions:masked",
                np.array([[[9, 1], [0, 0]]], np.float32),
            )
        assert error.value.code == StatusCode.INVALID_ARGUMENT
        np.testing.assert_array_equal(positions, [[1, 2], [3, 4]])
        context.write(
            _PATHS,
            "articulation:dof-positions:masked",
            np.array([[[9, 1], [0, 0]]] * 2, np.float32),
        )
        np.testing.assert_array_equal(positions, [[9, 2], [9, 4]])
    finally:
        registry.unregister_entity(_ENGINE, "articulation")


_UNPUBLISHED_TOPOLOGY = [
    "articulation:dof-paths",
    "articulation:dof-types",
    "articulation:joint-paths",
    "articulation:joint-types",
    "articulation:link-paths",
]


def test_unpublished_topology_of_simulated_articulations_is_refused(
    engine: None,
) -> None:
    """Refuse articulation topology that the engine does not publish, but only for articulations it simulates.

    Args:
        engine: Active mock physics engine.
    """
    simulated = "/World/A"

    class View(physics_manager.EntityView):
        def __init__(self, paths: list[str]) -> None:
            super().__init__(paths, resolved_prim_paths=paths)
            self.count = len(paths)
            self._register_metadata("dof-names", lambda: ["joint_0"])

    registry = registration.get_registry()
    _register_view("articulation", View)
    registry.register_entity_type_resolver(
        _ENGINE,
        lambda paths: ["articulation"] if paths == [simulated] or paths == _PATHS else ["body"],
    )
    try:
        context = PhysicsContext()
        assert context.read(_PATHS, "articulation:dof-names") == [["joint_0"]] * 2
        for attribute in _UNPUBLISHED_TOPOLOGY:
            # A selection that mixes a simulated articulation with other prims is refused as a whole.
            for paths, time in (
                ([simulated], None),
                (_PATHS, None),
                ([simulated], 0),
                (["/World/B", simulated], None),
            ):
                with pytest.raises(StatusError) as refused:
                    context.read(paths, attribute, time=time)
                assert refused.value.code == StatusCode.NOT_SUPPORTED
                assert dict(refused.value.details).get("physics_owned")
                # No state of a run serves it: the refusal is of the read's form, not of the engine's data.
                assert dict(refused.value.details).get("read_form")
            with pytest.raises(StatusError) as batched:
                context.read_batch([simulated], [attribute])
            assert batched.value.code == StatusCode.NOT_SUPPORTED
            assert dict(batched.value.details).get("physics_owned")
            assert dict(batched.value.details).get("read_form")
            # A prim that physics does not simulate as an articulation is left to the stage.
            with pytest.raises(StatusError) as absent:
                context.read(["/World/B"], attribute)
            assert "absent" in absent.value.details and "physics_owned" not in dict(absent.value.details)
    finally:
        registry.unregister_entity(_ENGINE, "articulation")
