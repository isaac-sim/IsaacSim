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

"""Serve a local context's data from the engine, the stage or the published state, as a PhysX run allows."""

from __future__ import annotations

import threading
import time
from collections.abc import Callable, Generator, Iterator
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.simulation import (
    PythonParticipant,
    RationalRate,
    SimulationState,
    SimulationViewContext,
    StatusCode,
    StatusError,
    make_simulation,
)
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Light" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
    double size = 0.5
    double3 xformOp:translate = (3, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Points "Points"
{
    point3f[] points = [(0, 0, 0), (1, 0, 0)]
    vector3f[] velocities = [(1, 2, 3), (4, 5, 6)]
    vector3f[] accelerations = [(0, 0, -1), (0, 0, -1)]
    float[] widths = [0.1, 0.1]
}
def Xform "A"
{
    float weight = 1
    float[] weights = [4, 5, 6]
    double3 offset = (4, 5, 6)
    float2[] pairs = [(5, 6), (7, 8)]
    int count = 7
    token label = "a"
    double3 xformOp:translate = (0, 5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "B"
{
    float weight = 2
    float[] weights = [1, 2, 3]
    double3 offset = (1, 2, 3)
    float2[] pairs = [(1, 2), (3, 4)]
    int count = 4
    token label = "b"
    double3 xformOp:translate = (0, 6, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

_VELOCITY = np.array([[1.0, 2.0, 3.0]], np.float32)


@pytest.fixture
def context() -> Iterator[LocalContext]:
    """Simulate the scene's stage through a local context that owns it.

    Yields:
        The context, in its simulation phase.

    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    yield context
    context.close()


def _wait_for(condition: Callable[[], bool], timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    return condition()


def _is_running_refusal(error: StatusError) -> bool:
    return error.code == StatusCode.PRECONDITION_FAILED and bool(dict(error.details).get("simulation_running"))


def test_with_nothing_running_the_context_uses_the_engine_and_reads_published_data_at_a_time(
    context: LocalContext,
) -> None:
    """Read engine data directly while paused, file engine writes for physics' next step, and read published data."""
    with make_simulation(context.stage_id) as simulation:
        with pytest.raises(StatusError) as unfixed:
            context.read("/__sp", "__sp:timeZeroOrdinal")
        assert unfixed.value.code == StatusCode.OUT_OF_RANGE
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(100_000_000)
        ordinal = context.read("/__sp", "__sp:timeZeroOrdinal").numpy()
        assert ordinal.size == 1
        # At a time, a batch reads the progression values as read() does.
        names = ["__sp:timeZeroOrdinal", "__sp:roleCount"]
        expected = [context.read("/__sp", name).numpy() for name in names]
        for column, single in zip(context.read_batch(["/__sp"], names, 100_000_000), expected, strict=True):
            np.testing.assert_array_equal(column.numpy(), single)

        # The body fell for 0.1 s, so the engine reports a downward velocity.
        falling = context.read("/Cube", "physics:velocity").numpy()
        assert falling[0, 2] < 0.0
        # A write while paused is a command physics applies before its next step: until then the engine holds the old
        # velocity.
        context.write("/Cube", "physics:velocity", _VELOCITY)
        np.testing.assert_array_equal(context.read("/Cube", "physics:velocity").numpy(), falling)

        # A published matrix has the stage's layout, as a direct read does.
        matrix = context.read("/Cube", "omni:fabric:worldMatrix", 100_000_000).numpy()
        assert matrix.shape == context.read("/Cube", "omni:fabric:worldMatrix").numpy().shape
        assert 1.9 < matrix.ravel()[14] < 2.0
        values, timestamps = context.read_with_timestamps("/Cube", "omni:fabric:worldMatrix")
        np.testing.assert_allclose(values.numpy(), matrix)
        assert list(timestamps) == [100_000_000]
        # Physics' next step applies the write.
        simulation.step(20_000_000)
        np.testing.assert_allclose(context.read("/Cube", "physics:velocity").numpy()[0, :2], _VELOCITY[0, :2])
        simulation.stop()


def test_a_run_in_progress_serves_published_data_and_engine_data_from_the_engine(context: LocalContext) -> None:
    """Serve poses while the run plays, read engine velocities and masses from the engine, and file writes of them.

    A write during the run is a command that physics applies before its next step.
    """
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(50_000_000)
        simulation.play()
        try:
            assert simulation.state == SimulationState.RUNNING
            # The progression values come from the simulation in a batch too.
            np.testing.assert_array_equal(
                context.read_batch(["/__sp"], ["__sp:timeZeroOrdinal"])[0].numpy(),
                context.read("/__sp", "__sp:timeZeroOrdinal").numpy(),
            )
            assert context.read("/Cube", "rigid-body:transforms").numpy().shape == (1, 7)
            assert context.read_batch(["/Cube", "/Light"], ["rigid-body:transforms"])[0].numpy().shape == (2, 7)
            assert context.read_with_timestamps("/Cube", "rigid-body:transforms")[0].numpy().shape == (1, 7)
            assert context.read("/Cube", "size").numpy().tolist() == [[1.0]]
            table = context.read_attributes(["/Cube", "/A"], ["size"])
            assert table.paths == ["/Cube", "/A"]
            assert table.columns[0].rows[0].numpy().tolist() == [1.0]
            # Engine data, which the run does not publish, comes from the engine's state after its last step: alone,
            # as one engine read of a group, or as a table at the engine's data time.
            assert context.read("/Cube", "physics:velocity").numpy().shape == (1, 3)
            assert context.read("/Cube", "rigid-body:masses").numpy().ravel().tolist() == [1.0]
            assert float(context.read("/Light", "rigid-body:inv-masses").numpy().item()) > 0.0
            assert context.read_batch(["/Cube"], ["physics:velocity"])[0].numpy().shape == (1, 3)
            (velocities,) = context.read_attributes(["/Cube", "/Light"], ["physics:velocity"]).columns
            assert [row.numpy().shape for row in velocities.rows] == [(3,), (3,)]
            # A group of stage and engine data, and engine data with publication times, are still refused.
            for call in (
                lambda: context.read_batch(["/Cube"], ["size", "physics:velocity"]),
                lambda: context.read_attributes(["/Cube"], ["physics:velocity", "size"]),
                lambda: context.read_with_timestamps("/Cube", "physics:velocity"),
            ):
                with pytest.raises(StatusError) as refused:
                    call()
                assert _is_running_refusal(refused.value), refused.value
            # Engine data written during the run is a command that physics applies before its next step, alone or in a
            # batch; gravity acts along z only, so the horizontal velocity stays as written.
            context.write("/Cube", "physics:velocity", _VELOCITY)
            context.write_batch([(["/Light"], "physics:velocity", _VELOCITY)])
            # A stage attribute written during the run is input to its next step.
            context.write("/Cube", "size", np.array([3.0]))
        finally:
            simulation.pause()
        assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
        # The run may pause before it takes a step after the writes, so take one.
        simulation.step(20_000_000)
        for body in ("/Cube", "/Light"):
            np.testing.assert_allclose(
                context.read(body, "physics:velocity").numpy()[0, :2],
                _VELOCITY[0, :2],
                rtol=1e-5,
            )
        assert context.read("/Cube", "size").numpy().tolist() == [[3.0]]
        simulation.stop()


def test_reads_during_a_run_from_several_threads_read_poses_published_and_velocities_from_the_engine(
    context: LocalContext,
) -> None:
    """Read from several threads while the run plays: poses from the published state, velocities from the engine."""
    failures: list[BaseException] = []
    counts = {"poses": 0, "velocities": 0}
    lock = threading.Lock()

    def read() -> None:
        try:
            for _ in range(200):
                assert context.read("/Cube", "rigid-body:transforms").numpy().shape == (1, 7)
                assert context.read("/Cube", "physics:velocity").numpy().shape == (1, 3)
                with lock:
                    counts["poses"] += 1
                    counts["velocities"] += 1
        except BaseException as failure:  # noqa: BLE001 - reported by the test thread
            failures.append(failure)

    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(20_000_000)
        simulation.play()
        try:
            readers = [threading.Thread(target=read) for _ in range(2)]
            for reader in readers:
                reader.start()
            for reader in readers:
                reader.join(timeout=120)
            assert not any(reader.is_alive() for reader in readers)
        finally:
            simulation.stop()
    assert not failures, failures
    assert counts == {"poses": 400, "velocities": 400}


def test_without_published_transforms_poses_come_only_from_the_engine(context: LocalContext) -> None:
    """Read the engine's poses in a run whose physics publishes no transforms, and refuse them where it finds no body.

    PhysX attaches to one stage per process, so the stage of a second simulation, which runs without physics, shows that
    engine poses are read only for the stage the physics participant attached to.
    """
    heights: list[float] = []
    timed: list[StatusError] = []
    failures: list[BaseException] = []

    def task(_data: Any) -> Generator[None, None, None]:
        previous = None
        while True:
            try:
                heights.append(float(context.read("/Cube", "rigid-body:transforms").numpy()[0, 2]))
                # Inside an activation too, the published state has no pose at a time.
                if previous is not None and not timed:
                    with pytest.raises(StatusError) as missing:
                        context.read("/Cube", "rigid-body:transforms", previous)
                    timed.append(missing.value)
                previous = participant.activation.time
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                failures.append(error)
            yield

    def idle(_data: Any) -> Generator[None, None, None]:
        while True:
            yield

    def absent(error: StatusError) -> bool:
        # Engine data has no published value at a time, nor a publication time.
        return error.code == StatusCode.NOT_SUPPORTED and "engine data" in str(error)

    other = LocalContext()
    other.create_from_string(_SCENE)
    other.finalize()
    config = PhysicsConfig()
    config.publish_transforms = False
    participant = PythonParticipant(task, rate=RationalRate(60))
    try:
        with (
            make_simulation(context.stage_id) as simulation,
            make_simulation(other.stage_id) as other_simulation,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(config), position=1)
            simulation.attach_participant("task", participant, position=2)
            other_simulation.create()
            other_simulation.attach_participant("task", PythonParticipant(idle, rate=RationalRate(60)), position=1)
            other_simulation.step_to(20_000_000)
            simulation.step_to(100_000_000)
            # The stage keeps the authored pose, while the engine's body has fallen from it.
            assert context.read("/Cube", "omni:xform").numpy().ravel()[14] == pytest.approx(2.0)
            paused = float(context.read("/Cube", "rigid-body:transforms").numpy()[0, 2])
            assert paused < 2.0
            assert len(heights) >= 5 and heights[-1] < heights[1] < 2.0, heights
            # The run published no pose, as it publishes no engine data, so the published state has none at any time.
            for call in (
                lambda: context.read("/Cube", "rigid-body:transforms", 100_000_000),
                lambda: context.read_batch(["/Cube", "/Light"], ["rigid-body:transforms"], 100_000_000),
                lambda: context.read_with_timestamps("/Cube", "rigid-body:transforms"),
            ):
                with pytest.raises(StatusError) as missing:
                    call()
                assert absent(missing.value), missing.value
            assert timed and absent(timed[0]), (timed, failures)
            # A table at a time has the published stage attributes, and refuses the poses.
            (sizes,) = context.read_attributes(["/Cube", "/Light"], ["size"], 100_000_000).columns
            assert [row.numpy().tolist() for row in sizes.rows] == [[1.0], [0.5]]
            with pytest.raises(StatusError) as table:
                context.read_attributes(["/Cube", "/Light"], ["size", "rigid-body:transforms"], 100_000_000)
            assert absent(table.value), table.value

            simulation.play()
            other_simulation.play()
            try:
                stepped = len(heights)
                # Outside the activations, the poses come from the engine too, as a copy of its state.
                assert _wait_for(lambda: float(context.read("/Cube", "rigid-body:transforms").numpy()[0, 2]) < paused)
                assert context.read_columns("/Cube", "rigid-body:transforms", [0, 1]).numpy().shape == (1, 2)
                (poses,) = context.read_batch(["/Cube", "/Light"], ["rigid-body:transforms"])
                assert poses.numpy().shape == (2, 7)
                (rows,) = context.read_attributes(["/Cube", "/Light"], ["rigid-body:transforms"]).columns
                assert [row.numpy().shape for row in rows.rows] == [(7,), (7,)]
                for call in (
                    # A prim physics does not simulate has no engine pose, and the stage's is never taken for one.
                    lambda: context.read(["/A", "/Cube"], "rigid-body:transforms"),
                    lambda: context.read(["/Cube", "/A"], "rigid-body:transforms"),
                    # A group physics serves for part of the selection only, as a single read of it is.
                    lambda: context.read_batch(["/Cube", "/A"], ["physics:velocity"]),
                    lambda: context.read_attributes(["/Cube", "/A"], ["physics:velocity"]),
                    lambda: context.read_batch(["/Cube", "/Light"], ["size", "rigid-body:transforms"]),
                    lambda: context.read_attributes(["/Cube", "/Light"], ["size", "rigid-body:transforms"]),
                    lambda: context.read_with_timestamps("/Cube", "rigid-body:transforms"),
                ):
                    with pytest.raises(StatusError) as refused:
                        call()
                    assert _is_running_refusal(refused.value), refused.value
                # The other stage's run still derives its poses from the transforms its stage keeps.
                assert other_simulation.state == SimulationState.RUNNING
                assert other.read("/Cube", "rigid-body:transforms").numpy().ravel()[2] == pytest.approx(2.0)
                _, other_poses = other.read_batch(["/Cube", "/Light"], ["size", "rigid-body:transforms"])
                assert other_poses.numpy()[:, 2].tolist() == pytest.approx([2.0, 2.0])
                # A table refuses derived poses, which are read on their own.
                with pytest.raises(StatusError) as derived:
                    other.read_attributes(["/Cube", "/Light"], ["size", "rigid-body:transforms"])
                assert derived.value.code == StatusCode.NOT_SUPPORTED, derived.value
                assert "'rigid-body:transforms' is derived" in str(derived.value), derived.value
                # Activations during the run still read the engine.
                assert _wait_for(lambda: len(heights) >= stepped + 5)
            finally:
                other_simulation.stop()
                simulation.pause()
            assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
            assert not failures, failures
            assert heights[-1] < heights[stepped - 1]
            assert float(context.read("/Cube", "rigid-body:transforms").numpy()[0, 2]) < paused
            simulation.stop()
    finally:
        other.close()


def test_participants_read_the_engine_at_their_step(context: LocalContext) -> None:
    """Read engine velocities through the context inside a host-driven participant and an application view."""
    task_velocities: list[float] = []
    view_velocities: list[float] = []

    def task(_data: Any) -> Generator[None, None, None]:
        while True:
            task_velocities.append(float(context.read("/Cube", "physics:velocity").numpy()[0, 2]))
            yield

    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.attach_participant("task", PythonParticipant(task, rate=RationalRate(60)), position=2)
        simulation.attach_participant("viewer", position=3)
        view = simulation.bind_view(SimulationViewContext("viewer", rate=RationalRate(60)))
        errors: list[BaseException] = []

        def run_view() -> None:
            try:
                while view.step():
                    view_velocities.append(float(context.read("/Cube", "physics:velocity").numpy()[0, 2]))
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                errors.append(error)

        viewer = threading.Thread(target=run_view)
        viewer.start()
        try:
            simulation.play()
            assert _wait_for(lambda: len(task_velocities) >= 5 and len(view_velocities) >= 5)
        finally:
            simulation.stop()
            viewer.join(timeout=30)
    assert not errors, errors
    # Each activation sees the engine at its step: the body keeps falling faster.
    for velocities in (task_velocities, view_velocities):
        assert velocities[4] < velocities[1] < 0.0, velocities


def test_values_have_one_shape_whether_read_directly_while_running_or_at_a_time(context: LocalContext) -> None:
    """Read scalars, arrays, tuples, matrices and tokens with the same shape from every source, for any selection."""
    attributes = ["weight", "weights", "offset", "pairs", "count", "label", "omni:xform", "usd-prim-type"]
    selections = [["/B"], ["/A", "/B"], ["/B", "/A", "/B"]]

    def read_all(time: int | None = None) -> dict[tuple[str, ...], dict[str, Any]]:
        def describe(values: Any) -> Any:
            if hasattr(values, "numpy"):
                array = values.numpy()
                return (array.shape, array.tolist())
            return list(values)

        return {
            tuple(paths): {name: describe(context.read(paths, name, time)) for name in attributes}
            for paths in selections
        }

    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(50_000_000)
        direct = read_all()
        timed = read_all(50_000_000)
        simulation.play()
        try:
            running = read_all()
        finally:
            simulation.stop()
    assert timed == direct
    assert running == direct


def test_mass_properties_come_from_the_engine_paused_and_while_running(context: LocalContext) -> None:
    """Read the engine's mass of a body without an authored mass while paused, and the same during a run."""
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(20_000_000)
        # The engine derives the mass from the collider's volume, 0.5^3 at the default density.
        mass = float(context.read("/Light", "rigid-body:masses").numpy().item())
        assert mass > 0.0
        simulation.play()
        try:
            assert float(context.read("/Light", "rigid-body:masses").numpy().item()) == pytest.approx(mass)
            assert float(context.read("/Light", "rigid-body:inv-masses").numpy().item()) == pytest.approx(1.0 / mass)
            # PhysX serves no density for a body without an authored one; during a run, that is refused rather than
            # taken from the stage, as the engine's values could differ from it.
            with pytest.raises(StatusError) as refused:
                context.read("/Light", "rigid-body:densities")
            assert _is_running_refusal(refused.value), refused.value
        finally:
            simulation.stop()


def test_writes_at_a_time_are_refused_with_physics_attached(context: LocalContext) -> None:
    """Refuse stage attributes, engine data and poses written at a time, before any other check, with nothing stored.

    A context's caller has no participant identity, so it sets no time; the refusal comes before the run's own refusal
    of a velocity that physics computes.
    """
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(20_000_000)
        target = 60_000_000
        placed = np.array([[5.0, 6.0, 7.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
        for call in (
            lambda: context.write_batch([(["/A"], "weight", np.array([9.0], np.float32))], time=target),
            lambda: context.write("/Cube", "physics:velocity", _VELOCITY, target),
            lambda: context.write("/Cube", "rigid-body:transforms", placed, target),
            lambda: context.write("/B", "rigid-body:transforms", placed, target),
            lambda: context.write_batch(
                [(["/A"], "rigid-body:transforms", placed), (["/A"], "weight", np.array([9.0], np.float32))],
                time=target,
            ),
        ):
            with pytest.raises(StatusError) as refused:
                call()
            assert refused.value.code == StatusCode.INVALID_ARGUMENT, refused.value
        simulation.step_to(100_000_000)
        assert context.read("/A", "weight").numpy().tolist() == [[1.0]]
        _, timestamps = context.read_with_timestamps("/A", "weight")
        assert list(timestamps) == [0]
        simulation.stop()


def test_a_velocity_written_before_the_first_start_moves_the_body_at_the_first_step() -> None:
    """Write a rigid body's velocity without a time before the first start, through a context.

    The write is host code's untimed write, which authors the stage at once, so PhysX initializes from it and the body
    moves at the first step.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            before = context.read("/Cube", "rigid-body:transforms").numpy().ravel()
            velocity = np.array([[2.0, 0.0, 0.0]], np.float32)
            context.write(["/Cube"], "physics:velocity", velocity)
            np.testing.assert_allclose(context.read("/Cube", "physics:velocity").numpy(), velocity)
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(100_000_000)
            after = context.read("/Cube", "rigid-body:transforms").numpy().ravel()
            # 0.1 s at 2 m/s along x, with no force along x.
            assert after[0] - before[0] == pytest.approx(0.2, abs=0.02), (before, after)
            simulation.stop()
    finally:
        context.close()


def test_a_write_before_the_first_start_that_only_some_prims_have_or_engine_data_they_lack_is_refused() -> None:
    """Write, before the first start with PhysX loaded, an attribute only some selected prims have, or engine data.

    Each is decided on the whole selection: refused whole with host code's refusal of a missing attribute with PhysX
    loaded but not attached, NOT_FOUND, whatever the value kind and the order of the prims, and the stage is unchanged.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            write = context.write
            two_arrays = (np.zeros((1, 3), np.float32), np.zeros((1, 2), np.float32))
            cases = [
                (["/Cube"], "articulation:dof-positions:masked", "hello"),
                (["/Cube"], "velocities", "hello"),
                (["/Cube"], "velocities", two_arrays),
                (["/Points", "/A"], "weight", np.array([[7.0], [8.0]], np.float32)),
                (["/A", "/Points"], "weight", np.array([[7.0], [8.0]], np.float32)),
                (["/A", "/Points"], "label", ["x", "y"]),
            ]
            for paths, name, values in cases:
                with pytest.raises(StatusError) as refused:
                    write(paths, name, values)
                assert refused.value.code == StatusCode.NOT_FOUND, (paths, name, str(refused.value))
            assert context.read("/A", "weight").numpy().ravel().tolist() == [1.0]
            assert context.read("/A", "label") == ["a"]
            for path, name in [
                ("/Cube", "articulation:dof-positions:masked"),
                ("/Cube", "velocities"),
                ("/Points", "weight"),
                ("/Points", "label"),
            ]:
                with pytest.raises(StatusError):
                    context.read(path, name)
            simulation.stop()
    finally:
        context.close()


def test_reads_while_the_simulation_closes_use_the_stage_afterwards(context: LocalContext) -> None:
    """Read from another thread while the simulation closes: reads wait for the close, then use the stage."""
    failures: list[BaseException] = []
    reads = {"count": 0}
    stop = threading.Event()

    def read() -> None:
        try:
            while not stop.is_set():
                context.read("/A", "weight")
                reads["count"] += 1
        except BaseException as failure:  # noqa: BLE001 - reported by the test thread
            failures.append(failure)

    simulation = make_simulation(context.stage_id)
    simulation.create()
    simulation.attach_participant("physics", make_physics(), position=1)
    simulation.step_to(20_000_000)
    reader = threading.Thread(target=read)
    reader.start()
    try:
        assert _wait_for(lambda: reads["count"] > 10)
        simulation.close()
        after = reads["count"]
        assert _wait_for(lambda: reads["count"] > after + 10)
    finally:
        stop.set()
        reader.join(timeout=30)
    assert not failures, failures


def test_reads_that_start_before_play_follow_the_run(context: LocalContext) -> None:
    """Read from a thread that starts before play: stage and engine data read throughout, and physics steps."""
    failures: list[BaseException] = []
    started = threading.Barrier(2)
    stop = threading.Event()
    counts = {"velocities": 0}
    lock = threading.Lock()

    def read() -> None:
        started.wait()
        try:
            while not stop.is_set():
                assert context.read("/A", "weight").numpy().tolist() == [[1.0]]
                assert context.read("/Cube", "physics:velocity").numpy().shape == (1, 3)
                with lock:
                    counts["velocities"] += 1
        except BaseException as failure:  # noqa: BLE001 - reported by the test thread
            failures.append(failure)

    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(20_000_000)
        readers = [threading.Thread(target=read)]
        for reader in readers:
            reader.start()
        started.wait()
        try:
            assert _wait_for(lambda: counts["velocities"] > 0)
            simulation.play()
            before = counts["velocities"]
            start = simulation.current_time
            assert _wait_for(lambda: counts["velocities"] > before + 10 and simulation.current_time > start)
        finally:
            stop.set()
            for reader in readers:
                reader.join(timeout=60)
            simulation.stop()
    assert not failures, failures


def test_unscoped_engine_names_are_stage_attributes_of_prims_physics_does_not_simulate(context: LocalContext) -> None:
    """Read and write the `velocities` of points in every state, though the engine catalogs list the same name.

    The catalogs list unscoped names such as `velocities` and `accelerations` for rigid bodies, which USD point-based
    schemas use too. They are engine data only on the prims physics simulates.
    """

    def exercise(written: float) -> None:
        values = np.array([[[written, 0.0, 0.0], [0.0, written, 0.0]]], np.float32)
        context.write("/Points", "velocities", values)

    velocities = np.array([[[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]], np.float32)
    np.testing.assert_allclose(context.read("/Points", "velocities").numpy(), velocities)
    np.testing.assert_allclose(context.read("/Points", "accelerations").numpy().ravel(), [0, 0, -1, 0, 0, -1])
    exercise(7.0)
    np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [7, 0, 0, 0, 7, 0])
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(20_000_000)
        # Paused: the stage holds the points' values; the write is input to the run's next step.
        np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [7, 0, 0, 0, 7, 0])
        exercise(8.0)
        simulation.step(20_000_000)
        np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [8, 0, 0, 0, 8, 0])
        simulation.play()
        try:
            assert simulation.state == SimulationState.RUNNING
            # Running: the published points' values are served and writes are queued, while a rigid body's
            # accelerations are engine data that the run does not publish, read from the engine.
            np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [8, 0, 0, 0, 8, 0])
            np.testing.assert_allclose(context.read("/Points", "accelerations").numpy().ravel(), [0, 0, -1, 0, 0, -1])
            exercise(9.0)
            assert context.read("/Cube", "accelerations").numpy().shape == (1, 6)
        finally:
            simulation.pause()
        assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
        simulation.step(20_000_000)
        np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [9, 0, 0, 0, 9, 0])
        simulation.stop()


_BODY_TYPES_SCENE = (
    SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Mesh "MeshBody" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI",
                                           "PhysicsMeshCollisionAPI"])
{
    float physics:mass = 1
    token physics:approximation = "convexHull"
    int[] faceVertexCounts = [4, 4, 4, 4, 4, 4]
    int[] faceVertexIndices = [0, 1, 3, 2, 4, 6, 7, 5, 0, 4, 5, 1, 2, 3, 7, 6, 0, 2, 6, 4, 1, 5, 7, 3]
    point3f[] points = [(-0.5, -0.5, -0.5), (0.5, -0.5, -0.5), (-0.5, 0.5, -0.5), (0.5, 0.5, -0.5),
                        (-0.5, -0.5, 0.5), (0.5, -0.5, 0.5), (-0.5, 0.5, 0.5), (0.5, 0.5, 0.5)]
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Points "Points"
{
    point3f[] points = [(0, 0, 0)]
    vector3f[] velocities = [(1, 2, 3)]
    vector3f[] accelerations = [(0, 0, 1)]
}
def Xform "Held"
{
    custom float[] velocities = [1, 2, 3]
}
def Cube "HeldBody" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])
{
    double size = 0.2
    custom float[] velocities = [4, 4, 4]
    double3 xformOp:translate = (5, 0, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    custom float[] velocities = [1, 2, 3]
    double3 xformOp:translate = (0, 5, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "base" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
    }
    def Cube "arm" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        double3 xformOp:translate = (0, 0, 0.5)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "rootJoint"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "hinge"
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/arm>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, 0, -0.5)
    }
}
"""
)


def test_unscoped_engine_names_follow_each_selected_prim() -> None:
    """Treat an unscoped name as engine data on entities whose catalog lists it, and as stage data on other prims.

    A mesh that physics simulates as a rigid body declares `velocities` and `accelerations` through its type, as points
    do, yet the rigid-body catalog lists them, so they are the engine's. The articulation catalog lists neither, so an
    articulation root and a transform that hold a custom `velocities` attribute keep it as stage data in every state.
    Outside a run, a rigid body's held `velocities` that physics does not serve is read from and written to the stage.
    """
    context = LocalContext()
    context.create_from_string(_BODY_TYPES_SCENE)
    context.finalize()
    try:
        # Before the first step, held attributes are written to the stage.
        context.write("/Robot", "velocities", np.array([[4.0, 5.0, 6.0]], np.float32))
        np.testing.assert_allclose(context.read("/Robot", "velocities").numpy().ravel(), [4, 5, 6])
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20_000_000)
            # Paused: the body's velocities and accelerations come from the engine, as 6-vectors; held attributes from
            # the stage.
            assert context.read("/MeshBody", "velocities").numpy().shape == (1, 6)
            assert context.read("/MeshBody", "accelerations").numpy().shape == (1, 6)
            assert context.read("/Robot/base", "velocities").numpy().shape == (1, 6)
            np.testing.assert_allclose(context.read("/Held", "velocities").numpy().ravel(), [1, 2, 3])
            np.testing.assert_allclose(context.read("/Robot", "velocities").numpy().ravel(), [4, 5, 6])
            # After the first start a stage write is input to the run's next step.
            context.write("/Held", "velocities", np.array([[4.0, 5.0, 6.0]], np.float32))
            simulation.step(20_000_000)
            np.testing.assert_allclose(context.read("/Held", "velocities").numpy().ravel(), [4, 5, 6])
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING
                # The body's velocities and accelerations come from the engine.
                assert context.read("/MeshBody", "velocities").numpy().shape == (1, 6)
                assert context.read("/MeshBody", "accelerations").numpy().shape == (1, 6)
                assert context.read("/Robot/base", "velocities").numpy().shape == (1, 6)
                for call in (
                    # A selection of a body and points is engine data that physics does not take, nor the stage
                    # during a run.
                    lambda: context.write(["/Points", "/MeshBody"], "velocities", np.zeros((2, 6), np.float32)),
                    # A batch of stage attributes and engine data writes none of its columns.
                    lambda: context.write_batch(
                        [
                            (["/Points"], "velocities", np.array([[9.0, 9.0, 9.0]], np.float32)),
                            (["/MeshBody"], "velocities", np.zeros((1, 6), np.float32)),
                        ]
                    ),
                    # A selection that mixes a body with points, or with the articulation root, is engine data too,
                    # which physics does not read as one.
                    lambda: context.read(["/Points", "/MeshBody"], "velocities"),
                    lambda: context.read(["/Robot", "/Robot/base"], "velocities"),
                ):
                    with pytest.raises(StatusError) as refused:
                        call()
                    assert _is_running_refusal(refused.value), refused.value
                # Held attributes and the points' velocities and accelerations are served while running.
                np.testing.assert_allclose(context.read("/Held", "velocities").numpy().ravel(), [4, 5, 6])
                np.testing.assert_allclose(context.read("/Robot", "velocities").numpy().ravel(), [4, 5, 6])
                np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [1, 2, 3])
                np.testing.assert_allclose(context.read("/Points", "accelerations").numpy().ravel(), [0, 0, 1])
                # The body's velocities are a command that physics applies before its next step.
                context.write("/MeshBody", "velocities", np.zeros((1, 6), np.float32))
                # Held attributes are written while running, one at a time or as one batch. The batch waits for the
                # single write to land, as two writes of one attribute in one step's input conflict.
                context.write("/Robot", "velocities", np.array([[7.0, 8.0, 9.0]], np.float32))
                assert _wait_for(lambda: np.allclose(context.read("/Robot", "velocities").numpy().ravel(), [7, 8, 9]))
                context.write_batch(
                    [
                        (["/Robot"], "velocities", np.array([[1.0, 1.0, 1.0]], np.float32)),
                        (["/Held"], "velocities", np.array([[2.0, 2.0, 2.0]], np.float32)),
                    ]
                )
                assert _wait_for(
                    lambda: np.allclose(context.read("/Robot", "velocities").numpy().ravel(), [1, 1, 1])
                    and np.allclose(context.read("/Held", "velocities").numpy().ravel(), [2, 2, 2])
                )
            finally:
                simulation.pause()
            assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
            # A write at a time is refused, engine data too.
            with pytest.raises(StatusError) as timed:
                context.write(
                    "/MeshBody",
                    "velocities",
                    np.zeros((1, 6), np.float32),
                    simulation.current_time + 1_000_000_000,
                )
            assert timed.value.code == StatusCode.INVALID_ARGUMENT
            # Nothing from the refused batch landed, even after another step.
            simulation.step(20_000_000)
            np.testing.assert_allclose(context.read("/Points", "velocities").numpy().ravel(), [1, 2, 3])
            simulation.stop()
    finally:
        context.close()


_ARTICULATION_PARENT_SCENE = (
    SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Rig"
{
    custom float[] masses = [7]
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "base" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {
            double size = 0.2
        }
        def Cube "arm" (prepend apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {
            double size = 0.2
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
        def PhysicsFixedJoint "rootJoint"
        {
            rel physics:body1 = </Rig/Robot/base>
        }
        def PhysicsRevoluteJoint "hinge"
        {
            rel physics:body0 = </Rig/Robot/base>
            rel physics:body1 = </Rig/Robot/arm>
            uniform token physics:axis = "X"
            point3f physics:localPos1 = (0, 0, -0.5)
        }
    }
}
"""
)


def test_a_parent_of_an_articulation_root_keeps_its_held_attribute_in_every_state() -> None:
    """Serve a parent's held ``masses`` from the stage in every state, as physics serves the articulation's at its root.

    The engine resolves the parent of one articulation root as an articulation, yet its view serves only the root's
    path, so a read of the parent reaches the stage while nothing runs, and a run in progress serves it too, while the
    root's masses come from the engine.
    """
    context = LocalContext()
    context.create_from_string(_ARTICULATION_PARENT_SCENE)
    context.finalize()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20_000_000)
            assert context.read("/Rig", "physics-entity-types") == [["articulation"]]
            np.testing.assert_allclose(context.read("/Rig", "masses").numpy().ravel(), [7])
            assert context.read("/Rig/Robot", "masses").numpy().shape == (1, 2)
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING
                np.testing.assert_allclose(context.read("/Rig", "masses").numpy().ravel(), [7])
                # The articulation's masses and the parent's entity types come from the engine.
                assert context.read("/Rig/Robot", "masses").numpy().shape == (1, 2)
                assert context.read("/Rig", "physics-entity-types") == [["articulation"]]
            finally:
                simulation.stop()
    finally:
        context.close()


def test_timestamped_reads_derive_poses_as_reads_at_a_time_do(context: LocalContext) -> None:
    """Read a rigid body's pose with its publication time, as a read at that time derives it."""
    with make_simulation(context.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("physics", make_physics(), position=1)
        simulation.step_to(100_000_000)
        at_time = context.read("/Cube", "rigid-body:transforms", 100_000_000).numpy()
        values, timestamps = context.read_with_timestamps("/Cube", "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), at_time)
        assert list(timestamps) == [100_000_000]
        values, timestamps = context.read_with_timestamps("/Cube", "rigid-body:transforms", 100_000_000)
        np.testing.assert_allclose(values.numpy(), at_time)
        assert list(timestamps) == [100_000_000]
        # Several bodies, one named twice, keep their order and pairing.
        selection = ["/Light", "/Cube", "/Light"]
        several = context.read(selection, "rigid-body:transforms", 100_000_000).numpy()
        assert several.shape == (3, 7)
        np.testing.assert_allclose(several[0], several[2])
        assert not np.allclose(several[0], several[1])
        values, timestamps = context.read_with_timestamps(selection, "rigid-body:transforms")
        np.testing.assert_allclose(values.numpy(), several)
        assert list(timestamps) == [100_000_000] * 3
        simulation.stop()


def test_engine_data_follows_the_stage_participants_engine_not_the_selected_one() -> None:
    """Classify by the engine of the physics participant on the stage, whatever engine the process selects.

    A rigid body that holds a custom `velocities` attribute keeps it as engine data by PhysX's rule and catalog, which a
    catalog-less engine selected for the process would leave to the stage. Engine writes are prepared and applied for
    the engine physics was bound to at attach: a write filed before the switch, and writes after it, single and batch,
    reach PhysX while the other engine stays selected through physics' drain, also for bodies no earlier call cached.
    """
    import isaacsim.physics.registration as registration
    from isaacsim.context.local import run_command_statistics
    from isaacsim.physics.manager import PhysicsManager

    context = LocalContext()
    context.create_from_string(_BODY_TYPES_SCENE)
    context.finalize()
    other = registration.register_simulation(registration.SimulationBackend(), "context-decisions-other")
    manager = PhysicsManager.get_instance()

    def statistics() -> dict[str, int]:
        return run_command_statistics(context.stage_id)

    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20_000_000)
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING
                # Filed before the switch, for a body no earlier call cached.
                context.write("/MeshBody", "physics:velocity", _VELOCITY)
                # Another engine, which lists no names, is selected for the process; PhysX still simulates this stage.
                assert manager.switch_physics_engine("context-decisions-other")
                for name in ("rigid-body:velocities", "velocities"):
                    with pytest.raises(StatusError) as refused:
                        context.read("/HeldBody", name)
                    assert _is_running_refusal(refused.value), (name, refused.value)
                # Writes after the switch, a single one and a batch, are prepared for PhysX, the bound engine.
                context.write("/HeldBody", "physics:velocity", _VELOCITY)
                context.write_batch(
                    [
                        (["/MeshBody"], "physics:angularVelocity", _VELOCITY),
                        (["/HeldBody"], "physics:angularVelocity", _VELOCITY),
                    ]
                )
                # A transform's held name stays its stage attribute.
                np.testing.assert_allclose(context.read("/Held", "velocities").numpy().ravel(), [1, 2, 3])
                # Physics drains the writes while the other engine stays selected.
                assert _wait_for(lambda: statistics()["applied"] >= 3 and statistics()["pending"] == 0), statistics()
            finally:
                assert manager.switch_physics_engine("physx")
                simulation.pause()
            assert _wait_for(lambda: simulation.state == SimulationState.PAUSED)
            assert statistics()["failed"] == 0, statistics()
            # PhysX took each write: the bodies move sideways as written, which gravity alone never does.
            for path in ("/MeshBody", "/HeldBody"):
                velocity = context.read(path, "physics:velocity").numpy()[0]
                assert velocity[0] > 0.5 and velocity[1] > 1.0, (path, velocity)
                assert np.linalg.norm(context.read(path, "physics:angularVelocity").numpy()) > 0.1, path
            simulation.stop()
    finally:
        registration.unregister_simulation(other)
        context.close()
