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

"""Test isaacsim.simulation over an in-memory OVStage stage, without Kit or physics."""

from __future__ import annotations

import gc
import threading
import time
from collections.abc import Callable, Iterator
from concurrent.futures import ThreadPoolExecutor

import isaacsim.common.exceptions as exceptions
import isaacsim.simulation as runtime
import numpy as np
import pytest
from isaacsim.common.interfaces import (
    IContext,
    IData,
    ISimulation,
    ISimulationView,
    PrimPaths,
    Query,
    SimulationState,
    SimulationTiming,
)
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.simulation import RationalRate
from isaacsim_test import SIMULATION_STAGE_HEADER, read_stored_column

_STAGES: list[UsdContext] = []
_CONTEXTS: list[LocalContext] = []


def new_stage() -> int:
    """Create an in-memory OVStage stage with an /Output prim.

    Returns:
        Open stage identifier.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Output", "Xform")
    _STAGES.append(stage)
    return stage.stage_id


def new_stage_with_two_prims() -> int:
    """Create an in-memory OVStage stage with /A and /B prims.

    Returns:
        Open stage identifier.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/A", "Xform")
    stage.define_prim("/B", "Xform")
    _STAGES.append(stage)
    return stage.stage_id


def context_of(stage_id: int) -> LocalContext:
    """Make a local context over an open stage, through which the owner reads and writes the simulation's data.

    Args:
        stage_id: Open stage identifier.

    Returns:
        The context, detached after the test, before its stage closes.
    """
    context = make_local_context(stage_id, Backend.OVSTAGE)
    _CONTEXTS.append(context)
    return context


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Detach the contexts and close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _CONTEXTS:
        _CONTEXTS.pop().close()
    while _STAGES:
        _STAGES.pop().close()


def test_views_are_data_contexts_and_simulations_are_not() -> None:
    """Verify views are contexts with bound data access, and a simulation handles the lifecycle only."""
    # Views are contexts that client APIs accept, with data access bound as methods; a simulation is neither.
    assert issubclass(runtime.SimulationView, IContext)
    assert not issubclass(runtime.Simulation, IContext)
    data_operations = [name for name in dir(IData) if not name.startswith("_")]
    assert "read_columns" in data_operations
    for name in data_operations:
        assert not hasattr(runtime.Simulation, name), name
        assert hasattr(runtime.SimulationView, name), name
    with runtime.make_simulation(new_stage()) as simulation:
        assert not isinstance(simulation, IContext)


def test_a_stage_has_one_simulation_until_it_is_closed() -> None:
    """Verify a second simulation over a stage is refused until the first one is closed or released."""
    stage_id = new_stage()
    first = runtime.make_simulation(stage_id)
    with pytest.raises(runtime.StatusError) as raised:
        runtime.make_simulation(stage_id)
    assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED
    # Invalid timeouts are reported as such, not as the stage's simulation.
    with pytest.raises(runtime.StatusError) as raised:
        runtime.make_simulation(stage_id, startup_timeout_ns=0)
    assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
    first.close()
    # The closed simulation is still referenced, but no longer holds the stage, so blocks of one after another work.
    for _ in range(2):
        with runtime.make_simulation(stage_id) as second:
            assert second.state == SimulationState.CREATED
    # A simulation released without close() releases the stage too.
    unclosed = runtime.make_simulation(stage_id)
    del unclosed
    gc.collect()
    runtime.make_simulation(stage_id).close()


def test_a_stage_outside_the_convention_has_no_simulation() -> None:
    """Refuse a simulation over a stage that is not Z-up in meters and kilograms, also one changed after it was made."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        stage.write("/", "usd-metadata:upAxis", ["Y"])
        with pytest.raises(exceptions.StatusError) as raised:
            runtime.make_simulation(stage.stage_id)
        assert raised.value.code == exceptions.StatusCode.INVALID_ARGUMENT
        assert f'OVStage stage {stage.stage_id} is not a simulation stage: it has upAxis = "Y"' in str(raised.value)
        stage.write("/", "usd-metadata:upAxis", ["Z"])
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
    finally:
        stage.close()


@pytest.mark.parametrize(
    ("options", "expect_record"),
    [({}, True), ({"record_stage_inputs": False}, False)],
    ids=["default", "opt-out"],
)
def test_stage_input_record_can_be_disabled(options: dict[str, bool], expect_record: bool) -> None:
    """Verify that seals write the stage input record by default and skip it when recording is disabled."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        stage.define_prim("/Output", "Xform")

        def publish(view: ISimulationView) -> Iterator[None]:
            for value in (1.0, 2.0):
                view.write("/Output", "value", np.array([value]))
                yield

        with runtime.make_simulation(stage.stage_id, **options) as simulation:
            simulation.create()
            simulation.attach_participant(
                "publisher",
                runtime.PythonParticipant(publish, rate=RationalRate(1)),
                position=1,
            )
            simulation.step(1)
            simulation.step_to(1_000_000_000)
            assert simulation.current_time == 1_000_000_000

        assert stage.read("/Output", "value").numpy().ravel().tolist() == [2.0]
        record = read_stored_column(stage.stage_pointer, "/_IsaacSimStageInputs", "_isaacsim:stageInputWatermarks")
        assert (record is not None) == expect_record
    finally:
        stage.close()


def test_view_binding_rejects_duplicates_and_unknown_participants() -> None:
    """Verify view binding errors, closed views, and idempotent close after the owner exits."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        with pytest.raises(runtime.StatusError) as raised:
            simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        assert raised.value.code == runtime.StatusCode.ALREADY_EXISTS
        with pytest.raises(runtime.StatusError) as raised:
            simulation.bind_view(runtime.SimulationViewContext("missing", rate=RationalRate(60)))
        assert raised.value.code == runtime.StatusCode.NOT_FOUND
    assert not view.step()
    # Close after context exit is a no-op that succeeds again.
    assert simulation.close() is None


def test_endpoint_binder_binds_each_participant_at_its_rate() -> None:
    """Bind fixed-rate and reactive participants through binders, which raise the errors of bind_endpoint()."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("producer", position=1)
        simulation.attach_participant("controller", position=2)
        simulation.attach_participant("observer", reactive=True, position=3, trigger_producers=["producer"])
        simulation.attach_participant("recorder", reactive=True, position=4, trigger_producers=["producer"])
        fixed = simulation.endpoint_binder(RationalRate(30))
        reactive = simulation.endpoint_binder(None)
        assert fixed("producer") is not None
        assert fixed(participant_id="controller") is not None
        assert reactive("observer") is not None
        with pytest.raises(runtime.StatusError) as raised:
            fixed("producer")
        assert raised.value.code == runtime.StatusCode.ALREADY_EXISTS
        with pytest.raises(runtime.StatusError) as raised:
            fixed("missing")
        assert raised.value.code == runtime.StatusCode.NOT_FOUND
        # A rate that does not match the attachment's activation mode is refused as bind_endpoint() refuses it.
        with pytest.raises(runtime.StatusError) as raised:
            fixed("recorder")
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
        simulation.attach_participant("planner", position=5)
        with pytest.raises(runtime.StatusError) as raised:
            reactive("planner")
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
        assert fixed.__name__ == "bind_participant"
        with pytest.raises(TypeError):
            simulation.endpoint_binder()


def test_failure_wakes_control_and_view() -> None:
    """Verify a reported failure wakes a waiting view and control and persists after owner release."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        with ThreadPoolExecutor(max_workers=1) as workers:
            pending = workers.submit(view.step)
            try:
                simulation.fail("Component failure")
                with pytest.raises(runtime.StatusError, match="Component failure") as raised:
                    pending.result(timeout=5)
                assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR
                with pytest.raises(runtime.StatusError, match="Component failure"):
                    simulation.step(1)
            finally:
                simulation.stop()
    del simulation
    with pytest.raises(runtime.StatusError, match="Component failure") as raised:
        view.step()
    assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR


def test_attach_participant_rejects_invalid_keywords() -> None:
    """Verify participant attachment requires a position and rejects duplicates and misplaced triggers."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        with pytest.raises(TypeError):
            simulation.attach_participant("unplaced")
        simulation.attach_participant("producer", position=1)
        simulation.attach_participant("observer", reactive=True, position=2, trigger_producers=["producer"])
        with pytest.raises(runtime.StatusError) as raised:
            simulation.attach_participant("duplicate", position=1)
        assert raised.value.code == runtime.StatusCode.ALREADY_EXISTS
        with pytest.raises(runtime.StatusError) as raised:
            simulation.attach_participant("fixed", position=3, trigger_producers=["producer"])
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT


def test_converted_fractional_rate_schedules_exactly() -> None:
    """Verify a fractional rate in hertz schedules activations at exact floored timestamps."""
    times: list[int] = []
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate.from_hz(12.34)))

        def run() -> None:
            while view.step():
                times.append(view.current_time)

        worker = threading.Thread(target=run)
        worker.start()
        try:
            simulation.step(200_000_000)
        finally:
            simulation.stop()
            worker.join()
    # 12.34 Hz is exactly 617/50 Hz, so activations floor multiples of 50e9/617 ns.
    assert times == [0, 81_037_277, 162_074_554]


@pytest.mark.parametrize("rate", [RationalRate(1_000_000_001), RationalRate(1, 2**64 - 1)])
def test_unschedulable_rate_is_rejected_by_the_view(rate: RationalRate) -> None:
    """Reject frequencies that cannot be scheduled on the nanosecond timeline.

    Args:
        rate: Frequency outside the scheduler's representable interval range.
    """
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        with pytest.raises(runtime.StatusError) as raised:
            simulation.bind_view(runtime.SimulationViewContext("component", rate=rate))
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT


def test_views_exchange_data_through_the_stage() -> None:
    """Verify a reactive reader is triggered by and reads a producer's writes, and the owner reads the result."""
    stage_id = new_stage()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        context.write("/Output", "gain", [2.0])
        simulation.attach_participant("producer", position=1)
        simulation.attach_participant("reader", reactive=True, position=2, trigger_producers=["producer"])
        producer = simulation.bind_view(runtime.SimulationViewContext("producer", rate=RationalRate(100)))
        reader = simulation.bind_view(runtime.SimulationViewContext("reader"))
        seen: list[tuple[int, float]] = []

        def produce() -> None:
            while producer.step():
                gain = producer.read("/Output", "gain").numpy()[0]
                producer.write("/Output", "value", [gain * producer.current_time])

        def read() -> None:
            while reader.step():
                seen.append((reader.current_time, float(reader.read(["/Output"], "value").numpy()[0])))

        workers = [threading.Thread(target=produce), threading.Thread(target=read)]
        for worker in workers:
            worker.start()
        try:
            simulation.step(25_000_000)
            final = context.read("/Output", "value").numpy().ravel().tolist()
        finally:
            simulation.stop()
            for worker in workers:
                worker.join()
    assert seen == [(0, 0.0), (10_000_000, 20_000_000.0), (20_000_000, 40_000_000.0)]
    assert final == [40_000_000.0]


def test_view_with_initialization_steps_at_minus_one_first() -> None:
    """Verify a view attached with an initialization activation first steps at -1, and others read its output at 0."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("setup", position=1, initialization=True)
        simulation.attach_participant("reader", position=2)
        setup = simulation.bind_view(runtime.SimulationViewContext("setup", rate=RationalRate(100)))
        reader = simulation.bind_view(runtime.SimulationViewContext("reader", rate=RationalRate(100)))
        times: list[int] = []
        seen: list[tuple[int, float]] = []

        def initialize() -> None:
            while setup.step():
                times.append(setup.current_time)
                if setup.current_time == -1:
                    setup.write("/Output", "gain", [3.0])

        def read() -> None:
            while reader.step():
                seen.append((reader.current_time, float(reader.read("/Output", "gain").numpy()[0])))

        workers = [threading.Thread(target=initialize), threading.Thread(target=read)]
        for worker in workers:
            worker.start()
        try:
            simulation.step(15_000_000)
        finally:
            simulation.stop()
            for worker in workers:
                worker.join()
    assert times == [-1, 0, 10_000_000]
    assert seen == [(0, 3.0), (10_000_000, 3.0)]


def test_view_with_initialization_and_an_output_rate_publishes_from_time_zero() -> None:
    """Verify an initialization activation writes without consuming the output grid's first point at time zero."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("setup", position=1, initialization=True, output_rate=RationalRate(50))
        setup = simulation.bind_view(runtime.SimulationViewContext("setup", rate=RationalRate(100)))
        log: list[tuple[int, int | None, runtime.StatusCode | None]] = []

        def run() -> None:
            while setup.step():
                code = None
                try:
                    setup.write("/Output", "gain", [float(setup.current_time)])
                except runtime.StatusError as error:
                    code = error.code
                log.append((setup.current_time, setup.output_time, code))

        worker = threading.Thread(target=run)
        worker.start()
        try:
            simulation.step(35_000_000)
        finally:
            simulation.stop()
            worker.join()
    skipped = runtime.StatusCode.PRECONDITION_FAILED
    assert log == [
        (-1, -1, None),
        (0, 0, None),
        (10_000_000, None, skipped),
        (20_000_000, 20_000_000, None),
        (30_000_000, None, skipped),
    ]


def test_data_errors_raise_status_error() -> None:
    """Verify reads outside an activation and an invalid stage raise StatusError with the right code."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))
        with pytest.raises(runtime.StatusError) as raised:
            view.read("/Output", "value")
        assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED
    with pytest.raises(runtime.StatusError) as raised:
        runtime.make_simulation(-1)
    assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT


def test_owner_round_trips_text_values() -> None:
    """Verify text values written as outside-in input read back as strings and string lists."""
    stage_id = new_stage()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        context.write("/Output", "label", ["ready"])
        context.write("/Output", "tags", [["a", "b"]])
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))
        seen: list[tuple[list[str], list[list[str]]]] = []

        def read() -> None:
            while view.step():
                seen.append((view.read("/Output", "label"), view.read("/Output", "tags")))

        worker = threading.Thread(target=read)
        worker.start()
        try:
            simulation.step(5_000_000)
        finally:
            simulation.stop()
            worker.join()
    assert seen == [(["ready"], [["a", "b"]])]


def test_authored_accelerations_read_alike_on_contexts_with_and_without_a_simulation() -> None:
    """Read authored accelerations in the same ``(N, 3)`` shapes through the stage and a local context.

    The context's reads also match with a simulation created over the stage, before its first start. The ovstage stage
    reads a ``float[]`` attribute as ``(rows, elements, 1)``, which ``RigidBody`` gives in the same shapes.
    """
    from isaacsim.client.prims.physics import RigidBody

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "A" {
    custom float[] accelerations = [1, 2, 3, 4, 5, 6]
}
def Xform "B" {
    custom float[] accelerations = [7, 8, 9, 10, 11, 12]
}
def Xform "Unauthored" {
}
""")
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    expected = np.arange(1, 13, dtype=np.float32).reshape(2, 6)

    def check(provider: IContext) -> None:
        bodies = RigidBody(provider, ["/A", "/B"])
        for indices in (None, [1, 0], [1, 1], []):
            rows = expected if indices is None else expected[indices]
            linear, angular = bodies.get_accelerations(indices=indices)
            np.testing.assert_array_equal(linear.numpy(), rows[:, :3])
            np.testing.assert_array_equal(angular.numpy(), rows[:, 3:])
        with pytest.raises(exceptions.StatusError, match="accelerations"):
            RigidBody(provider, ["/A", "/Unauthored"]).get_accelerations()

    try:
        check(stage)
        check(context)
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            check(context)
    finally:
        context.close()
        stage.close()


def _write_stored_column(stage_pointer: int, path: str, name: str, values: np.ndarray) -> None:
    """Write one prim's array value of an attribute directly to World State, as a native publisher does.

    Args:
        stage_pointer: Native pointer of the OVStage stage.
        path: Prim path.
        name: Attribute name.
        values: The value, one row.
    """
    import ovstage
    from isaacsim.usd.ovstage import borrow_stage

    stage = borrow_stage(stage_pointer)
    with ovstage.PathDictionary(stage) as dictionary, dictionary.create_path_list_from_strings([path]) as listed:
        query = stage.query_from_path_list(listed)
        floor = stage.get_attribute_write_floor()
        ordinal = stage.fetch_ordinal(floor) + 1
        stage.release_ordinal_query(floor).wait()
        stage.write_attribute(query, name, ordinal, values, is_array=True).wait()
        stage.advance_write_floor(ordinal).wait()
        stage.release_query(query).wait()


@pytest.mark.parametrize("published", [False, True], ids=["stage-matrix", "published-pose"])
def test_body_fields_follow_owner_and_participant_state(published: bool) -> None:
    """Read and edit poses on a participant's activation and the owner's sealed state.

    Args:
        published: Store a packed pose in addition to the stage matrix.
    """
    from isaacsim.client.prims.physics import RigidBody

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "Body" {
    double3 xformOp:translate = (1, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    float physics:mass = 4
    float physics:density = 7
    vector3f physics:velocity = (0, 0, 0)
    vector3f physics:angularVelocity = (0, 0, 0)
    custom float[] accelerations = [1, 2, 3, 4, 5, 6]
}
def Xform "Other" {
    double3 xformOp:translate = (4, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
""")
    if published:
        stage.create_prim_attribute("/Body", "rigid-body:transforms", "float[]")
    initial = [3 if published else 1, 0, 0]
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            body = RigidBody(context, "/Body")

            def owner_poses(paths: list[str]) -> np.ndarray:
                # While nothing runs, a context derives poses from the stage's transforms, so the owner reads a packed
                # pose that the published state stores at the current time, as the simulation sealed it.
                if published:
                    return context.read(paths, "rigid-body:transforms", time=simulation.current_time).numpy()[:, :3]
                return RigidBody(context, paths).get_world_poses()[0].numpy()

            if published:
                # A native publisher writes its packed field directly through World State, which a context plans as a
                # pose instead; written before time zero, it is the state at time zero.
                _write_stored_column(
                    context.stage_pointer,
                    "/Body",
                    "rigid-body:transforms",
                    np.array([[3, 0, 0, 0, 0, 0, 1]], np.float32),
                )
            else:
                np.testing.assert_allclose(body.get_world_poses()[0].numpy(), [initial])
            np.testing.assert_allclose(body.get_masses(inverse=True).numpy(), [[0.25]])
            np.testing.assert_allclose(body.get_densities().numpy(), [[7]])
            for component, expected in zip(body.get_accelerations(), ([[1, 2, 3]], [[4, 5, 6]]), strict=True):
                np.testing.assert_array_equal(component.numpy(), expected)
            simulation.attach_participant("poses", position=1)
            view = simulation.bind_view(runtime.SimulationViewContext("poses", rate=RationalRate(100)))
            observations = []

            def run() -> None:
                while view.step():
                    selected = RigidBody(view, "/Body")
                    observations.append(selected.get_world_poses()[0].numpy().copy())
                    if len(observations) == 1:
                        np.testing.assert_allclose(selected.get_accelerations()[1].numpy(), [[4, 5, 6]])
                    if len(observations) == 2:
                        earlier = view.read("/Body", "rigid-body:transforms", time=0)
                        np.testing.assert_allclose(earlier.numpy()[0, :3], initial)
                        selected.set_world_poses(positions=[[5, 6, 7]])
                        selected.set_masses(np.array([[8]], dtype=np.float32))
                        velocity = np.array([[1, 2, 3]], dtype=np.float32)
                        selected.set_velocities(linear_velocities=velocity, angular_velocities=velocity)
                    if len(observations) == 3 and published:
                        # A stored pose changes as a participant's output, at its activation time: code outside the
                        # simulation writes no time.
                        selected.set_world_poses(positions=[[8, 9, 10]])

            def drive() -> None:
                try:
                    run()
                except BaseException as error:
                    simulation.fail(str(error))
                    raise

            with ThreadPoolExecutor(max_workers=1) as workers:
                worker = workers.submit(drive)
                try:
                    simulation.step(15_000_000)
                    np.testing.assert_allclose(owner_poses(["/Body"]), [[5, 6, 7]])
                    for component in body.get_velocities():
                        np.testing.assert_allclose(component.numpy(), [[1, 2, 3]])
                    np.testing.assert_allclose(body.get_masses().numpy(), [[8]])
                    if published:
                        # While nothing runs, a context reads the stage's transforms, not the stored pose, except where
                        # it serves the published state, as read_with_timestamps does without a time.
                        np.testing.assert_allclose(body.get_world_poses()[0].numpy(), [[1, 0, 0]])
                        stamped, _ = context.read_with_timestamps("/Body", "rigid-body:transforms")
                        np.testing.assert_allclose(stamped.numpy()[:, :3], [[5, 6, 7]])
                        expected = [[4, 0, 0], [5, 6, 7], [4, 0, 0]]
                        np.testing.assert_allclose(owner_poses(["/Other", "/Body", "/Other"]), expected)
                        # Published and stage-backed rows share the engine's pose precision.
                        poses = context.read(["/Other", "/Body"], "rigid-body:transforms", time=simulation.current_time)
                        assert poses.numpy().dtype == np.float32
                    else:
                        body.set_world_poses(positions=[[8, 9, 10]])
                    simulation.step(10_000_000)
                    # /Other keeps its pose.
                    np.testing.assert_allclose(owner_poses(["/Body", "/Other"]), [[8, 9, 10], [4, 0, 0]])
                    # The underlying OVStage store retains only the latest changed value.
                    with pytest.raises(runtime.StatusError) as past:
                        context.read("/Body", "rigid-body:transforms", time=0)
                    assert past.value.code == runtime.StatusCode.OUT_OF_RANGE
                finally:
                    simulation.stop()
                    worker.result(timeout=10)
            np.testing.assert_allclose(observations[0], [initial])
    finally:
        context.close()
        stage.close()


def test_body_masses_read_zero_without_mass_api() -> None:
    """A body without an authored mass reads the MassAPI fallback of zero, before and during a run, as a USD stage does."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
    float physics:mass = 2
}
def Cube "Static" {}
""")

    def check(provider: IContext) -> None:
        masses = provider.read(["/A", "/B", "/A"], "rigid-body:masses").numpy()
        assert masses.dtype == np.float32
        np.testing.assert_allclose(masses, [[0], [2], [0]])
        np.testing.assert_allclose(
            provider.read(["/B", "/A"], "rigid-body:inv-masses").numpy(), [[0.5], [1e8]], rtol=1e-5
        )
        np.testing.assert_allclose(provider.read(["/A", "/B"], "rigid-body:densities").numpy(), [[0], [0]])

    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            check(context)
            simulation.attach_participant("clock", position=1)
            view = simulation.bind_view(runtime.SimulationViewContext("clock", rate=RationalRate(100)))

            def run() -> None:
                while view.step():
                    pass

            with ThreadPoolExecutor(max_workers=1) as workers:
                worker = workers.submit(run)
                try:
                    simulation.step(10_000_000)
                    check(context)
                    check(stage)
                    # Presence follows the rigid-body and mass schemas during the run as well.
                    assert sorted(stage.read(Query().has("rigid-body:masses"), "usd-path")) == ["/A", "/B"]
                finally:
                    simulation.stop()
                    worker.result(timeout=10)
    finally:
        context.close()
        stage.close()


def test_owner_reads_tuple_input_at_an_explicit_time() -> None:
    """Verify tuple input is accepted and the owner can read the state after a given time."""
    stage_id = new_stage()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        context.write("/Output", "value", (1.5,))
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))
        worker = threading.Thread(target=lambda: [None for _ in iter(view.step, False)])
        worker.start()
        try:
            simulation.step(5_000_000)
            assert context.read("/Output", "value", time=0).numpy().ravel().tolist() == [1.5]
            values, times = context.read_with_timestamps("/Output", "value", time=5_000_000)
            assert values.numpy().ravel().tolist() == [1.5]
            assert times == [0]  # Publication time, even when reading a later sealed state.
            with pytest.raises(runtime.StatusError) as raised:
                context.read("/Output", "value", time=10_000_000)
            assert raised.value.code == runtime.StatusCode.OUT_OF_RANGE
        finally:
            simulation.stop()
            worker.join()


def test_timestamped_reads_report_each_prim_own_publication_time() -> None:
    """Report, for each row, when its own prim's value was published, not the attribute's newest write on any prim."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    for path in ("/A", "/B", "/C"):
        stage.define_prim(path, "Xform")
    _STAGES.append(stage)
    context = context_of(stage.stage_id)
    with runtime.make_simulation(stage.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))

        def run() -> None:
            # One prim per activation: /B at 0 ms, /A at 10 ms and /C at 20 ms.
            for path in ("/B", "/A", "/C"):
                if not view.step():
                    return
                view.write(path, "value", [1.0])
            while view.step():
                pass

        worker = threading.Thread(target=run)
        worker.start()
        try:
            simulation.step(20_000_000)
            values, times = context.read_with_timestamps(["/A", "/C", "/B", "/A"], "value")
            assert values.numpy().ravel().tolist() == [1.0, 1.0, 1.0, 1.0]
            # Every value was written through the simulation, which records each prim's write, so each time is exact,
            # also once the stage's change history no longer covers it.
            assert times == [10_000_000, 20_000_000, 0, 10_000_000]
            simulation.step(100_000_000)
            _, times = context.read_with_timestamps(["/A", "/C", "/B"], "value")
            assert times == [10_000_000, 20_000_000, 0]
        finally:
            simulation.stop()
            worker.join()


def test_surviving_view_rejects_data_access_after_its_stage_closes() -> None:
    """Verify a view that outlives its simulation and stage fails cleanly instead of touching the closed stage."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Output", "Xform")
    simulation = runtime.make_simulation(stage.stage_id)
    simulation.create()
    simulation.attach_participant("view", position=1)
    view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))
    simulation.close()
    del simulation
    gc.collect()
    stage.close()
    for access in (lambda: view.write("/Output", "value", [1.0]), lambda: view.read("/Output", "value")):
        with pytest.raises(runtime.StatusError) as raised:
            access()
        assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED


def test_string_array_batches_may_start_with_an_empty_row() -> None:
    """Verify the text type of a batch does not depend on whether its first row is empty."""
    stage_id = new_stage_with_two_prims()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        # Before the first start, the run's input at time zero.
        context.write(["/A", "/B"], "tags", [["x"], ["y"]])
        simulation.attach_participant("view", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("view", rate=RationalRate(100)))
        seen: list[list[list[str]]] = []

        def read() -> None:
            while view.step():
                seen.append(view.read(["/A", "/B"], "tags"))

        worker = threading.Thread(target=read)
        worker.start()
        try:
            simulation.step(10_000_000)
            # While paused, each write is the run's next input; rows that are all empty are still text.
            for rows in ([[], []], [[], ["a"]]):
                context.write(["/A", "/B"], "tags", rows)
                simulation.step(10_000_000)
            simulation.step(10_000_000)
        finally:
            simulation.stop()
            worker.join()
    # Each view saw each input once it was published, in order.
    distinct = [rows for index, rows in enumerate(seen) if index == 0 or rows != seen[index - 1]]
    assert distinct == [[["x"], ["y"]], [[], []], [[], ["a"]]]


def test_suspended_view_keeps_a_continuous_timeline() -> None:
    """A suspended view waits while the others run, then continues its own timeline in a new epoch."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("held", position=1)
        simulation.attach_participant("running", position=2)
        held = simulation.bind_view(runtime.SimulationViewContext("held", rate=RationalRate(100)))
        running = simulation.bind_view(runtime.SimulationViewContext("running", rate=RationalRate(100)))
        held_seen: list[tuple[int, int]] = []
        running_seen: list[int] = []

        def hold() -> None:
            while held.step():
                held_seen.append((held.current_time, held.epoch))

        def run() -> None:
            while running.step():
                running_seen.append(running.current_time)

        workers = [threading.Thread(target=hold), threading.Thread(target=run)]
        for worker in workers:
            worker.start()
        try:
            simulation.step(15_000_000)
            simulation.suspend_participant("held")
            assert simulation.is_participant_suspended("held")
            simulation.step(50_000_000)
            simulation.resume_participant("held")
            assert not simulation.is_participant_suspended("held")
            simulation.step(15_000_000)
        finally:
            simulation.stop()
            for worker in workers:
                worker.join()
        with pytest.raises(runtime.StatusError) as missing:
            simulation.is_participant_suspended("missing")
        assert missing.value.code == runtime.StatusCode.NOT_FOUND
    assert held_seen[:4] == [(0, 0), (10_000_000, 0), (20_000_000, 1), (30_000_000, 1)]
    assert running_seen[:8] == [time * 10_000_000 for time in range(8)]


def test_reactive_participants_cannot_be_suspended() -> None:
    """Suspending applies to fixed-rate participants only."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("producer", position=1)
        simulation.attach_participant("reader", reactive=True, position=2, trigger_producers=["producer"])
        with pytest.raises(runtime.StatusError) as reactive:
            simulation.suspend_participant("reader")
        assert reactive.value.code == runtime.StatusCode.NOT_SUPPORTED


def test_common_simulation_contract() -> None:
    """The local owner exposes the lifecycle through the Common base."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            assert isinstance(simulation, ISimulation)
            assert not isinstance(simulation, IContext)
            ISimulation.create(simulation)
            assert ISimulation.state.fget(simulation) == SimulationState.PAUSED
            assert ISimulation.current_time.fget(simulation) == 0
            ISimulation.stop(simulation)
            assert ISimulation.state.fget(simulation) == SimulationState.COMPLETED
            ISimulation.close(simulation)
    finally:
        stage.close()


def test_common_simulation_step_uses_nanoseconds() -> None:
    """Exercise duration conversion and rejected durations through the base binding."""
    with runtime.make_simulation(new_stage()) as simulation:
        ISimulation.create(simulation)
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        for duration in (0, -1):
            with pytest.raises(runtime.StatusError) as raised:
                ISimulation.step(simulation, duration)
            assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
            assert ISimulation.current_time.fget(simulation) == 0
        with ThreadPoolExecutor(max_workers=1) as workers:

            def run() -> None:
                while view.step():
                    pass

            pending = workers.submit(run)
            try:
                ISimulation.step(simulation, 123)
                assert ISimulation.current_time.fget(simulation) == 123
                assert ISimulation.state.fget(simulation) == SimulationState.PAUSED
            finally:
                ISimulation.stop(simulation)
                pending.result(timeout=5)


def test_common_simulation_play_and_fail() -> None:
    """Exercise base play and conversion of a failure message into an internal error."""
    with runtime.make_simulation(new_stage()) as simulation:
        ISimulation.create(simulation)
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        ISimulation.play(simulation)
        assert ISimulation.state.fget(simulation) == SimulationState.RUNNING
        ISimulation.fail(simulation, "remote execution failed")
        assert ISimulation.state.fget(simulation) == SimulationState.FAILED
        for call in (lambda: ISimulation.play(simulation), lambda: ISimulation.step(simulation, 123), view.step):
            with pytest.raises(runtime.StatusError, match="remote execution failed") as raised:
                call()
            assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR


def test_query_reads_and_late_view() -> None:
    """Use reusable selections through a participant that binds after play."""
    simulation = runtime.make_simulation(new_stage_with_two_prims())
    simulation.create()
    simulation.attach_participant("late", position=1)
    simulation.play()
    view = simulation.bind_view(runtime.SimulationViewContext("late", rate=RationalRate(60)))
    try:
        assert view.step()
        with pytest.raises(exceptions.StatusError) as missing_path:
            view.read(PrimPaths(["/missing"]), "usd-path")
        assert (
            missing_path.value.code == exceptions.StatusCode.INVALID_ARGUMENT and "absent" in missing_path.value.details
        )
        paths = PrimPaths(["/B", "/A", "/B"])
        assert view.read(paths, "usd-prim-type") == ["Xform", "Xform", "Xform"]
        assert view.read(paths, "usd-prim-type") == ["Xform", "Xform", "Xform"]
        assert set(view.read(Query(), "usd-path")) >= {"/A", "/B"}
        assert view.read(Query().prefix("usd-path", "/A"), "usd-path") == ["/A"]
        assert view.read(PrimPaths([]), "usd-path") == []
        assert set(view.read(Query().contains("usd-prim-type", "form"), "usd-path")) >= {"/A", "/B"}
        assert set(view.read(Query().in_("usd-prim-type", ["Xform", "Cube"]), "usd-path")) >= {"/A", "/B"}
        assert view.read(Query().in_("usd-prim-type", ["form"]), "usd-path") == []
        assert set(view.read(Query().contains("usd-prim-type-hierarchy", "Xformable"), "usd-path")) >= {"/A", "/B"}
        assert set(view.read(Query().has("usd-active"), "usd-path")) >= {"/A", "/B"}
        for query in (Query().lt("test", 1), Query().has("test").negate()):
            with pytest.raises(exceptions.StatusError) as unsupported:
                view.read(query, "usd-path")
            assert unsupported.value.code == exceptions.StatusCode.NOT_SUPPORTED
        with pytest.raises(exceptions.StatusError) as missing:
            view.read(Query().prefix("usd-path", "/A"), "missing")
        assert missing.value.code == exceptions.StatusCode.INVALID_ARGUMENT and "absent" in missing.value.details
        with pytest.raises(exceptions.StatusError) as raised:
            view.write(Query(), "test", [1.0])
        assert raised.value.code == exceptions.StatusCode.NOT_SUPPORTED
    finally:
        simulation.close()


def test_read_attributes_reads_rows_of_different_shapes_from_one_state() -> None:
    """Read several attributes of several prims together, each row with its own shape."""
    simulation = runtime.make_simulation(new_stage_with_two_prims())
    simulation.create()
    simulation.attach_participant("writer", position=1)
    simulation.play()
    view = simulation.bind_view(runtime.SimulationViewContext("writer", rate=RationalRate(60)))
    try:
        assert view.step()
        view.write(["/A"], "samples", [[1.0, 2.0, 3.0]])
        view.write(["/A"], "count", [3.0])
        assert view.step()
        view.write(["/B"], "samples", [[4.0, 5.0, 6.0, 7.0, 8.0]])
        # This activation's input holds A's rows but not yet B's.
        table = view.read_attributes(PrimPaths(["/A", "/B"]), ["samples", "count"])
        assert table.paths == ["/A", "/B"]
        assert [column.attribute for column in table.columns] == ["samples", "count"]
        assert table.column("samples").rows[0].numpy().tolist() == [1.0, 2.0, 3.0]
        assert table.column("samples").rows[1] is None
        assert view.step()
    finally:
        simulation.close()


@pytest.mark.parametrize("argument", ["startup_timeout_ns", "activation_timeout_ns"])
@pytest.mark.parametrize("value", [0, -1])
def test_factory_rejects_nonpositive_timeouts(argument: str, value: int) -> None:
    """Keep invalid custom deadlines from creating an unusable simulation.

    Args:
        argument: Timeout setting passed to the simulation factory.
        value: Nonpositive timeout to reject.
    """
    with pytest.raises(exceptions.StatusError) as failure:
        runtime.make_simulation(new_stage(), **{argument: value})
    assert failure.value.code == exceptions.StatusCode.INVALID_ARGUMENT


def test_factory_accepts_custom_timeouts() -> None:
    """Allow clients with expensive initialization to choose a longer deadline."""
    with runtime.make_simulation(
        new_stage(), startup_timeout_ns=420_000_000_000, activation_timeout_ns=30_000_000_000
    ) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
    assert not view.step()


def test_runtime_clone_rebases_paths_and_removal_publishes_at_activation_boundary() -> None:
    """Create and retire a runtime subtree without restarting the simulation or changing authored USD."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """ def Scope "Template" {
  rel target = </Template/Child>
  def Xform "Child" {
   double value = 3
  }
 }
""")
    _STAGES.append(stage)
    with runtime.make_simulation(stage.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("editor", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("editor", rate=RationalRate(60)))
        with pytest.raises(exceptions.StatusError):
            view.clone_prim("/Template", ["/View"])
        simulation.play()
        assert view.step()
        with pytest.raises(exceptions.StatusError):
            view.clone_prim("", ["/View"])
        view.write(["/Template/Child"], "labels", [["one", "two"]])
        view.clone_prim("/Template", ["/View"])
        with pytest.raises(exceptions.StatusError):
            view.clone_prim("/Template", ["/View"])
        assert view.step()
        assert view.read(["/View"], "target") == [["/View/Child"]]
        assert view.read(["/View/Child"], "labels") == [["one", "two"]]
        assert view.read(["/View/Child"], "value").numpy().tolist() == [3]
        view.write(["/View/Child"], "value", [7.0])
        assert view.step()
        assert view.read(["/View/Child"], "value").numpy().tolist() == [7]
        assert view.read(["/Template/Child"], "value").numpy().tolist() == [3]
        time_before = view.current_time
        assert isinstance(view, ISimulationView)
        ISimulationView.remove_prim(view, "/View")
        assert view.read("/View/Child", "value").numpy().tolist() == [7]
        assert view.step()
        assert view.current_time > time_before
        with pytest.raises(exceptions.StatusError):
            view.read(["/View"], "usd-prim-type")
        with pytest.raises(exceptions.StatusError):
            view.read("/View/Child", "value")
        assert view.read(["/Template"], "target") == [["/Template/Child"]]


@pytest.mark.parametrize("selection", ["/Tree", ["/Tree", "/Tree/Child"], Query().prefix("usd-path", "/Tree")])
def test_view_removes_complete_subtrees_with_overlapping_selections(selection: str | list[str] | Query) -> None:
    """Resolve queries against activation input and remove each descendant once.

    Args:
        selection: Root paths or a query selecting overlapping subtrees.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "Tree" {
    def Xform "Child" {
        def Xform "Leaf" {}
    }
}
""")
    _STAGES.append(stage)
    with runtime.make_simulation(stage.stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("editor", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("editor", rate=RationalRate(60)))
        simulation.play()
        assert ISimulationView.step(view)
        view.remove_prim(selection)
        assert view.read("/Tree/Child/Leaf", "usd-prim-type") == ["Xform"]
        assert view.step()
        for path in ("/Tree", "/Tree/Child", "/Tree/Child/Leaf"):
            with pytest.raises(exceptions.StatusError):
                view.read(path, "usd-prim-type")
        view.remove_prim([])
        assert view.step()


def test_view_common_binding_validates_latency_and_rejects_unsupported_authoring() -> None:
    """Use the common Python view binding for writes and capability errors."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("editor", position=1)
        view = simulation.bind_view(runtime.SimulationViewContext("editor", rate=RationalRate(60)))
        simulation.play()
        assert view.step()
        for latency, code in ((-1, exceptions.StatusCode.INVALID_ARGUMENT), (1, exceptions.StatusCode.NOT_SUPPORTED)):
            with pytest.raises(exceptions.StatusError) as failure:
                view.write("/Output", "label", "bad", added_latency=latency)
            assert failure.value.code == code
        with pytest.raises(ValueError):
            view.write("/Output", "label", "bad", time=0, added_latency=0)
        with pytest.raises(exceptions.StatusError) as failure:
            view.define_prim("/New", "Xform")
        assert failure.value.code == exceptions.StatusCode.NOT_SUPPORTED
        ISimulationView.write(view, "/Output", "label", "accepted", added_latency=0)
        assert view.step()
        assert view.read("/Output", "label") == ["accepted"]
        simulation.stop()
        for operation in (lambda: view.remove_prim("/Output"), lambda: view.clone_prim("/Output", ["/Copy"])):
            with pytest.raises(exceptions.StatusError) as failure:
                operation()
            assert failure.value.code == exceptions.StatusCode.PRECONDITION_FAILED


def test_stage_writes_while_a_run_publishes_keep_the_run_healthy() -> None:
    """Queue stage writes made while a participant publishes, without reading the stage under the publication."""
    import numpy as np

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Output"\n{\n    float mass = 1\n}\n')
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(1000)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        try:
                            view.write("/Output", "value", [float(view.current_time)])
                        except exceptions.StatusError:
                            # Stopping ends the activation under a write in flight.
                            if simulation.state == SimulationState.RUNNING:
                                raise
                            return

                pending = workers.submit(run)
                try:
                    simulation.play()
                    written = 0
                    for value in range(500):
                        try:
                            stage.write("/Output", "mass", np.array([float(value)], dtype=np.float32))
                            written += 1
                        except exceptions.StatusError as error:
                            # Two writes of one attribute at one input time conflict, as for the simulation's own.
                            assert error.code == exceptions.StatusCode.WRITE_CONFLICT
                    assert written > 0
                    assert simulation.state == SimulationState.RUNNING
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
                assert simulation.state == SimulationState.COMPLETED
    finally:
        stage.close()


def test_stage_writes_during_a_run_are_input_to_the_run() -> None:
    """Take attribute writes through the stage as run input, readable after the next step, and refuse structure."""
    import numpy as np

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(
        SIMULATION_STAGE_HEADER
        + 'def Xform "Output"\n{\n    float mass = 1\n}\ndef Xform "Second"\n{\n    float mass = 1\n}\n'
    )
    both = ["/Output", "/Second"]
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        with runtime.make_simulation(stage.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("component", position=1)
            view = simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
            with ThreadPoolExecutor(max_workers=1) as workers:

                def run() -> None:
                    while view.step():
                        pass

                pending = workers.submit(run)
                try:
                    simulation.step(1_000_000)
                    # Rows keep their paths' order, and values are not broadcast while the run holds the stage.
                    with pytest.raises(exceptions.StatusError) as failure:
                        stage.write(both, "mass", np.float32(7.0))
                    assert failure.value.code == exceptions.StatusCode.INVALID_ARGUMENT
                    stage.write(both[::-1], "mass", np.array([5.0, 2.0], dtype=np.float32))
                    stage.write("/Output", "isaacsim:buffer:test", (np.array([[1.0, 2.0]]),))
                    # Queued for the next step: the stage still holds the value before the write.
                    assert stage.read(both, "mass").numpy().ravel().tolist() == [1.0, 1.0]
                    with pytest.raises(exceptions.StatusError) as failure:
                        stage.write("/Output", "mass", np.array([3.0], dtype=np.float32))
                    assert failure.value.code == exceptions.StatusCode.WRITE_CONFLICT
                    simulation.step(1_000_000)
                    assert stage.read(both, "mass").numpy().ravel().tolist() == [2.0, 5.0]
                    assert context.read(both, "mass").numpy().ravel().tolist() == [2.0, 5.0]
                    assert context.read("/Output", "isaacsim:buffer:test")[0].numpy().tolist() == [[1.0, 2.0]]

                    # Reserved names stay refused, as for the simulation's own writes.
                    with pytest.raises(exceptions.StatusError) as failure:
                        stage.write("/Output", "__sp:value", "reserved")
                    assert failure.value.code == exceptions.StatusCode.INVALID_ARGUMENT
                    # Structure and the generated transform attributes, which author transform operations, stay
                    # refused.
                    structure = (
                        lambda: stage.define_prim("/Other", "Xform"),
                        lambda: stage.create_prim_attribute("/Output", "other", "float"),
                        lambda: stage.write("/Output", "xform:local:translation", np.array([[1.0, 2.0, 3.0]])),
                    )
                    for operation in structure:
                        with pytest.raises(exceptions.StatusError) as failure:
                            operation()
                        assert failure.value.code == exceptions.StatusCode.NOT_SUPPORTED
                    assert "omni:xform" in str(failure.value)
                finally:
                    simulation.stop()
                    pending.result(timeout=5)
            # The stopped simulation keeps the stage until it closes, and takes no further input.
            with pytest.raises(exceptions.StatusError) as failure:
                stage.write("/Output", "mass", np.array([4.0], dtype=np.float32))
            assert failure.value.code == exceptions.StatusCode.PRECONDITION_FAILED
        # Once the simulation closes, the stage takes authoring directly again.
        stage.write("/Output", "mass", np.array([4.0], dtype=np.float32))
        assert stage.read("/Output", "mass").numpy().ravel().tolist() == [4.0]
        stage.define_prim("/Other", "Xform")
    finally:
        context.close()
        stage.close()


def test_python_view_participant_publishes_structural_edits_before_next_activation() -> None:
    """Publish receipts while paused and reject recursive stepping from a scheduled callback."""
    from isaacsim.simulation import PythonParticipant

    published = threading.Event()
    views = []
    cleaned = []

    def edit(view):
        assert isinstance(view, ISimulationView)
        views.append(view)
        try:
            with pytest.raises(exceptions.StatusError) as error:
                view.step()
            assert error.value.code == exceptions.StatusCode.PRECONDITION_FAILED
            view.write("/Output", "label", "published")
            view.clone_prim("/Output", ["/Copy"])
            yield
            view.remove_prim("/Copy")
            yield
        finally:
            cleaned.append(True)

    class Editor(PythonParticipant):
        def on_published(self):
            published.set()

    stage_id = new_stage()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        participant = Editor(edit)
        simulation.attach_participant("editor", participant, position=1)
        simulation.step(1)
        assert published.wait(5)  # No extra step is needed to acknowledge output.
        assert context.read("/Copy", "label") == ["published"]
        with pytest.raises(exceptions.StatusError):
            views[0].write("/Output", "label", "outside activation")
        simulation.step(16_666_666)
        with pytest.raises(exceptions.StatusError) as removed:
            context.read("/Copy", "label")
        assert removed.value.code == runtime.StatusCode.INVALID_ARGUMENT
    assert cleaned == [True]
    with pytest.raises(exceptions.StatusError):
        views[0].remove_prim("/Output")


@pytest.mark.parametrize("hooks", ["absent", "published_failure", "stopped", "stopped_failure", "initialize_failure"])
def test_bare_view_participant_optional_hooks(hooks: str) -> None:
    """Inherited native defaults work; Python hook failures have observable owners."""
    from isaacsim.simulation import IViewParticipant

    calls = []
    stopped = threading.Event()

    class Bare(IViewParticipant):
        def __init__(self):
            super().__init__()
            self.next_time = 0

        def initialize(self, view):
            if hooks == "initialize_failure":
                raise RuntimeError("initialize failed")
            self.view = view

        def get_next_activation_time(self):
            return self.next_time

        def execute(self, activation):
            self.next_time = activation.time + 10
            calls.append(activation.time)
            return False

        def close(self):
            pass

    def on_published(self):
        raise RuntimeError("publication failed")

    def on_stopped(self):
        assert self.view is not None
        stopped.set()
        if hooks == "stopped_failure":
            raise RuntimeError("stop hook failed")

    if hooks == "published_failure":
        Bare.on_published = on_published
    if hooks in ("stopped", "stopped_failure", "initialize_failure"):
        Bare.on_stopped = on_stopped
    simulation = runtime.make_simulation(new_stage())
    try:
        simulation.create()
        simulation.attach_participant("bare", Bare(), position=1)
        if hooks in ("published_failure", "initialize_failure"):
            with pytest.raises(exceptions.StatusError, match="publication failed|initialize failed"):
                simulation.step(100)
        else:
            simulation.step(31)
            assert calls == [0, 10, 20, 30]
        if hooks == "stopped_failure":
            with pytest.raises(exceptions.StatusError, match="stop hook failed"):
                simulation.close()
        else:
            simulation.close()
        assert stopped.is_set() == (hooks in ("stopped", "stopped_failure"))
    finally:
        simulation.close()


def test_python_participant_can_call_super_close() -> None:
    """Python base cleanup is a no-op; native participants retain virtual cleanup dispatch."""
    closed = []

    class Participant(runtime.IViewParticipant):
        def initialize(self, view):
            self.next_time = 0

        def get_next_activation_time(self):
            return self.next_time

        def execute(self, activation):
            self.next_time = activation.time + 10
            return False

        def close(self):
            super().close()
            closed.append(True)

    Participant().close()
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("worker", Participant(), position=1)
        simulation.step(1)
    assert closed == [True, True]


def test_stop_cancels_unacknowledged_activation_output() -> None:
    """A stopped worker handles output that never reached on_published."""
    from isaacsim.simulation import PythonParticipant

    entered, released = threading.Event(), threading.Event()
    published, stopped = [], []

    def task(view):
        view.write("/Output", "label", "pending")
        entered.set()
        assert released.wait(5)
        yield

    class Participant(PythonParticipant):
        def on_published(self):
            published.append(True)

        def on_stopped(self):
            stopped.append(True)

    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("worker", Participant(task), position=1)
        simulation.play()
        try:
            assert entered.wait(5)
            simulation.stop()
        finally:
            released.set()
    assert published == [] and stopped == [True]


class _ControlledParticipant(runtime.IViewParticipant):
    """Publish initial state separately from scheduled activations."""

    def __init__(self, failure=None):
        super().__init__()
        self.data = None
        self.failure = failure
        self.initializations = 0
        self.activations = []
        self.closed = False

    def initialize(self, data):
        self.initializations += 1
        if self.failure is not None:
            raise self.failure
        self.data = data
        data.write("/Output", "control:value", [7.0])

    def get_next_activation_time(self):
        return 0 if not self.activations else self.activations[-1] + 10

    def execute(self, activation):
        self.activations.append(activation.time)
        self.data.write("/Output", "control:value", [float(activation.time)])
        return True

    def close(self):
        self.closed = True
        self.data = None


def test_absolute_targets_initialize_on_first_step_and_preserve_cadence() -> None:
    """Initialize on the first step and reuse the participant for later absolute targets."""
    participant = _ControlledParticipant()
    stage_id = new_stage()
    context = context_of(stage_id)
    with runtime.make_simulation(stage_id) as simulation:
        simulation.create()
        simulation.attach_participant("controlled", participant, position=1)
        timing = simulation.inspect_timing()
        assert isinstance(timing, SimulationTiming)
        assert timing.state == SimulationState.PAUSED
        assert timing.current_time == 0
        assert timing.active_target is None
        assert timing.next_input_time == 0
        assert timing.failure is None
        assert participant.initializations == 0
        assert participant.activations == []
        with pytest.raises(runtime.StatusError) as raised:
            simulation.step(0)
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
        with pytest.raises(runtime.StatusError) as raised:
            simulation.step_to(0)
        assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
        assert participant.initializations == 0
        simulation.step_to(25)
        assert participant.initializations == 1
        assert participant.activations == [0, 10, 20]
        assert simulation.inspect_timing().current_time == 25
        assert simulation.inspect_timing().next_input_time == 26
        simulation.attach_participant("late", position=2)
        simulation.remove_participant("late")
        simulation.step_to(30)
        assert participant.initializations == 1
        assert participant.activations == [0, 10, 20, 30]
        assert context.read("/Output", "control:value").numpy().ravel().tolist() == [30.0]
    assert participant.closed


def test_first_absolute_step_retains_initialization_failure_for_later_control() -> None:
    """Report lazy initialization errors and release partially initialized participants."""
    error = runtime.StatusError(
        "cannot initialize physics",
        runtime.StatusCode.NOT_SUPPORTED,
        {"reason": "test"},
    )
    participant = _ControlledParticipant(error)
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("controlled", participant, position=1)
        with pytest.raises(runtime.StatusError) as raised:
            simulation.step_to(100)
        assert raised.value.code == runtime.StatusCode.NOT_SUPPORTED
        assert participant.initializations == 1
        timing = simulation.inspect_timing()
        assert timing.state == SimulationState.FAILED
        assert timing.current_time == 0
        assert timing.next_input_time is None
        assert timing.failure.code == runtime.StatusCode.NOT_SUPPORTED
        assert timing.failure.details["reason"] == "test"
        with pytest.raises(runtime.StatusError) as repeated:
            simulation.step_to(100)
        assert repeated.value.code == runtime.StatusCode.NOT_SUPPORTED
        assert participant.initializations == 1
    assert participant.closed


def test_stop_from_another_thread_ends_step_to_at_the_time_reached() -> None:
    """A normal stop returns step_to early, and the GIL is free for the stopping thread while it waits."""
    entered, released = threading.Event(), threading.Event()
    stopped = []

    class Blocking(_ControlledParticipant):
        def execute(self, activation):
            if activation.time == 20:
                entered.set()
                released.wait(5)
            return super().execute(activation)

    participant = Blocking()
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("controlled", participant, position=1)

        def stop_when_entered() -> None:
            try:
                if entered.wait(5):
                    simulation.stop()
                    stopped.append(True)
            finally:
                released.set()

        stopper = threading.Thread(target=stop_when_entered)
        stopper.start()
        try:
            simulation.step_to(100)
        finally:
            stopper.join(5)
        assert stopped == [True]
        timing = simulation.inspect_timing()
        assert timing.state == SimulationState.COMPLETED
        assert timing.active_target is None
        assert timing.failure is None
        # The activation at 20 runs on input sealed through 19, and the stop ends the run before its output is
        # confirmed, so 19 is the last confirmed time.
        assert timing.current_time == 19
        # A stopped simulation reports its state before validating a target or duration, for both controls.
        with pytest.raises(runtime.StatusError) as raised:
            simulation.step_to(5)
        assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED
        with pytest.raises(runtime.StatusError) as raised:
            simulation.step(1)
        assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED
    # close() joins the worker, so the stopped activation has finished by now.
    assert participant.activations == [0, 10, 20]
    assert participant.closed


def _wait_until(condition: Callable[[], bool], timeout: float = 5.0) -> bool:
    """Poll a condition until it holds or the timeout elapses.

    Args:
        condition: Predicate to poll.
        timeout: Longest wait in seconds.

    Returns:
        Whether the condition held before the timeout.
    """
    deadline = time.monotonic() + timeout
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.001)
    return condition()


def test_wait_returns_after_another_thread_stops_the_run() -> None:
    """Verify wait() blocks while the run is active and returns once another thread stops it."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        simulation.play()
        with ThreadPoolExecutor(max_workers=1) as workers:
            pending = workers.submit(simulation.wait)
            try:
                assert not pending.done()
                simulation.stop()
                assert pending.result(timeout=5) is None
            finally:
                simulation.stop()


def test_wait_raises_the_failure_of_the_run() -> None:
    """Verify wait() raises the error that failed the run, both while waiting and afterwards."""
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("component", position=1)
        simulation.bind_view(runtime.SimulationViewContext("component", rate=RationalRate(60)))
        simulation.play()
        with ThreadPoolExecutor(max_workers=1) as workers:
            pending = workers.submit(simulation.wait)
            try:
                simulation.fail("Run failure")
                with pytest.raises(runtime.StatusError, match="Run failure") as raised:
                    pending.result(timeout=5)
                assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR
            finally:
                simulation.stop()
        with pytest.raises(runtime.StatusError, match="Run failure") as raised:
            simulation.wait()
        assert raised.value.code == runtime.StatusCode.INTERNAL_ERROR


def test_run_until_returns_the_stop_time_and_validates_state() -> None:
    """Verify run_until() starts a run without waiting and rejects targets and states it cannot honor."""
    participant = _ControlledParticipant()
    with runtime.make_simulation(new_stage()) as simulation:
        simulation.create()
        simulation.attach_participant("controlled", participant, position=1)
        assert simulation.run_until(25) == 25
        assert _wait_until(lambda: simulation.state == SimulationState.PAUSED and simulation.current_time == 25)
        for target in (25, 10):
            with pytest.raises(runtime.StatusError) as raised:
                simulation.run_until(target)
            assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
        assert simulation.current_time == 25
        # Without a target the run continues until it is stopped.
        assert simulation.run_until(None) is None
        assert _wait_until(lambda: simulation.current_time > 25)
        simulation.stop()
        with pytest.raises(runtime.StatusError) as raised:
            simulation.run_until(1_000_000)
        assert raised.value.code == runtime.StatusCode.PRECONDITION_FAILED


def test_view_create_rejects_a_missing_endpoint() -> None:
    """Verify SimulationView.create() reports a None endpoint as an invalid argument."""
    with pytest.raises(runtime.StatusError) as raised:
        runtime.SimulationView.create(None)
    assert raised.value.code == runtime.StatusCode.INVALID_ARGUMENT
