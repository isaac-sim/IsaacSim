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

"""Engine writes and reads from outside a participant during a run, which a local context takes to PhysX at once."""

from __future__ import annotations

import functools
import math
import threading
import time
from collections.abc import Generator
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.local.bindings import _bindings
from isaacsim.context.physics import PhysicsContext
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.physics.manager import make_physics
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

_HEADER = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""

_BODIES = _HEADER + """
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "A"
{
    double3 xformOp:translate = (0, 5, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "B"
{
    double3 xformOp:translate = (0, 6, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


def _link(name: str, x: float) -> str:
    return f"""
    def Cube "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = ({x}, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}"""


def _revolute(name: str, parent: str, child: str) -> str:
    return f"""
    def PhysicsRevoluteJoint "{name}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {{
        rel physics:body0 = </Robot/{parent}>
        rel physics:body1 = </Robot/{child}>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }}"""


# A fixed-base arm of two driven joints about the vertical axis, so gravity does not move them.
_ARM = (
    _HEADER
    + """
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{"""
    + _link("base", 0.0)
    + _link("link1", 0.5)
    + _link("link2", 1.0)
    + """
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }"""
    + _revolute("joint1", "base", "link1")
    + _revolute("joint2", "link1", "link2")
    + """
}
"""
)

_RATE = RationalRate(60)
_STEPS = 24
_STEP_NS = 1_000_000_000 // 60


def _is_running_refusal(error: StatusError) -> bool:
    return error.code == StatusCode.PRECONDITION_FAILED and bool(dict(error.details).get("simulation_running"))


def _open(scene: str) -> LocalContext:
    context = LocalContext()
    context.create_from_string(scene)
    context.finalize()
    return context


def test_a_batch_of_world_poses_that_physics_does_not_take_as_one_write_is_refused_whole() -> None:
    """Refuse, during a run, poses of transforms that are no bodies in a batch, and engine batches physics cannot commit.

    A pose of such a transform alone is input to the run's stage.
    """
    context = _open(_BODIES)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20_000_000)
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING
                pose = np.array([[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
                with pytest.raises(StatusError) as refused:
                    context.write_batch(
                        [(["/A"], "rigid-body:transforms", pose), (["/B"], "rigid-body:transforms", pose)]
                    )
                assert _is_running_refusal(refused.value), refused.value
                assert not dict(refused.value.details).get("scalar_fallback")
                # One pose of a body and a transform, which physics finds only in part, is refused with nothing applied.
                with pytest.raises(StatusError) as refused:
                    context.write(["/Cube", "/A"], "rigid-body:transforms", np.full((2, 7), 9.0, np.float32))
                assert refused.value.code == StatusCode.NOT_FOUND, refused.value
                # A whole pose of a transform alone, which physics declines, is input to the run.
                context.write("/A", "rigid-body:transforms", pose)
                context.write(
                    "/B", "rigid-body:transforms", np.array([[4.0, 5.0, 6.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
                )
                # A body's velocity and pose have setters that cannot commit together, so their batch fails whole, as
                # while paused.
                with pytest.raises(StatusError) as refused:
                    context.write_batch(
                        [
                            (["/Cube"], "physics:velocity", np.array([[1.0, 0.0, 0.0]], np.float32)),
                            (["/Cube"], "rigid-body:transforms", pose),
                        ]
                    )
                assert refused.value.code == StatusCode.NOT_SUPPORTED, refused.value
                assert not dict(refused.value.details).get("scalar_fallback")
            finally:
                simulation.pause()
            assert simulation.wait_until_paused(timeout_ns=10_000_000_000)
            # The run takes the stage input at its next step, which a pause can precede.
            simulation.step(_STEP_NS)
            # Only the poses written alone moved the transforms, and the body kept its velocity.
            np.testing.assert_allclose(
                context.read(["/A", "/B"], "rigid-body:transforms").numpy(),
                [[1, 2, 3, 0, 0, 0, 1], [4, 5, 6, 0, 0, 0, 1]],
                atol=1e-6,
            )
            assert context.read("/Cube", "physics:velocity").numpy()[0, 0] == 0.0
            np.testing.assert_allclose(context.read("/Cube", "rigid-body:transforms").numpy()[0, :2], [0, 0], atol=1e-3)
            simulation.stop()
    finally:
        context.close()


def test_a_usd_context_engine_write_during_a_run_is_a_stage_edit_that_physics_takes_at_its_next_attach() -> None:
    """Keep the running engine's mass, show the written mass to the stage's context, and take it in the next run.

    A velocity, which physics computes, is refused.
    """
    owner = make_usd_context(Backend.OVSTAGE)
    owner.create_from_string(_BODIES)
    try:
        with closing(make_local_context(owner.stage_id, Backend.OVSTAGE)) as engine:
            with make_simulation(owner.stage_id) as simulation:
                simulation.create()
                simulation.attach_participant("physics", make_physics(), position=1)
                simulation.step_to(_STEP_NS)
                assert engine.read("/Cube", "rigid-body:masses").numpy()[0] == 1.0
                owner.write("/Cube", "rigid-body:masses", np.array([[5.0]], np.float32))
                with pytest.raises(StatusError) as refused:
                    owner.write("/Cube", "physics:velocity", np.array([[1.0, 0.0, 0.0]], np.float32))
                assert refused.value.code == StatusCode.PRECONDITION_FAILED, refused.value
                simulation.step_to(2 * _STEP_NS)
                # The stage's context reads its edit back, and the running engine keeps its mass.
                assert owner.read("/Cube", "rigid-body:masses").numpy()[0] == 5.0
                assert engine.read("/Cube", "rigid-body:masses").numpy()[0] == 1.0
                simulation.stop()
            with make_simulation(owner.stage_id) as second:
                second.create()
                second.attach_participant("physics", make_physics(), position=1)
                second.step_to(_STEP_NS)
                assert engine.read("/Cube", "rigid-body:masses").numpy()[0] == 5.0
                second.stop()
    finally:
        owner.close()


def test_rewriting_an_unchanged_stage_pose_preserves_program_control_of_a_kinematic_body() -> None:
    """Keep the engine pose when a stage writer republishes the same kinematic pose."""
    stage = _BODIES.replace(
        "float physics:mass = 1", "bool physics:kinematicEnabled = true\n    float physics:mass = 1"
    )
    with closing(make_usd_context(Backend.OVSTAGE)) as owner:
        owner.create_from_string(stage)
        with make_simulation(owner.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(2 * _STEP_NS)
            engine = PhysicsContext()
            pose = np.array([[12, 0, 2, 0, 0, 0, 1]], dtype=np.float32)
            engine.write("/Cube", "rigid-body:transforms", pose)

            stage_pose = np.eye(4).reshape(1, 4, 4)
            stage_pose[0, 3, :3] = [0, 0, 2]
            owner.write("/Cube", "omni:xform", stage_pose)
            simulation.step_to(3 * _STEP_NS)
            np.testing.assert_allclose(engine.read("/Cube", "rigid-body:transforms").numpy(), pose)
            simulation.stop()


class _SlowStart(PythonParticipant):
    """A Python participant whose initialization signals that it began, then waits until released."""

    def __init__(self) -> None:
        def task(_data: Any) -> Generator[None, None, None]:
            while True:
                yield

        super().__init__(task, rate=_RATE)
        self.began = threading.Event()
        self.release = threading.Event()

    def initialize(self, view: Any) -> None:
        """Signal, wait until released, then initialize.

        Args:
            view: Activation-scoped simulation view supplied by the runtime.
        """
        self.began.set()
        self.release.wait(timeout=30)
        super().initialize(view)


@pytest.mark.parametrize(("position", "applied"), [(1, False), (3, True)])
def test_an_engine_write_during_startup_needs_physics_attached(position: int, applied: bool) -> None:
    """Write engine data while a participant initializes during the first start: filed once physics attached.

    Participants initialize in position order. Before physics at position 2 has attached, an engine write takes the
    route of a run without physics in this process and is refused; after, it is filed, and physics applies it before
    its first step.

    Args:
        position: Position of the participant that initializes slowly.
        applied: Whether physics has attached by then, so the write is applied.
    """
    context = _open(_BODIES)
    slow = _SlowStart()
    velocity = np.array([[1.0, 2.0, 0.0]], np.float32)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=2)
            simulation.attach_participant("slow", slow, position=position)
            simulation.play()
            try:
                assert slow.began.wait(timeout=30)
                assert simulation.state == SimulationState.RUNNING
                if applied:
                    context.write("/Cube", "physics:velocity", velocity)
                else:
                    with pytest.raises(StatusError) as refused:
                        context.write("/Cube", "physics:velocity", velocity)
                    assert _is_running_refusal(refused.value), refused.value
            finally:
                slow.release.set()
                # Physics applies a filed write before its next step, so it steps before the read.
                deadline = time.monotonic() + 30
                while simulation.current_time == 0 and time.monotonic() < deadline:
                    time.sleep(0.001)
                simulation.pause()
            assert simulation.wait_until_paused(timeout_ns=30_000_000_000)
            horizontal = context.read("/Cube", "physics:velocity").numpy()[0, :2]
            np.testing.assert_allclose(horizontal, velocity[0, :2] if applied else [0.0, 0.0], atol=1e-6)
            simulation.stop()
    finally:
        context.close()


def _command(field: str, step: int) -> np.ndarray:
    """The open-loop command of a step: a function of the step index only."""
    scale = {"dof-position-targets": 0.5, "dof-velocity-targets": 2.0, "dof-actuation-forces": 3.0}[field]
    return np.array([[scale * math.sin(0.3 * step), -scale * math.cos(0.2 * step)]], np.float32)


def _masked(values: np.ndarray, selected: list[int]) -> np.ndarray:
    """A masked payload that writes the selected DOF columns of @p values and keeps the others."""
    mask = np.zeros(values.shape, np.float32)
    mask[:, selected] = 1.0
    return np.stack([values, mask], axis=-1)


def _trajectory(field: str, position: int, mode: str, mask: list[int] | None = None) -> tuple[bytes, list[np.ndarray]]:
    """Run the arm with one controller and return its joint positions after each step, as bytes, and the targets seen.

    Args:
        field: Articulation field the controller writes.
        position: The controller's position, before (1) or after (3) physics at 2.
        mode: ``live`` writes on the controller's activation thread; ``outside`` hands each write to a helper thread,
            which is outside the activation, and waits for it before the activation ends; ``late`` writes each command
            one activation late, on the activation thread; ``none`` writes nothing.
        mask: DOF columns to write through the field's masked form, or all of them in full.

    Returns:
        The DOF positions the reader at position 4 read after each step, as bytes, and the position targets it read.
    """
    context = _open(_ARM)
    positions: list[np.ndarray] = []
    targets: list[np.ndarray] = []
    errors: list[BaseException] = []
    name = f"articulation:{field}" + (":masked" if mask is not None else "")

    def write(step: int) -> None:
        values = _command(field, step)
        context.write("/Robot", name, _masked(values, mask) if mask is not None else values)

    try:
        with make_simulation(context.stage_id) as simulation, ThreadPoolExecutor(max_workers=1) as helper:
            simulation.create()
            simulation.attach_participant("controller", position=position)
            simulation.attach_participant("physics", make_physics(), position=2)
            simulation.attach_participant("reader", position=4)
            controller = simulation.bind_view(SimulationViewContext("controller", rate=_RATE))
            reader = simulation.bind_view(SimulationViewContext("reader", rate=_RATE))

            def control() -> None:
                try:
                    step = 0
                    while controller.step():
                        if mode == "live":
                            write(step)
                        elif mode == "outside":
                            helper.submit(write, step).result()
                        elif mode == "late" and step > 0:
                            write(step - 1)
                        step += 1
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            def read() -> None:
                try:
                    while reader.step():
                        positions.append(context.read("/Robot", "articulation:dof-positions").numpy().copy())
                        targets.append(context.read("/Robot", "articulation:dof-position-targets").numpy().copy())
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            threads = [threading.Thread(target=control), threading.Thread(target=read)]
            for thread in threads:
                thread.start()
            try:
                simulation.step_to(_STEPS * _STEP_NS)
            finally:
                simulation.stop()
                for thread in threads:
                    thread.join(timeout=30)
    finally:
        context.close()
    assert not errors, errors
    assert len(positions) > _STEPS // 2
    return b"".join(row.tobytes() for row in positions[: _STEPS // 2]), targets


_FIELDS = ["dof-position-targets", "dof-velocity-targets", "dof-actuation-forces"]


@functools.cache
def _still(position: int) -> bytes:
    """The arm's trajectory without commands, with the controller at a position, which every command must change."""
    return _trajectory(_FIELDS[0], position, "none")[0]


@pytest.mark.parametrize("position", [1, 3])
@pytest.mark.parametrize("mask", [None, [0]], ids=["full", "masked"])
@pytest.mark.parametrize("field", _FIELDS)
def test_an_outside_controller_writing_during_its_activation_moves_the_arm_bit_for_bit_as_a_live_one(
    field: str, mask: list[int] | None, position: int
) -> None:
    """Drive the arm open-loop from a helper thread during the controller's activation, as from another process.

    The helper's write is a call outside any activation during a run, which the context files as a command that physics
    applies before its next step; the controller's open activation keeps physics from stepping until its step write. So
    the trajectory is the one a controller writing on its activation thread gets, bit for bit, before and after physics.
    A write one activation late gives another trajectory, and writing nothing leaves the arm still.

    Args:
        field: Articulation field the controller writes.
        mask: DOF columns written through the masked form, or None for full writes.
        position: The controller's position around physics at 2.
    """
    live, live_targets = _trajectory(field, position, "live", mask)
    outside, outside_targets = _trajectory(field, position, "outside", mask)
    assert outside == live
    # Each command moves the arm.
    assert live != _still(position)
    if field == "dof-position-targets" and position == 1:
        # The trajectories tell commands apart: a command one activation late moves the arm otherwise.
        late, _ = _trajectory(field, position, "late", mask)
        assert late != live
    if mask is not None and field == "dof-position-targets":
        # The unselected DOF keeps its target.
        for seen in (live_targets, outside_targets):
            assert all(row[0, 1] == seen[0][0, 1] for row in seen)


# The remote controller's process: it joins the host's run with a context over its own copy of the scene and writes
# each step's efforts as plain calls to the host's context, inside its activation, as from any other process.
_REMOTE_CONTROLLER = """
import math, sys
import numpy as np
from isaacsim.context.remote import make_remote_context
from isaacsim.simulation import RationalRate, SimulationViewContext
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

address, scene, position = sys.argv[1], open(sys.argv[2]).read(), int(sys.argv[3])
context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), "sim", deadline_ns=30_000_000_000)
context.create_from_string(scene)
context.finalize()
simulation = context.simulation
simulation.create()
simulation.attach_participant("controller", position=position)
view = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))
step = 0
while view.step():
    efforts = np.array([[3.0 * math.sin(0.3 * step), -3.0 * math.cos(0.2 * step)]], np.float32)
    context.write("/Robot", "articulation:dof-actuation-forces", efforts)
    step += 1
simulation.close()
context.close()
"""


def _remote_trajectory(position: int, tmp_path: Any) -> bytes:
    """Run the arm with the effort controller in another process and return the reader's joint positions as bytes.

    Args:
        position: The controller's position around physics at 2.
        tmp_path: Directory for the scene the other process opens.

    Returns:
        The DOF positions the reader at position 4 read after each step, as bytes.
    """
    import subprocess
    import sys

    from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
    from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

    scene = tmp_path / "arm.usda"
    scene.write_text(_ARM)
    context = _open(_ARM)
    positions: list[np.ndarray] = []
    errors: list[BaseException] = []
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=position)
            simulation.attach_participant("physics", make_physics(), position=2)
            simulation.attach_participant("reader", position=4)
            reader = simulation.bind_view(SimulationViewContext("reader", rate=_RATE))
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            server = SimulationServer.start(
                simulation,
                context,
                SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
            )
            child = subprocess.Popen(
                [sys.executable, "-c", _REMOTE_CONTROLLER, f"127.0.0.1:{listener.port}", str(scene), str(position)]
            )

            def read() -> None:
                try:
                    while reader.step():
                        positions.append(context.read("/Robot", "articulation:dof-positions").numpy().copy())
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            thread = threading.Thread(target=read)
            thread.start()
            try:
                simulation.step_to(_STEPS * _STEP_NS)
            finally:
                simulation.stop()
                thread.join(timeout=30)
                assert child.wait(timeout=60) == 0
                server.shutdown()
    finally:
        context.close()
    assert not errors, errors
    assert len(positions) > _STEPS // 2
    return b"".join(row.tobytes() for row in positions[: _STEPS // 2])


@pytest.mark.parametrize("position", [1, 3])
def test_a_controller_in_another_process_moves_the_arm_bit_for_bit_as_a_live_one(position: int, tmp_path: Any) -> None:
    """Drive the arm's efforts open-loop from another process as a joined participant, before and after physics.

    The other process's context makes plain calls to the host's context, which files each effort as a command that
    physics applies before its next step, which the participant's open activation holds off; so the trajectory is the
    in-process one, bit for bit. Joint targets from another process take this route too, as a remote context sends
    them as given.

    Args:
        position: The controller's position around physics at 2.
        tmp_path: Directory for the scene the other process opens.
    """
    live, _ = _trajectory("dof-actuation-forces", position, "live")
    assert _remote_trajectory(position, tmp_path) == live


@pytest.mark.parametrize("operation", ["write", "read"])
@pytest.mark.parametrize("callers", [2, 4])
def test_physics_keeps_stepping_while_callers_use_engine_data_back_to_back(callers: int, operation: str) -> None:
    """Step physics while several threads write or read engine data back to back.

    Each call holds the run's lease while it uses the engine. Writers wait for the engine long enough that their leases
    overlap, so physics gets its turn only because a waiting step goes before new calls; reads take the same lease
    path, and the read variant shows that callers reading the engine's state back to back do not stop physics either.
    Progress is measured while every caller is still calling.

    Args:
        callers: Number of threads that call.
        operation: Whether the callers write or read the body's velocity.
    """
    context = LocalContext()
    context.create_from_string(_BODIES)
    context.finalize()
    velocity = np.array([[0.5, 0.0, 0.0]], np.float32)
    stop = threading.Event()
    counts = [0] * callers
    failures: list[BaseException] = []

    def write(index: int) -> None:
        # Staggered, so the callers do not start in step.
        time.sleep(0.003 * index)
        try:
            while not stop.is_set():
                if operation == "write":
                    context.write("/Cube", "physics:velocity", velocity)
                else:
                    context.read("/Cube", "physics:velocity")
                counts[index] += 1
        except BaseException as failure:  # noqa: BLE001 - reported by the test thread
            failures.append(failure)

    def all_calling(at_least: int) -> bool:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if all(count >= at_least for count in counts) or failures:
                return not failures
            time.sleep(0.001)
        return False

    threads = [threading.Thread(target=write, args=(index,)) for index in range(callers)]
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(20_000_000)
            simulation.play()
            try:
                for thread in threads:
                    thread.start()
                assert all_calling(20), failures
                # Check both sides repeatedly under contention. Each interval covers 600 steps at 60 Hz.
                interval_ns = 10_000_000_000
                deadline = time.monotonic() + 120.0
                for _ in range(3):
                    start = simulation.current_time
                    before = list(counts)
                    while time.monotonic() < deadline and not failures:
                        if simulation.current_time - start >= interval_ns and all(
                            late > early for early, late in zip(before, counts, strict=True)
                        ):
                            break
                        time.sleep(0.01)
                    else:
                        pytest.fail(
                            f"Insufficient progress. Simulated ns: {simulation.current_time - start}, "
                            f"calls: {before} -> {counts}, failures: {failures}"
                        )
            finally:
                stop.set()
                for thread in threads:
                    thread.join(timeout=30)
                simulation.stop()
    finally:
        context.close()
    assert not failures, failures


# The closed-loop scene: the arm, and a setpoint that a participant publishes each step as its output.
_CLOSED_LOOP = _ARM + """
def Xform "Setpoint"
{
    float value = 0
}
"""

# The controller's law, which the in-process controllers and the other process's run alike: a PD law from the published
# setpoint and the engine's joint positions and velocities to joint efforts.
_LAW = """
import numpy as np


def efforts(setpoint, positions, velocities):
    target = np.array([[setpoint, -setpoint]], np.float32)
    return (np.float32(20.0) * (target - positions) - np.float32(2.0) * velocities).astype(np.float32)


def control(context, previous=None):
    setpoint = np.float32(context.read("/Setpoint", "value").numpy().ravel()[0])
    sample = (
        context.read("/Robot", "articulation:dof-positions").numpy().copy(),
        context.read("/Robot", "articulation:dof-velocities").numpy().copy(),
    )
    # A stale controller acts on the engine sample of its previous step instead, and on its own on its first.
    positions, velocities = previous if previous is not None else sample
    context.write("/Robot", "articulation:dof-actuation-forces", efforts(setpoint, positions, velocities))
    return sample, np.float32(setpoint).tobytes() + sample[0].tobytes() + sample[1].tobytes()
"""
_LAW_NAMESPACE: dict[str, Any] = {}
exec(_LAW, _LAW_NAMESPACE)  # noqa: S102 - the test's own source, which the other process runs too


# The bytes of one step's reads: the setpoint, and two joints' positions and velocities, as float32.
_READ_BYTES = 4 + 2 * 4 + 2 * 4


def _setpoint(step: int) -> np.ndarray:
    """The setpoint the setpoint participant publishes at a step, which changes every step."""
    return np.array([0.4 * math.sin(0.25 * step)], np.float32)


# The remote controller's process: it joins the host's run with a context over its own copy of the scene, and runs the
# controller's law in its activation as plain calls to the host's context, writing the reads it acted on to a file.
_REMOTE_CLOSED_LOOP = _LAW + """
import sys
from isaacsim.context.remote import make_remote_context
from isaacsim.simulation import RationalRate, SimulationViewContext
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

address, scene, position, record = sys.argv[1], open(sys.argv[2]).read(), int(sys.argv[3]), sys.argv[4]
context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), "sim", deadline_ns=30_000_000_000)
context.create_from_string(scene)
context.finalize()
simulation = context.simulation
simulation.create()
simulation.attach_participant("controller", position=position)
view = simulation.bind_view(SimulationViewContext("controller", rate=RationalRate(60)))
reads = []
while view.step():
    _, seen = control(context)
    reads.append(seen)
simulation.close()
context.close()
open(record, "wb").write(b"".join(reads))
"""


def _closed_loop(
    position: int,
    mode: str,
    tmp_path: Any | None = None,
    readers: int = 0,
    statistics: list[tuple[int, int]] | None = None,
) -> tuple[bytes, bytes]:
    """Run the arm under the closed-loop controller and return the joint positions after each step and its reads.

    The setpoint participant at position 1 publishes a new setpoint each step; physics runs at 3; a reader at 5 reads
    the joint positions after each step.

    Args:
        position: The controller's position, before (2) or after (4) physics.
        mode: ``live`` runs the law on the controller's activation thread; ``outside`` runs it on a helper thread,
            outside the activation, during it; ``remote`` runs it in another process as a joined participant;
            ``stale`` runs it live on the previous step's engine sample; ``none`` runs no controller.
        tmp_path: Directory for the scene and the reads of the other process, for ``remote``.
        readers: Host threads that read the joint positions back to back throughout the run.
        statistics: When given, receives the hits and misses of the stage's publish set after the run.

    Returns:
        The first steps' joint positions, as bytes, and the controller's reads of those steps, as bytes.
    """
    import subprocess
    import sys

    from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
    from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

    control = _LAW_NAMESPACE["control"]
    context = _open(_CLOSED_LOOP)
    positions: list[np.ndarray] = []
    seen: list[bytes] = []
    errors: list[BaseException] = []
    stop = threading.Event()
    stepped = threading.Event()
    read_counts = [0] * readers
    try:
        with make_simulation(context.stage_id) as simulation, ThreadPoolExecutor(max_workers=1) as helper:
            simulation.create()
            simulation.attach_participant("setpoint", position=1)
            if mode != "none":
                simulation.attach_participant("controller", position=position)
            simulation.attach_participant("physics", make_physics(), position=3)
            simulation.attach_participant("reader", position=5)
            setpoint = simulation.bind_view(SimulationViewContext("setpoint", rate=_RATE))
            reader = simulation.bind_view(SimulationViewContext("reader", rate=_RATE))
            in_process = mode in ("live", "outside", "stale")
            controller = simulation.bind_view(SimulationViewContext("controller", rate=_RATE)) if in_process else None
            server = None
            child = None
            record = None
            if mode == "remote":
                scene = tmp_path / "closed_loop.usda"
                scene.write_text(_CLOSED_LOOP)
                record = tmp_path / f"reads_{position}.bin"
                listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
                server = SimulationServer.start(
                    simulation,
                    context,
                    SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
                )
                child = subprocess.Popen(
                    [
                        sys.executable,
                        "-c",
                        _REMOTE_CLOSED_LOOP,
                        f"127.0.0.1:{listener.port}",
                        str(scene),
                        str(position),
                        str(record),
                    ]
                )

            def publish() -> None:
                try:
                    step = 0
                    while setpoint.step():
                        context.write("/Setpoint", "value", _setpoint(step))
                        step += 1
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            def run_controller() -> None:
                try:
                    previous = None
                    while controller.step():
                        if mode == "outside":
                            _, reads = helper.submit(control, context).result()
                        else:
                            sample, reads = control(context, previous if mode == "stale" else None)
                            previous = sample
                        seen.append(reads)
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            def read() -> None:
                try:
                    while reader.step():
                        positions.append(context.read("/Robot", "articulation:dof-positions").numpy().copy())
                        stepped.set()
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            def read_back_to_back(index: int) -> None:
                # From the first step on, once physics has attached, so every read is of the running engine.
                while not stepped.wait(timeout=0.01):
                    if stop.is_set():
                        return
                try:
                    while not stop.is_set():
                        context.read("/Robot", "articulation:dof-positions")
                        read_counts[index] += 1
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            threads = [threading.Thread(target=publish), threading.Thread(target=read)]
            if in_process:
                threads.append(threading.Thread(target=run_controller))
            threads += [threading.Thread(target=read_back_to_back, args=(index,)) for index in range(readers)]
            for thread in threads:
                thread.start()
            try:
                simulation.step_to(_STEPS * _STEP_NS)
            finally:
                stop.set()
                simulation.stop()
                for thread in threads:
                    thread.join(timeout=30)
                if child is not None:
                    assert child.wait(timeout=60) == 0
                if server is not None:
                    server.shutdown()
            if statistics is not None:
                statistics.append(_bindings._publish_set_statistics(context.stage_id))
            if record is not None:
                raw = record.read_bytes()
                seen = [raw[index : index + _READ_BYTES] for index in range(0, len(raw), _READ_BYTES)]
    finally:
        context.close()
    assert not errors, errors
    assert all(count > 0 for count in read_counts), read_counts
    assert len(positions) > _STEPS // 2
    if mode != "none":
        assert len(seen) > _STEPS // 2
    return b"".join(row.tobytes() for row in positions[: _STEPS // 2]), b"".join(seen[: _STEPS // 2])


@pytest.mark.parametrize("position", [2, 4])
def test_a_closed_loop_controller_reads_and_acts_alike_in_its_activation_outside_it_and_in_another_process(
    position: int, tmp_path: Any
) -> None:
    """Run a PD controller on the published setpoint and the engine's joint state, before and after physics.

    In its activation, the controller's reads are exact for the activation's time: the setpoint the participant before
    it published, and the engine's state after physics' last step. A helper thread's calls during the activation, and
    another process's plain calls, read the same values: the activation's lease keeps physics from stepping, and the
    published state is the activation's input. So the reads and the trajectory are equal bit for bit in the three
    modes. The controller moves the arm, and acting on the previous step's engine sample moves it otherwise.

    Args:
        position: The controller's position around physics at 3.
        tmp_path: Directory for the scene and the reads of the other process.
    """
    live, live_reads = _closed_loop(position, "live")
    counts: list[tuple[int, int]] = []
    outside, outside_reads = _closed_loop(position, "outside", statistics=counts)
    remote, remote_reads = _closed_loop(position, "remote", tmp_path, statistics=counts)
    assert outside_reads == live_reads
    assert remote_reads == live_reads
    assert outside == live
    assert remote == live
    # Reads outside the activation and from the other process take the engine's published rows once physics published
    # them; the rest come from the engine.
    for mode, (hits, misses) in zip(("outside", "remote"), counts, strict=True):
        print(f"closed loop at {position}, {mode}: {hits} hits, {misses} misses, rate {hits / (hits + misses):.3f}")
        assert hits > 0, (mode, hits, misses)
    assert live != _closed_loop(position, "none")[0]
    assert _closed_loop(position, "stale")[0] != live


def test_a_controller_in_another_process_finishes_its_steps_while_host_threads_read_the_engine_back_to_back(
    tmp_path: Any,
) -> None:
    """Run the other process's closed-loop controller while two host threads read the engine back to back.

    The readers' calls wait for the engine, holding the run's lease; a physics step waiting for the leases goes before
    new calls, and the controller's own plain calls during its open activation never wait behind one, so the run
    completes, and the readers, which only read, leave the trajectory as it is without them.

    Args:
        tmp_path: Directory for the scene and the reads of the other process.
    """
    alone, _ = _closed_loop(2, "remote", tmp_path)
    assert _closed_loop(2, "remote", tmp_path, readers=2)[0] == alone


def test_an_articulation_built_and_driven_from_a_host_thread_during_a_run_reads_its_metadata_from_the_engine() -> None:
    """Wrap the arm and set one joint's target from a host thread while the run plays.

    The wrapper reads the articulation's DOF count, paths and shapes, which only the engine serves, and the masked
    setter reads the targets' shape too; outside a participant during a run, those reads come from the engine as the
    setter's write goes to it. The other joint keeps its target.
    """
    from isaacsim.client.prims.physics import Articulation

    context = _open(_ARM)
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(_STEP_NS)
            before = context.read("/Robot", "articulation:dof-position-targets").numpy().copy()
            simulation.play()
            try:
                assert simulation.state == SimulationState.RUNNING
                arm = Articulation(context, "/Robot")
                assert arm.num_dofs == 2
                arm.set_dof_position_targets(np.array([[0.3]], np.float32), dof_indices=[1])
            finally:
                simulation.pause()
            assert simulation.wait_until_paused(timeout_ns=10_000_000_000)
            # Physics applies the filed write before its next step, which the run may not take before it pauses. Physics'
            # step times are 1/60 s multiples rounded to the nearest nanosecond, so a step of 1/60 s rounded down can end
            # 1 ns before its next one; one rounded up always reaches it.
            simulation.step(_STEP_NS + 1)
            after = context.read("/Robot", "articulation:dof-position-targets").numpy()
            assert after[0, 0] == before[0, 0]
            assert after[0, 1] == pytest.approx(0.3)
            simulation.stop()
    finally:
        context.close()
