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

"""A PythonParticipant and PhysX take part in one host's run from the same joined process.

The host and the joined process run in a child process of their own: a second PhysX in the suite's process, which
other tests also use, would share its state with theirs.
"""

from __future__ import annotations

import os
import subprocess
import sys
from collections.abc import Generator
from typing import Any

import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import make_physics
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import PythonParticipant, RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

_RATE = RationalRate(100)
_TICK_NS = 10_000_000
_SCENE = SIMULATION_STAGE_HEADER + """
def PhysicsScene "physicsScene"
{
}
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Camera "Camera"
{
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


def _camera(time_ns: int) -> np.ndarray:
    """An untyped (1, 16) float64 camera matrix whose x translation is the time in seconds."""
    matrix = np.eye(4)
    matrix[3, 0] = time_ns / 1e9
    matrix[3, 2] = 5.0
    return matrix.reshape(1, 16)


def _run_beside_physx() -> None:
    """Run a host and a joined process in this process, the joined one with a PythonParticipant and PhysX."""
    import isaacsim.physics_engines.physx  # noqa: F401  # registers PhysX

    host = LocalContext()
    host.create_from_string(_SCENE)
    host.finalize()
    seen: list[tuple[int, float]] = []
    holder: dict[str, PythonParticipant] = {}

    def read(view: Any) -> Generator[None, None, None]:
        while True:
            camera = np.asarray(view.read("/Camera", "omni:xform").numpy()).reshape(-1)
            seen.append((holder["reader"].activation.time, float(camera[12])))
            yield None

    def write(view: Any) -> Generator[None, None, None]:
        while True:
            view.write("/Camera", "omni:xform", _camera(holder["camera"].activation.time))
            yield None

    holder["reader"] = PythonParticipant(read, rate=_RATE)
    holder["camera"] = PythonParticipant(write, rate=_RATE)
    simulation = make_simulation(host.stage_id, startup_timeout_ns=120_000_000_000)
    try:
        simulation.create()
        simulation.attach_participant("camera", position=1)
        simulation.attach_participant("physics", position=2, initialization=True)
        simulation.attach_participant("reader", holder["reader"], position=9)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE))
        server = SimulationServer.start(simulation, host, config)
        try:
            connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
            joined_context = make_remote_context(connection, "sim", poll_interval_ns=50_000_000)
            joined_context.create_from_string(_SCENE)
            joined_context.finalize()
            joined = joined_context.simulation
            joined.create()
            joined.attach_participant("camera", holder["camera"], position=1)
            joined.attach_participant("physics", make_physics(), position=2)
            simulation.step(20 * _TICK_NS)
            height = float(np.asarray(host.read("/Cube", "omni:fabric:worldMatrix").numpy()).reshape(-1)[14])
            simulation.stop()
            joined.wait()
            joined.close()
            joined_context.close()
        finally:
            simulation.stop()
            server.shutdown()
    finally:
        simulation.close()
        host.close()
    # The reader saw the camera written for each activation's time at that same time.
    assert len(seen) >= 20
    assert all(x == pytest.approx(t / 1e9) for t, x in seen)
    # PhysX ran in the joined process: the cube fell.
    assert height < 2.0


def test_a_python_participant_runs_beside_physx_in_a_joined_process() -> None:
    """Verify a joined PythonParticipant and PhysX, the process's native participant, take part in one run."""
    # The child imports what this process imports, from the same paths.
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    child = subprocess.run(
        [sys.executable, __file__], capture_output=True, text=True, timeout=300, check=False, env=env
    )
    assert child.returncode == 0, child.stdout[-4000:] + child.stderr[-4000:]


# A fixed-base arm of two driven joints about the vertical axis, so gravity does not move them.
_ARM = SIMULATION_STAGE_HEADER + """
def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
    }
    def Cube "link1" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "joint1" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/link1>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }
}
"""
_ARM_RATE = RationalRate(60)
_ARM_STEPS = 24


def _arm_trajectory(where: str, route: str) -> None:
    """Write the arm's joint target from a view participant and print the series a later host reader saw.

    For the context route the reader reads the joint positions physics reached; for the view route it reads the targets
    back as the host stored them.

    Args:
        where: ``host`` runs the controller in the host, ``joined`` in a stage-free joined process, and ``none`` runs
            no controller.
        route: ``context`` writes each target with its process's context inside the activation, and ``view`` with
            the activation's view.
    """
    import isaacsim.physics_engines.physx  # noqa: F401  # registers PhysX

    contexts: dict[str, Any] = {}
    positions: list[np.ndarray] = []

    def control(view: Any) -> Generator[None, None, None]:
        step = 0
        while True:
            target = np.array([[0.5 * np.sin(0.3 * step)]], np.float32)
            writer = contexts[where] if route == "context" else view
            writer.write("/Robot", "articulation:dof-position-targets", target)
            step += 1
            yield None

    def read(view: Any) -> Generator[None, None, None]:
        while True:
            if route == "context":
                # Engine state is read from the host's context, which physics serves, after physics stepped.
                value = contexts["host"].read("/Robot", "articulation:dof-positions")
            else:
                # PhysX does not yet apply a dof-position-targets write from a view participant, on the host either,
                # so the stored target is what the controller's output changes.
                value = view.read("/Robot", "articulation:dof-position-targets")
            positions.append(np.asarray(value.numpy()).copy())
            yield None

    controller = PythonParticipant(control, rate=_ARM_RATE)
    host = contexts["host"] = LocalContext()
    host.create_from_string(_ARM)
    host.finalize()
    simulation = make_simulation(host.stage_id, startup_timeout_ns=60_000_000_000)
    try:
        simulation.create()
        if where == "host":
            simulation.attach_participant("controller", controller, position=1)
        elif where == "joined":
            # The joined process drives this slot.
            simulation.attach_participant("controller", position=1)
        simulation.attach_participant("physics", make_physics(), position=2)
        simulation.attach_participant("reader", PythonParticipant(read, rate=_ARM_RATE), position=4)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        config = SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_ARM_RATE))
        server = SimulationServer.start(simulation, host, config)
        try:
            if where == "joined":
                connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                joined_context = contexts["joined"] = make_remote_context(
                    connection, "sim", stage_free=True, poll_interval_ns=50_000_000
                )
                joined = joined_context.simulation
                joined.create()
                joined.attach_participant("controller", controller, position=1)
            simulation.step_to(_ARM_STEPS * 1_000_000_000 // 60)
            simulation.stop()
            if where == "joined":
                joined.wait()
                joined.close()
                joined_context.close()
        finally:
            simulation.stop()
            server.shutdown()
    finally:
        simulation.close()
        host.close()
    assert len(positions) > _ARM_STEPS // 2
    print("TRAJECTORY " + b"".join(row.astype(np.float32).tobytes() for row in positions[: _ARM_STEPS // 2]).hex())


def _trajectory_in_child(where: str, route: str = "context") -> str:
    """Run ``_arm_trajectory`` in a child process within 120 s and return the series it printed."""
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    child = subprocess.run(
        [sys.executable, __file__, where, route], capture_output=True, text=True, timeout=120, check=False, env=env
    )
    assert child.returncode == 0, child.stdout[-4000:] + child.stderr[-4000:]
    [line] = [line for line in child.stdout.splitlines() if line.startswith("TRAJECTORY ")]
    return line.split(" ", 1)[1]


@pytest.mark.parametrize("route", ["context", "view"])
def test_a_joint_target_written_in_a_joined_process_reaches_the_host_as_from_the_host(route: str) -> None:
    """Verify a joined view participant's joint targets reach the host bit for bit as a host view participant's do.

    A target written with the process's context inside the activation is a command that physics applies before its
    next step, in either process, so the arm moves along the same trajectory. A target written with the view is the
    activation's output, which a later host participant reads back as the same series of targets; PhysX does not yet
    apply it, as it does not yet apply a host view participant's dof-position-targets write.

    Args:
        route: How the controller writes each target: with its process's context or with its view.
    """
    host = _trajectory_in_child("host", route)
    assert _trajectory_in_child("joined", route) == host
    if route == "context":
        # The commands move the arm.
        assert host != _trajectory_in_child("none")
    else:
        # The series is the controller's targets, not the authored zero.
        targets = np.frombuffer(bytes.fromhex(host), np.float32)
        np.testing.assert_allclose(targets[1:4], 0.5 * np.sin(0.3 * np.arange(1, 4)), rtol=1e-6)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        _arm_trajectory(*sys.argv[1:])
    else:
        _run_beside_physx()
