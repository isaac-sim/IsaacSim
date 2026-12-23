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

"""A remote caller of a Newton host gets what host code gets from the same call at the same simulation boundary.

The host runs a configured Newton participant with the MuJoCo-Warp solver on the CPU, as the microduck demo does, over
two identical copies of an arm, ``/R`` and ``/H``. A remote client, stage-free or with a companion stage, calls through
the host's SimulationServer on ``/R``; host code makes the same call on the host's context for ``/H``. Calls are pinned
to a paused run or to a run held open by a participant's activation, so values compare as bytes and refusals by code.

Each test id is one parity cell; a cell that reproduces a divergence on this branch is a strict xfail that names the
later change that removes it (plan "local/remote parity under option A": K remote reads from the host).
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import closing, contextmanager
from typing import Any, NamedTuple

import isaacsim.physics.registration as registration
import numpy as np
import pytest
from isaacsim.client.prims.physics import Articulation
from isaacsim.common.interfaces import IData
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import MuJoCoSolverConfig, NewtonConfig
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import (
    RationalRate,
    SimulationViewContext,
    StatusError,
    make_simulation,
)
from isaacsim.transport.grpc import (
    GrpcConnection,
    GrpcConnectionConfig,
    GrpcListener,
    GrpcListenerConfig,
)
from isaacsim_test import SIMULATION_STAGE_HEADER


def _copy(name: str) -> str:
    """A copy of the scene under ``/name``: a fixed-base arm of two driven joints that gravity loads, no colliders."""

    def link(link: str, x: float) -> str:
        return f"""
        def Xform "{link}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {{
            float physics:mass = 1
            float3 physics:diagonalInertia = (0.01, 0.01, 0.01)
            double3 xformOp:translate = ({x}, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}"""

    def revolute(joint: str, parent: str, child: str) -> str:
        return f"""
        def PhysicsRevoluteJoint "{joint}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
        {{
            rel physics:body0 = </{name}/Robot/{parent}>
            rel physics:body1 = </{name}/Robot/{child}>
            uniform token physics:axis = "Y"
            point3f physics:localPos0 = (0.25, 0, 0)
            point3f physics:localPos1 = (-0.25, 0, 0)
            float drive:angular:physics:stiffness = 50
            float drive:angular:physics:damping = 5
        }}"""

    return f"""
def Xform "{name}"
{{
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {{{link("base", 0.0)}{link("link1", 0.5)}{link("link2", 1.0)}
        def PhysicsFixedJoint "root"
        {{
            rel physics:body1 = </{name}/Robot/base>
        }}{revolute("joint1", "base", "link1")}{revolute("joint2", "link1", "link2")}
    }}
}}
"""


_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene"
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}
""" + _copy("R") + _copy("H")
_RATE = RationalRate(60)
_TICK_NS = 1_000_000_000 // 60
_TIMEOUT_NS = 420_000_000_000


def _f32(values: Any) -> np.ndarray:
    return np.array(values, np.float32)


# The flags a refusal carries over the wire (Status.cpp of isaacsim.protocol.ovsim).
_FLAGS = ("simulation_running", "unpublished", "scalar_fallback", "incompatible_rows", "run_failed", "run_retired")


class ParityMismatch(AssertionError):
    """A caller's result differs from host code's: the failure a reproduced divergence expects."""


def _same(remote: Any, local: Any, what: str = "") -> None:
    """Raise ParityMismatch unless the remote and the local outcome are equal."""
    if remote != local:
        raise ParityMismatch(f"{what}: remote {remote!r} != local {local!r}")


def _outcome(call: Callable[[], Any]) -> tuple[Any, ...]:
    """The result of a call: ``("OK", arrays as dtype, shape and bytes)``, or ``("ERR", code, flags)`` of its refusal."""
    try:
        value = call()
    except StatusError as error:
        details = dict(error.details)
        return (
            "ERR",
            error.code.name,
            frozenset(flag for flag in _FLAGS if details.get(flag)),
        )
    values = value if isinstance(value, (list, tuple)) else [value]
    arrays = [np.asarray(item.numpy()) for item in values]
    return "OK", [(str(array.dtype), array.shape, array.tobytes()) for array in arrays]


@pytest.fixture(autouse=True)
def _restore_active_engines() -> Iterator[None]:
    """Reactivate the engines that were active before each test, as selecting Newton deactivates the others.

    Yields:
        Control while the test runs.
    """
    active = {
        registration.get_simulation_name(simulation_id)
        for simulation_id in registration.get_simulation_ids()
        if registration.is_simulation_active(simulation_id)
    }
    yield
    for simulation_id in registration.get_simulation_ids():
        if registration.get_simulation_name(simulation_id) in active:
            registration.activate_simulation(simulation_id)


class _Host(NamedTuple):
    hosted: LocalContext
    simulation: Any
    hold: threading.Event
    held: threading.Event


@contextmanager
def _serve(companion: bool) -> Iterator[tuple[_Host, IData]]:
    """Serve the scene from a host stepped once with Newton's MuJoCo-Warp solver on the CPU, and join it.

    Args:
        companion: Whether the client has a companion stage, or is stage-free.

    Yields:
        The host, and the client's context.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.rate = _RATE
    config.engine_config = NewtonConfig(device="cpu", solver=MuJoCoSolverConfig())
    config.hierarchy_computation_model = "cpu"
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    try:
        with closing(make_physics(config)) as physics:
            # Data calls use the one engine selected for the process, as an application that runs Newton selects it.
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                hosted.stage_id,
                startup_timeout_ns=_TIMEOUT_NS,
                activation_timeout_ns=_TIMEOUT_NS,
            ) as simulation:
                simulation.create()
                # A participant whose activation the test can hold open, which keeps the run running without a step.
                simulation.attach_participant("holder", position=1)
                simulation.attach_participant("physics", physics, position=2)
                holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))

                failures: list[BaseException] = []

                def drive() -> None:
                    try:
                        while holder.step():
                            if not hold.is_set():
                                held.set()
                                hold.wait()
                    except BaseException as error:  # noqa: BLE001 - reported by the test thread
                        failures.append(error)

                worker = threading.Thread(target=drive)
                worker.start()
                listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
                server = SimulationServer.start(simulation, hosted, SimulationServerConfig("sim", [listener]))
                try:
                    simulation.step(_TICK_NS)
                    connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                    if companion:
                        client = make_remote_context(connection, "sim")
                        client.create_from_string(_SCENE)
                        client.finalize()
                    else:
                        client = make_remote_context(connection, "sim", stage_free=True)
                    try:
                        yield _Host(hosted, simulation, hold, held), client
                    finally:
                        client.close()
                finally:
                    hold.set()
                    simulation.stop()
                    worker.join(timeout=30)
                    server.shutdown()
                assert not worker.is_alive(), "the holder did not end with the run"
                assert not failures, failures
    finally:
        hosted.close()


@contextmanager
def _boundary(host: _Host, state: str) -> Iterator[None]:
    """Pin the calls of the block to a ``paused`` run or to one ``held`` open by the holder's activation."""
    if state == "paused":
        yield
        return
    host.hold.clear()
    host.held.clear()
    failures: list[BaseException] = []

    def step() -> None:
        try:
            host.simulation.step(_TICK_NS)
        except BaseException as error:  # noqa: BLE001 - reported by the test thread
            failures.append(error)

    stepping = threading.Thread(target=step)
    stepping.start()
    try:
        assert host.held.wait(timeout=60), failures
        yield
    finally:
        host.hold.set()
        stepping.join(timeout=60)
    assert not stepping.is_alive(), "the held step did not end"
    if failures:
        raise failures[0]


_CLIENTS = pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
_STATES = pytest.mark.parametrize("state", ["paused", "held"])


def _kept_result(data: IData, copy: str) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Keep a DOF-position result, write other positions and read them.

    Args:
        data: The client or the host's context.
        copy: The scene copy, ``R`` or ``H``.

    Returns:
        The kept array, a copy of it taken when read, the positions written and the positions read afterwards.
    """
    kept = np.asarray(data.read(f"/{copy}/Robot", "articulation:dof-positions").numpy())
    taken = kept.copy()
    written = taken + _f32([[0.25, -0.5]])
    data.write(f"/{copy}/Robot", "articulation:dof-positions", written)
    second = np.asarray(data.read(f"/{copy}/Robot", "articulation:dof-positions").numpy()).copy()
    return kept, taken, written, second


@pytest.mark.parametrize("state", ["paused", "held"])
@pytest.mark.parametrize("caller", ["local", "stage-free", "companion"])
def test_a_kept_dof_position_result_keeps_its_values_after_the_positions_change(caller: str, state: str) -> None:
    """A DOF-position result a caller keeps holds the values read, after the caller writes and reads the positions.

    The write is a command physics applies before its next step, so the second read holds the positions from before
    it, and nothing in the turn overwrites the engine buffer that a paused local result shares.

    Args:
        caller: Host code, or a client with or without a companion stage.
        state: The simulation boundary of the calls.
    """
    with _serve(caller == "companion") as (host, client):
        with _boundary(host, state):
            kept, taken, written, second = _kept_result(
                host.hosted if caller == "local" else client,
                "H" if caller == "local" else "R",
            )
    # The write is pending: the second read holds the positions from before it.
    np.testing.assert_array_equal(second, taken)
    assert not np.allclose(second, written)
    # A remote result is a copy, as the kept result of host code is expected to be.
    _same(kept.tolist(), taken.tolist(), "kept result after the positions changed")


@_CLIENTS
@_STATES
def test_gravity_compensation_forces_are_refused_alike(companion: bool, state: str) -> None:
    """Newton's articulation serves no gravity compensation forces, which Pink reads: refused as for host code.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the read.
    """

    def query(data: IData, copy: str) -> Any:
        return Articulation(data, f"/{copy}/Robot").get_dof_gravity_compensation_forces()

    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote = _outcome(lambda: query(client, "R"))
            local = _outcome(lambda: query(host.hosted, "H"))
    assert local == ("ERR", "NOT_SUPPORTED", frozenset()), local
    _same(remote, local, "gravity compensation forces")


@_CLIENTS
@_STATES
def test_a_reset_reads_back_as_host_codes_in_one_batch(companion: bool, state: str) -> None:
    """Reset an articulation's seven fields as microduck does, then read four state fields in one batch.

    The batch reads back what host code's batch reads after the same reset, bit for bit. The reset is commands physics
    applies before its next step, so the same turn reads the state from before it (decision U8: microduck reads back
    after the applied reset).

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the calls.
    """

    def reset(data: IData, copy: str) -> Any:
        robot = Articulation(data, f"/{copy}/Robot")
        positions = _f32([[0.3, -0.2]])
        robot.set_dof_positions(positions)
        robot.set_dof_velocities(_f32([[0.5, 0.25]]))
        robot.set_dof_position_targets(positions)
        robot.set_dof_velocity_targets(_f32([[0, 0]]))
        robot.set_dof_efforts(_f32([[0, 0]]))
        robot.set_world_poses(positions=_f32([[0, 0, 0.5]]), orientations=_f32([[0, 0, 0, 1]]), rotation_format="xyzw")
        robot.set_velocities(linear_velocities=_f32([[0, 0, 0]]), angular_velocities=_f32([[0, 0, 0]]))
        return data.read_batch(
            robot.paths,
            [
                "articulation:root-transforms",
                "articulation:root-velocities",
                "articulation:dof-positions",
                "articulation:dof-velocities",
            ],
        )

    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote = _outcome(lambda: reset(client, "R"))
            local = _outcome(lambda: reset(host.hosted, "H"))
    assert local[0] == "OK", local
    assert np.frombuffer(local[1][2][2], np.float32).tolist() != pytest.approx([0.3, -0.2])
    _same(remote, local, "reset read-back")
