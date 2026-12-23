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

"""A remote write takes the outcome that the same call from host code takes on the host's context.

The host's stage holds two identical copies of a scene, ``/R`` and ``/H``. A remote client, stage-free or with a
companion stage, writes to ``/R`` through the host's SimulationServer, and host code makes the same call on the host's
context for ``/H``. Each pair of calls must give the same status code and transported flags, and the two copies the
same state afterwards. The bodies have no colliders, so the copies do not touch.

PhysX is registered in this process, so a host without PhysX attached to its stage classifies articulation fields by
the engine catalog, as host code does. The suite of isaacsim.context.remote covers a host with no engine registered.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any, NamedTuple

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.client.prims.physics import Articulation, RigidBody
from isaacsim.common.interfaces import IData
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import make_physics
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import (
    RationalRate,
    SimulationState,
    SimulationViewContext,
    StatusCode,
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

_HEADER = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""


def _copy(name: str) -> str:
    """A copy of the scene under ``/name``: a fixed-base arm of two driven joints, two free bodies and a plain Xform."""

    def link(link: str, x: float) -> str:
        return f"""
        def Cube "{link}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {{
            double size = 0.2
            float physics:mass = 1
            double3 xformOp:translate = ({x}, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}"""

    def revolute(joint: str, parent: str, child: str) -> str:
        return f"""
        def PhysicsRevoluteJoint "{joint}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
        {{
            rel physics:body0 = </{name}/Robot/{parent}>
            rel physics:body1 = </{name}/Robot/{child}>
            uniform token physics:axis = "Z"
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
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Cube "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, 4, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Xform "Plain"
    {{
        double3 xformOp:translate = (0, 5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
"""


_SCENE = _HEADER + _copy("R") + _copy("H")
_RATE = RationalRate(60)
_TICK_NS = 1_000_000_000 // 60
# The flags a refusal carries over the wire (Status.cpp of isaacsim.protocol.ovsim).
_FLAGS = (
    "simulation_running",
    "unpublished",
    "scalar_fallback",
    "incompatible_rows",
    "run_failed",
    "run_retired",
)


def _f32(values: Any) -> np.ndarray:
    return np.array(values, np.float32)


class _Call(NamedTuple):
    """A raw data call of one family of computed fields, and the attribute that shows its effect."""

    prim: str
    attribute: str
    values: np.ndarray
    observed: str


# Every family of computed fields, the names a host keeps as on develop, and an int64 whole property.
_CALLS = {
    "whole pose": _Call(
        "Body",
        "rigid-body:transforms",
        _f32([[1, 2, 3, 0, 0, 0, 1]]),
        "rigid-body:transforms",
    ),
    "partial pose": _Call("Other", "rigid-body:transforms", _f32([[4, 5, 6]]), "rigid-body:transforms"),
    "Xform pose": _Call("Plain", "rigid-body:transforms", _f32([[7, 8, 9]]), "rigid-body:transforms"),
    "root pose": _Call(
        "Robot",
        "articulation:root-transforms",
        _f32([[0, 0, 1, 0, 0, 0, 1]]),
        "articulation:root-transforms",
    ),
    "masses": _Call("Body", "rigid-body:masses", _f32([[2]]), "rigid-body:masses"),
    "densities": _Call("Body", "rigid-body:densities", _f32([[3]]), "rigid-body:densities"),
    "inverse masses": _Call("Body", "rigid-body:inv-masses", _f32([[0.5]]), "rigid-body:masses"),
    "whole property": _Call(
        "Robot",
        "articulation:dof-max-velocities",
        _f32([[5, 6]]),
        "articulation:dof-max-velocities",
    ),
    "masked property": _Call(
        "Robot",
        "articulation:dof-dampings:masked",
        _f32([[[7, 1], [0, 0]]]),
        "articulation:dof-dampings",
    ),
    "two-column property": _Call(
        "Robot",
        "articulation:dof-limits",
        _f32([[[-1, 1], [-2, 2]]]),
        "articulation:dof-limits",
    ),
    "int64 property": _Call(
        "Robot",
        "articulation:dof-stiffnesses",
        np.array([[40, 60]], np.int64),
        "articulation:dof-stiffnesses",
    ),
    "masked max forces": _Call(
        "Robot",
        "articulation:dof-max-forces:masked",
        _f32([[[0, 0], [30, 1]]]),
        "articulation:dof-max-forces",
    ),
    "engine targets": _Call(
        "Robot",
        "articulation:dof-position-targets",
        _f32([[0.3, -0.2]]),
        "articulation:dof-position-targets",
    ),
    "masked engine positions": _Call(
        "Robot",
        "articulation:dof-positions:masked",
        _f32([[[0.1, 1], [0, 0]]]),
        "articulation:dof-positions",
    ),
    "engine forces": _Call(
        "Robot",
        "articulation:dof-actuation-forces",
        _f32([[1, 2]]),
        "articulation:dof-actuation-forces",
    ),
    "link inverse masses": _Call("Robot", "articulation:inv-masses", _f32([[1, 1, 1]]), "articulation:masses"),
    "generated transform": _Call("Plain", "xform:local:translation", _f32([[1, 2, 3]]), "xformOp:translate"),
}


def _outcome(call: Callable[[], Any]) -> tuple[str, frozenset[str]]:
    """The code of a call, or ``OK``, and the transported flags its refusal carries."""
    try:
        call()
    except StatusError as error:
        details = dict(error.details)
        return error.code.name, frozenset(flag for flag in _FLAGS if details.get(flag))
    return "OK", frozenset()


def _state(hosted: LocalContext, copy: str, attribute: str, prim: str) -> Any:
    """What the host's context reads of a copy's prim: the numbers, or the refusal's code."""
    try:
        return np.asarray(hosted.read(f"/{copy}/{prim}", attribute).numpy(), np.float64).round(4).tolist()
    except StatusError as error:
        return error.code.name


class _Host(NamedTuple):
    hosted: LocalContext
    simulation: Any
    hold: threading.Event
    held: threading.Event


@contextmanager
def _serve(physx: bool, companion: bool) -> Iterator[tuple[_Host, IData]]:
    """Serve the scene from a host stepped once, through its context, and join it.

    Args:
        physx: Whether PhysX runs on the host's stage, after a participant at position 1.
        companion: Whether the client has a companion stage, or is stage-free.

    Yields:
        The host, and the client's context.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            # A participant whose activation the test can hold open, which keeps the run running without a step.
            simulation.attach_participant("holder", position=1)
            if physx:
                simulation.attach_participant("physics", make_physics(), position=2)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))

            def drive() -> None:
                while holder.step():
                    if not hold.is_set():
                        held.set()
                        hold.wait()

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
    finally:
        hosted.close()


def _compare(host: _Host, client: IData, time: int | None = None) -> None:
    """Make every family's call from the client to ``/R`` and from host code to ``/H``; compare their outcomes.

    Args:
        host: The host.
        client: The client's context.
        time: The time of the calls, or None.
    """
    for family, call in _CALLS.items():
        remote = _outcome(lambda: client.write(f"/R/{call.prim}", call.attribute, call.values, time=time))
        local = _outcome(lambda: host.hosted.write(f"/H/{call.prim}", call.attribute, call.values, time=time))
        assert remote == local, (family, time)


def _compare_states(host: _Host) -> None:
    """Compare what the host's context reads of the two copies for every family."""
    for family, call in _CALLS.items():
        remote = _state(host.hosted, "R", call.observed, call.prim)
        local = _state(host.hosted, "H", call.observed, call.prim)
        assert remote == local, family


_CLIENTS = pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])


@_CLIENTS
@pytest.mark.parametrize("physx", [True, False], ids=["attached", "unattached"])
def test_paused_and_timed_writes_take_the_outcome_of_host_code(physx: bool, companion: bool) -> None:
    """While paused, and at a later time, which both refuse, every family takes the code, flags and state of host code.

    Args:
        physx: Whether PhysX is attached to the host's stage, or only registered.
        companion: Whether the client has a companion stage.
    """
    with _serve(physx, companion) as (host, client):
        assert host.simulation.state == SimulationState.PAUSED
        _compare(host, client)
        host.simulation.step(_TICK_NS)
        _compare_states(host)
        _compare(host, client, time=host.simulation.current_time + _TICK_NS)
        host.simulation.step(2 * _TICK_NS)
        _compare_states(host)


@_CLIENTS
def test_a_timed_velocity_is_refused_as_host_code_is_while_physx_is_attached(companion: bool) -> None:
    """Write a body's velocity at a time while PhysX is attached on the host, from the client and from host code.

    Neither caller has participant identity, so both get the same refusal of the time, before the run's own refusal of
    a velocity that physics computes.

    Args:
        companion: Whether the client has a companion stage.
    """
    velocity = _f32([[1, 2, 3]])
    with _serve(True, companion) as (host, client):
        time = host.simulation.current_time + _TICK_NS
        refusals = []
        for write in (
            lambda: host.hosted.write("/H/Body", "physics:velocity", velocity, time=time),
            lambda: client.write("/R/Body", "physics:velocity", velocity, time=time),
        ):
            with pytest.raises(StatusError) as refused:
                write()
            assert "sets no simulation time" in str(refused.value), refused.value
            refusals.append(refused.value.code)
        assert refusals == [StatusCode.INVALID_ARGUMENT] * 2


@_CLIENTS
def test_writes_during_a_run_with_physx_unattached_take_the_outcome_of_host_code(
    companion: bool,
) -> None:
    """During a run held open by a participant's activation, every family takes host code's outcome and state.

    With PhysX registered but not attached to the host's stage, the catalog names the fields engine data, which a run
    without physics in the host's process refuses, except world poses written alone, which the run takes as stage
    input.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(False, companion) as (host, client):
        host.hold.clear()
        stepping = threading.Thread(target=lambda: host.simulation.step(_TICK_NS))
        stepping.start()
        try:
            assert host.held.wait(timeout=30)
            assert host.simulation.state == SimulationState.RUNNING
            _compare(host, client)
        finally:
            host.hold.set()
            stepping.join(timeout=30)
        host.simulation.step(_TICK_NS)
        _compare_states(host)


@_CLIENTS
def test_writes_after_the_run_ended_take_the_outcome_of_host_code(
    companion: bool,
) -> None:
    """Once the host's run ended, every family takes host code's outcome.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(False, companion) as (host, client):
        host.simulation.stop()
        _compare(host, client)


@_CLIENTS
def test_paused_setters_take_the_outcome_of_host_code(companion: bool) -> None:
    """The public setters of articulations and bodies take host code's outcome and state while paused with PhysX.

    Args:
        companion: Whether the client has a companion stage.
    """
    setters: dict[str, Callable[[IData, str], None]] = {
        "max velocities": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_max_velocities(
            _f32([[3, 4]])
        ),
        "indexed max velocity": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_max_velocities(
            _f32([[9]]), dof_indices=[1]
        ),
        "limits": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_limits(
            _f32([[-1, -2]]), _f32([[1, 2]])
        ),
        "indexed gains": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_gains(
            _f32([[20]]), _f32([[2]]), dof_indices=[0]
        ),
        "indexed targets": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_position_targets(
            _f32([[0.4]]), dof_indices=[0]
        ),
        "positions": lambda data, copy: RigidBody(data, f"/{copy}/Body").set_world_poses(positions=_f32([[1, 1, 1]])),
        "masses": lambda data, copy: RigidBody(data, f"/{copy}/Body").set_masses(_f32([[4]])),
    }
    observed = {
        "articulation:dof-max-velocities": "Robot",
        "articulation:dof-limits": "Robot",
        "articulation:dof-stiffnesses": "Robot",
        "articulation:dof-position-targets": "Robot",
        "rigid-body:transforms": "Body",
        "rigid-body:masses": "Body",
    }
    with _serve(True, companion) as (host, client):
        for name, setter in setters.items():
            remote = _outcome(lambda: setter(client, "R"))
            local = _outcome(lambda: setter(host.hosted, "H"))
            assert remote == local, name
        host.simulation.step(_TICK_NS)
        for attribute, prim in observed.items():
            assert _state(host.hosted, "R", attribute, prim) == _state(host.hosted, "H", attribute, prim), attribute


def test_a_stage_free_masked_target_moves_a_physx_joint_while_paused() -> None:
    """A stage-free client's masked position target reaches PhysX through the host's context and moves the joint."""
    with _serve(True, False) as (host, client):
        before = host.hosted.read("/R/Robot", "articulation:dof-positions").numpy().copy()
        client.write(
            "/R/Robot",
            "articulation:dof-position-targets:masked",
            _f32([[[0.5, 1], [0, 0]]]),
        )
        host.simulation.step(30 * _TICK_NS)
        after = host.hosted.read("/R/Robot", "articulation:dof-positions").numpy()
        assert after[0, 0] > before[0, 0] + 0.1
        # The unselected joint keeps its target, and so stays put.
        np.testing.assert_allclose(after[0, 1], before[0, 1], atol=1e-3)
