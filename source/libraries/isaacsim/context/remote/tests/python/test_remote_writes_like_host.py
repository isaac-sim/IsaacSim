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

"""A remote write takes the outcome that the same call from host code takes on a host with no engine.

The host's stage holds two identical copies of a scene, ``/R`` and ``/H``. A remote client, stage-free or with a
companion stage, writes to ``/R`` through the host's SimulationServer, and host code makes the same call on the host's
context for ``/H``. Each pair of calls must give the same status code and transported flags, and the two copies the
same state, with the same publication times, afterwards. No engine is registered, so every computed field is stage
data. The suite of isaacsim.physics_engines.physx covers a host with PhysX.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any, NamedTuple

import numpy as np
import pytest
from isaacsim.client.prims import Prim
from isaacsim.common.interfaces import IData
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import StatusError, make_remote_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import (
    RationalRate,
    SimulationState,
    SimulationViewContext,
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
    """A copy of the scene under ``/name``: an arm of two driven joints, two free bodies and a plain Xform."""

    def link(link: str, x: float) -> str:
        return f"""
        def Xform "{link}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {{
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
            float drive:angular:physics:stiffness = 50
        }}"""

    return f"""
def Xform "{name}"
{{
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {{{link("base", 0.0)}{link("link1", 0.5)}{link("link2", 1.0)}{
        revolute("joint1", "base", "link1")
    }{revolute("joint2", "link1", "link2")}
    }}
    def Xform "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        float physics:mass = 1
        custom quatf[] custom:qq = [(1, 0, 0, 0), (1, 0, 0, 0)]
        custom matrix2d[] custom:mm = [((1, 0), (0, 1))]
        custom float[] custom:f = [1, 2]
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Xform "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {{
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


_SCENE = SIMULATION_STAGE_HEADER + _copy("R") + _copy("H")
_RATE = RationalRate(100)
_TICK_NS = 10_000_000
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
    """A raw data call of one family of computed fields, and the prim attribute that stores its effect."""

    prim: str
    attribute: str
    values: np.ndarray
    stored: tuple[str, str]


# Every family of computed fields, the names a host keeps as on develop, and an int64 whole property.
_CALLS = {
    "whole pose": _Call(
        "Body",
        "rigid-body:transforms",
        _f32([[1, 2, 3, 0, 0, 0, 1]]),
        ("Body", "omni:xform"),
    ),
    "partial pose": _Call("Other", "rigid-body:transforms", _f32([[4, 5, 6]]), ("Other", "omni:xform")),
    "Xform pose": _Call("Plain", "rigid-body:transforms", _f32([[7, 8, 9]]), ("Plain", "omni:xform")),
    "root pose": _Call(
        "Robot",
        "articulation:root-transforms",
        _f32([[0, 0, 1, 0, 0, 0, 1]]),
        ("Robot", "omni:xform"),
    ),
    "masses": _Call("Body", "rigid-body:masses", _f32([[2]]), ("Body", "physics:mass")),
    "densities": _Call("Body", "rigid-body:densities", _f32([[3]]), ("Body", "physics:density")),
    "inverse masses": _Call("Body", "rigid-body:inv-masses", _f32([[0.5]]), ("Body", "physics:mass")),
    "whole property": _Call(
        "Robot",
        "articulation:dof-max-velocities",
        _f32([[5, 6]]),
        ("Robot/joint1", "newton:velocityLimit"),
    ),
    "masked property": _Call(
        "Robot",
        "articulation:dof-dampings:masked",
        _f32([[[0, 0], [7, 1]]]),
        ("Robot/joint2", "drive:angular:physics:damping"),
    ),
    "two-column property": _Call(
        "Robot",
        "articulation:dof-limits",
        _f32([[[-1, 1], [-2, 2]]]),
        ("Robot/joint2", "physics:upperLimit"),
    ),
    "int64 property": _Call(
        "Robot",
        "articulation:dof-stiffnesses",
        np.array([[40, 60]], np.int64),
        ("Robot/joint1", "drive:angular:physics:stiffness"),
    ),
    "engine targets": _Call(
        "Robot",
        "articulation:dof-position-targets",
        _f32([[0.3, -0.2]]),
        ("Robot/joint1", "drive:angular:physics:targetPosition"),
    ),
    "masked engine positions": _Call(
        "Robot",
        "articulation:dof-positions:masked",
        _f32([[[0.1, 1], [0, 0]]]),
        # Write-only: the host's run input refuses it, so neither copy stores a column of it.
        ("Robot", "articulation:dof-positions:masked"),
    ),
    "link inverse masses": _Call(
        "Robot",
        "articulation:inv-masses",
        _f32([[1, 1, 1]]),
        ("Robot/link1", "physics:mass"),
    ),
    "generated transform": _Call(
        "Plain",
        "xform:local:translation",
        _f32([[1, 2, 3]]),
        ("Plain", "xformOp:translate"),
    ),
}


def _outcome(call: Callable[[], Any]) -> tuple[str, frozenset[str]]:
    """The code of a call, or ``OK``, and the transported flags its refusal carries."""
    try:
        call()
    except StatusError as error:
        details = dict(error.details)
        return error.code.name, frozenset(flag for flag in _FLAGS if details.get(flag))
    return "OK", frozenset()


def _state(hosted: LocalContext, copy: str, prim: str, attribute: str) -> Any:
    """What the host's context reads of a copy's prim, with its publication times, or the refusal's code."""
    try:
        values, times = hosted.read_with_timestamps(f"/{copy}/{prim}", attribute)
    except StatusError as error:
        return error.code.name
    return np.asarray(values.numpy(), np.float64).round(4).tolist(), list(times)


class _Host(NamedTuple):
    hosted: LocalContext
    simulation: Any
    hold: threading.Event
    held: threading.Event


@contextmanager
def _serve(
    companion: bool,
    scene: str = _SCENE,
    prepare: Callable[[LocalContext], None] | None = None,
    started: bool = True,
) -> Iterator[tuple[_Host, IData]]:
    """Serve the scene from a host stepped once, or not yet started, through its context, and join it.

    Args:
        companion: Whether the client has a companion stage, or is stage-free.
        scene: The scene, with the copies ``/R`` and ``/H``.
        prepare: Called with the host's context before its simulation is created.
        started: Whether the host's run has started, with one step, before the client joins.

    Yields:
        The host, and the client's context.
    """
    hosted = LocalContext()
    hosted.create_from_string(scene)
    hosted.finalize()
    if prepare:
        prepare(hosted)
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            # A participant whose activation the test can hold open, which keeps the run running without a step.
            simulation.attach_participant("holder", position=1)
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
                if started:
                    simulation.step(_TICK_NS)
                connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                if companion:
                    client = make_remote_context(connection, "sim")
                    client.create_from_string(scene)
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
    """Compare what the two copies store for every family, and when it was published."""
    for family, call in _CALLS.items():
        prim, attribute = call.stored
        assert _state(host.hosted, "R", prim, attribute) == _state(host.hosted, "H", prim, attribute), family


_CLIENTS = pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])


@_CLIENTS
def test_paused_and_timed_writes_take_the_outcome_of_host_code(companion: bool) -> None:
    """While paused, and at a later time, every family takes the code, flags and state that host code takes.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(companion) as (host, client):
        assert host.simulation.state == SimulationState.PAUSED
        _compare(host, client)
        host.simulation.step(_TICK_NS)
        _compare_states(host)
        _compare(host, client, time=host.simulation.current_time + _TICK_NS)
        host.simulation.step(2 * _TICK_NS)
        _compare_states(host)


@_CLIENTS
@pytest.mark.parametrize("state", ["paused", "timed", "running"])
def test_masked_engine_fields_are_refused_with_nothing_of_their_writes_stored(companion: bool, state: str) -> None:
    """A masked field no conversion takes, alone or in a batch with a stage attribute, is refused, storing nothing.

    The client may write it again with another type after the refusal; every attempt reaches the host's run input,
    which refuses the field, so neither the field's raw column nor the batch's other column is stored. A batch during a
    run gets the refusal of its single write, not the scalar fallback of a column the run converts.

    Args:
        companion: Whether the client has a companion stage.
        state: Write while the host pauses, at a time, or during a run held open by a participant's activation.
    """
    masks = {
        "articulation:dof-positions:masked": _f32([[[0.1, 1], [0, 0]]]),
        "articulation:inv-masses:masked": _f32([[[1, 1], [1, 1], [1, 1]]]),
    }
    with _serve(companion) as (host, client):
        time = {"time": host.simulation.current_time + _TICK_NS} if state == "timed" else {}
        outcomes = []
        stepping = threading.Thread(target=lambda: host.simulation.step(_TICK_NS))
        if state == "running":
            host.hold.clear()
            stepping.start()
            assert host.held.wait(timeout=30)
        try:
            for name, mask in masks.items():
                single = _outcome(lambda: client.write("/R/Robot", name, mask, **time))
                batch = _outcome(
                    lambda: client.write_batch(
                        [(["/R/Robot"], name, mask), (["/R/Plain"], "custom:sibling", _f32([[4]]))], **time
                    )
                )
                outcomes.append((name, single, batch))
        finally:
            host.hold.set()
            if stepping.is_alive():
                stepping.join(timeout=30)
        for name, single, batch in outcomes:
            assert single == ("INVALID_ARGUMENT", frozenset()), name
            assert batch == single, name
        host.simulation.step(2 * _TICK_NS)
        for prim, attribute in [("Robot", name) for name in masks] + [("Plain", "custom:sibling")]:
            assert isinstance(_state(host.hosted, "R", prim, attribute), str), attribute


@_CLIENTS
def test_writes_during_a_run_take_the_outcome_and_input_position_of_host_code(
    companion: bool,
) -> None:
    """During a run held open by a participant's activation, every family takes host code's outcome and state.

    The stage input of both lands at the run's earliest open input position, which the held activation keeps past the
    last completed step.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(companion) as (host, client):
        completed = host.simulation.current_time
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
        prim, attribute = _CALLS["whole property"].stored
        _, times = _state(host.hosted, "R", prim, attribute)
        assert times[0] > completed + 1


_POSE = _f32([[1, 2, 3, 0, 0, 0, 1]])

# Batches with world poses, which no engine here takes, as (prims, attribute, values) columns under a copy.
_POSE_BATCHES = {
    "pose and stage attribute": [(["Plain"], "rigid-body:transforms", _POSE), (["Other"], "custom:w", _f32([[3]]))],
    "poses of two prims in one column": [
        (["Plain", "Body"], "rigid-body:transforms", _f32([[1, 2, 3, 0, 0, 0, 1], [4, 5, 6, 0, 0, 0, 1]])),
        (["Other"], "custom:w", _f32([[3]])),
    ],
    "pose and converted property": [
        (["Plain"], "rigid-body:transforms", _POSE),
        (["Robot"], "articulation:dof-max-velocities", _f32([[5, 6]])),
    ],
    "root pose and body pose": [
        (["Robot"], "articulation:root-transforms", _POSE),
        (["Other"], "rigid-body:transforms", _f32([[4, 5, 6, 0, 0, 0, 1]])),
    ],
    "partial pose at a sealed position": [
        (["Plain"], "rigid-body:transforms", _f32([[7, 8, 9]])),
        (["Other"], "rigid-body:transforms", _f32([[4, 5, 6, 0, 0, 0, 1]])),
    ],
    "pose and masked engine field": [
        (["Plain"], "rigid-body:transforms", _POSE),
        (["Robot"], "articulation:dof-positions:masked", _f32([[[0.1, 1], [0, 0]]])),
    ],
    "pose of a prim another column moves": [
        (["Robot"], "omni:xform", np.eye(4).reshape(1, 16)),
        (["Robot/link1"], "rigid-body:transforms", _POSE),
    ],
}

# The code each batch takes: poses that are one input, a partial pose at a position the held activation sealed, a
# field the host's run input refuses, and a pose of a prim another column moves.
_POSE_BATCH_CODES = {
    "pose and stage attribute": "OK",
    "poses of two prims in one column": "OK",
    "pose and converted property": "OK",
    "root pose and body pose": "OK",
    "partial pose at a sealed position": "OUT_OF_RANGE",
    "pose and masked engine field": "INVALID_ARGUMENT",
    "pose of a prim another column moves": "INVALID_ARGUMENT",
}

# What the batches above can change.
_POSE_READS = [
    ("Plain", "omni:xform"),
    ("Plain", "rigid-body:transforms"),
    ("Body", "rigid-body:transforms"),
    ("Other", "rigid-body:transforms"),
    ("Other", "custom:w"),
    ("Robot", "rigid-body:transforms"),
    ("Robot/link1", "rigid-body:transforms"),
    ("Robot/joint1", "newton:velocityLimit"),
]


def _columns(copy: str, batch: list[tuple[list[str], str, np.ndarray]]) -> list[tuple[list[str], str, np.ndarray]]:
    return [([f"/{copy}/{prim}" for prim in prims], attribute, values) for prims, attribute, values in batch]


def _values(host: _Host, copy: str) -> list[Any]:
    """What the host's context reads of a copy for every attribute the pose batches change, without times."""
    return [
        state[0] if isinstance(state, tuple) else state
        for state in (_state(host.hosted, copy, prim, attribute) for prim, attribute in _POSE_READS)
    ]


def _held_run(host: _Host, calls: Callable[[], Any]) -> Any:
    """Make calls during a run held open by a participant's activation, then step past it and return their result."""
    host.hold.clear()
    stepping = threading.Thread(target=lambda: host.simulation.step(_TICK_NS))
    stepping.start()
    try:
        assert host.held.wait(timeout=30)
        result = calls()
    finally:
        host.hold.set()
        stepping.join(timeout=30)
    host.simulation.step(_TICK_NS)
    return result


@_CLIENTS
@pytest.mark.parametrize("name", list(_POSE_BATCHES))
def test_batches_with_world_poses_during_a_run_take_the_outcome_of_host_code(companion: bool, name: str) -> None:
    """During a run with no engine, a batch with world poses takes host code's outcome, state and publication times.

    Args:
        companion: Whether the client has a companion stage.
        name: The batch.
    """
    batch = _POSE_BATCHES[name]
    with _serve(companion) as (host, client):
        remote, local = _held_run(
            host,
            lambda: (
                _outcome(lambda: client.write_batch(_columns("R", batch))),
                _outcome(lambda: host.hosted.write_batch(_columns("H", batch))),
            ),
        )
        assert remote == local == (_POSE_BATCH_CODES[name], frozenset()), name
        for prim, attribute in _POSE_READS:
            assert _state(host.hosted, "R", prim, attribute) == _state(host.hosted, "H", prim, attribute), (
                prim,
                attribute,
            )


@pytest.mark.parametrize("name", [name for name in _POSE_BATCHES if name != "pose of a prim another column moves"])
def test_a_batch_with_world_poses_during_a_run_stores_what_its_single_writes_store_or_nothing(name: str) -> None:
    """During a run with no engine, host code's batch with world poses stores what its columns store as single writes.

    A batch one of whose single writes is refused is refused with that write's code, and stores nothing. A batch that
    poses a prim another column moves is refused, though its single writes are not, and is left out.

    Args:
        name: The batch.
    """
    batch = _POSE_BATCHES[name]
    with _serve(False) as (host, _):
        before = _values(host, "R")
        whole, singles = _held_run(
            host,
            lambda: (
                _outcome(lambda: host.hosted.write_batch(_columns("R", batch))),
                [_outcome(lambda column=column: host.hosted.write(*column)) for column in _columns("H", batch)],
            ),
        )
        refusals = [single for single in singles if single[0] != "OK"]
        if refusals:
            assert whole == refusals[0], name
            # A pose computed from the stage reads with the time of the read, so only values are compared.
            assert _values(host, "R") == before, name
        else:
            assert whole == ("OK", frozenset()), name
            for prim, attribute in _POSE_READS:
                assert _state(host.hosted, "R", prim, attribute) == _state(host.hosted, "H", prim, attribute), (
                    prim,
                    attribute,
                )


@_CLIENTS
def test_values_named_with_a_stored_or_declared_type_keep_their_shape(companion: bool) -> None:
    """Name a type on untyped values only where it keeps their shape, so remote writes take host code's outcome.

    Exact layouts of a stored quaternion and matrix array, and a one-component array read back from host code with its
    components' axis, are written as stored by both clients, which retry a refused write with the stored type. A pose or
    color of rank four, which a type named per prim would flatten, is refused, also through
    ``Prim.set_attribute_values``, which retries with the stored type.

    Args:
        companion: Whether the client has a companion stage.
    """
    calls = {
        "quaternion array": ("custom:qq", _f32([[[0, 0, 0, 1], [0, 1, 0, 0]]]), "OK"),
        "matrix array": ("custom:mm", np.array([[[2, 0, 0, 2]]], np.float64), "OK"),
        "rank-four pose": ("rigid-body:transforms", np.ones((1, 1, 1, 7), np.float32), "INVALID_ARGUMENT"),
        "rank-four color": ("primvars:displayColor", np.ones((1, 1, 1, 3), np.float32), "INVALID_ARGUMENT"),
    }
    with _serve(companion) as (host, client):
        # A one-component array as host code reads it, with an axis of one component per element.
        stored = np.asarray(host.hosted.read("/H/Body", "custom:f").numpy())
        assert stored.shape == (1, 2, 1)
        calls["one-component array"] = ("custom:f", stored + 1, "OK")
        for name, (attribute, values, code) in calls.items():
            remote = _outcome(lambda: client.write("/R/Body", attribute, values))
            local = _outcome(lambda: host.hosted.write("/H/Body", attribute, values))
            assert local == (code, frozenset()), name
            assert remote == local, name
        pose = np.ones((1, 1, 1, 7), np.float32)
        remote = _outcome(lambda: Prim(client, "/R/Body").set_attribute_values("rigid-body:transforms", pose))
        local = _outcome(lambda: Prim(host.hosted, "/H/Body").set_attribute_values("rigid-body:transforms", pose))
        assert remote == local == ("INVALID_ARGUMENT", frozenset())
        host.simulation.step(_TICK_NS)
        for name, (attribute, _, _) in calls.items():
            assert _state(host.hosted, "R", "Body", attribute) == _state(host.hosted, "H", "Body", attribute), name


def _stored_color_copy(name: str) -> str:
    """Two bodies without velocities, cubes with a display color stored as ``float[]`` and without one, a dome light."""
    return f"""
def Xform "{name}"
{{
    def Xform "BodyA" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {{
    }}
    def Xform "BodyB" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {{
    }}
    def Cube "Stored"
    {{
    }}
    def Cube "Bare"
    {{
    }}
    def DomeLight "Dome"
    {{
    }}
}}
"""


def _store_colors_as_float_arrays(hosted: LocalContext) -> None:
    """Store each copy's display color as ``float[]``, which its schema declares as ``color3f[]``."""
    for copy in ("R", "H"):
        hosted.create_prim_attribute([f"/{copy}/Stored"], "primvars:displayColor", "float[]")
        hosted.write([f"/{copy}/Stored"], "primvars:displayColor", np.zeros((1, 3), np.float32))


@_CLIENTS
def test_a_column_stored_with_another_type_keeps_the_other_columns_declared_types(companion: bool) -> None:
    """A batch with a display color stored as ``float[]`` creates its other columns with host code's types.

    The color's declared type, ``color3f[]``, is not the one stored, so the batch named with it is refused, and the
    client sends it again with the color named as stored. New velocities of two bodies and a float64 guide radius are
    created as host code's batch creates them: ``vector3f``, read as ``(2, 3)`` float32, and ``float``.

    Args:
        companion: Whether the client has a companion stage.
    """
    velocities = np.array([[0.0, 0.0, 2.0], [1.0, 0.0, 0.0]])

    def batch(copy: str) -> list[tuple[list[str], str, np.ndarray]]:
        return [
            ([f"/{copy}/Stored"], "primvars:displayColor", _f32([[0, 1, 0]])),
            ([f"/{copy}/BodyA", f"/{copy}/BodyB"], "physics:velocity", velocities),
            ([f"/{copy}/Dome"], "guideRadius", np.array([[2.0]])),
        ]

    scene = SIMULATION_STAGE_HEADER + _stored_color_copy("R") + _stored_color_copy("H")
    with _serve(companion, scene, _store_colors_as_float_arrays) as (host, client):
        remote = _outcome(lambda: client.write_batch(batch("R")))
        local = _outcome(lambda: host.hosted.write_batch(batch("H")))
        host.simulation.step(_TICK_NS)
        assert local == ("OK", frozenset()), local
        assert remote == local, remote
        for copy in ("R", "H"):
            read = np.asarray(host.hosted.read([f"/{copy}/BodyA", f"/{copy}/BodyB"], "physics:velocity").numpy())
            assert (read.dtype, read.shape) == (np.float32, (2, 3)), (copy, read.dtype, read.shape)
            np.testing.assert_array_equal(read, velocities.astype(np.float32))
            radius = host.hosted.read_attributes([f"/{copy}/Dome"], ["guideRadius"]).columns[0].type_name
            assert radius == "float", (copy, radius)


@_CLIENTS
@pytest.mark.parametrize("batch", [False, True], ids=["write", "batch"])
def test_a_remote_write_to_prims_that_store_another_type_and_prims_that_lack_it_is_refused(
    companion: bool, batch: bool
) -> None:
    """A remote client's display colors for a cube that stores them as ``float[]`` and a cube without them are refused.

    The selection has no one stored type, so no retry names one; the write, or the batch with a guide radius, is
    refused with INVALID_ARGUMENT, and nothing of it is written. Host code takes it; write such prims separately.

    Args:
        companion: Whether the client has a companion stage.
        batch: Whether the colors are written in a batch with another column.
    """
    colors = _f32([[0, 1, 0], [1, 0, 0]])
    paths = ["/R/Stored", "/R/Bare"]
    reads = [("Stored", "primvars:displayColor"), ("Bare", "primvars:displayColor"), ("Dome", "guideRadius")]
    scene = SIMULATION_STAGE_HEADER + _stored_color_copy("R") + _stored_color_copy("H")
    with _serve(companion, scene, _store_colors_as_float_arrays) as (host, client):
        before = [_state(host.hosted, "R", prim, attribute) for prim, attribute in reads]
        if batch:
            remote = _outcome(
                lambda: client.write_batch(
                    [(paths, "primvars:displayColor", colors), (["/R/Dome"], "guideRadius", np.array([[2.0]]))]
                )
            )
        else:
            remote = _outcome(lambda: client.write(paths, "primvars:displayColor", colors))
        host.simulation.step(_TICK_NS)
        assert remote == ("INVALID_ARGUMENT", frozenset()), remote
        assert [_state(host.hosted, "R", prim, attribute) for prim, attribute in reads] == before


def _stored_element_copy(name: str) -> str:
    """An Xform, two more Xforms and a dome light, whose attributes _store_element_types() creates."""
    return f"""
def Xform "{name}"
{{
    def Xform "Typed"
    {{
    }}
    def Xform "A"
    {{
    }}
    def Xform "B"
    {{
    }}
    def DomeLight "Dome"
    {{
    }}
    def Cube "Colored"
    {{
    }}
    def SphereLight "Light"
    {{
    }}
}}
"""


def _store_element_types(hosted: LocalContext) -> None:
    """Store undeclared numbers of several element types, ``float3`` on two prims, and declared attributes another way.

    The guide radius, declared ``float``, is stored as ``double``; the display color, declared ``color3f[]``, as
    ``float[]``; and the light's color, declared ``color3f``, as ``float3``.
    """
    for copy in ("R", "H"):
        for prims, attribute, type_name, values in (
            (["Typed"], "custom:f", "float", np.ones((1, 1), np.float32)),
            (["Typed"], "custom:d", "double", np.ones((1, 1), np.float64)),
            (["Typed"], "custom:i", "int", np.ones((1, 1), np.int32)),
            (["Typed"], "custom:l", "int64", np.ones((1, 1), np.int64)),
            (["Typed"], "custom:m", "float", np.ones((1, 1), np.float32)),
            (["Typed"], "custom:h", "half", np.ones((1, 1), np.float16)),
            (["Typed"], "custom:x", "matrix4d", np.eye(4).reshape(1, 4, 4)),
            (["A", "B"], "custom:v", "float3", np.zeros((2, 3), np.float32)),
            (["Dome"], "guideRadius", "double", np.ones((1, 1), np.float64)),
            (["Colored"], "primvars:displayColor", "float[]", np.zeros((1, 3), np.float32)),
            (["Light"], "inputs:color", "float3", np.zeros((1, 3), np.float32)),
        ):
            paths = [f"/{copy}/{prim}" for prim in prims]
            hosted.create_prim_attribute(paths, attribute, type_name)
            hosted.write(paths, attribute, values)


# Writes whose values have another element type than the one stored, as (prims, attribute, values) under a copy. The
# guide radius is declared ``float``, so the first send names that type, which the stored ``double`` refuses.
_OTHER_ELEMENT_WRITES: dict[str, list[tuple[list[str], str, np.ndarray]]] = {
    "float64 into float": [(["Typed"], "custom:f", np.array([[2.5]], np.float64))],
    "float32 into double": [(["Typed"], "custom:d", _f32([[2.5]]))],
    "int64 into int": [(["Typed"], "custom:i", np.array([[3]], np.int64))],
    "int32 into int64": [(["Typed"], "custom:l", np.array([[3]], np.int32))],
    "int64 into float": [(["Typed"], "custom:f", np.array([[3]], np.int64))],
    "float32 into half": [(["Typed"], "custom:h", _f32([[2.5]]))],
    "float32 into matrix4d": [(["Typed"], "custom:x", _f32(np.eye(4).reshape(1, 4, 4) * 2))],
    "float64 rows into float3 of two prims": [(["A", "B"], "custom:v", np.array([[1.0, 2, 3], [4, 5, 6]]))],
    "float32 into a declared float stored as double": [(["Dome"], "guideRadius", _f32([[2.5]]))],
    "batch of a float64 color whose declared color3f is stored as float3 and a color sent again as float[]": [
        (["Light"], "inputs:color", np.array([[0.0, 1, 0]])),
        (["Colored"], "primvars:displayColor", _f32([[0, 1, 0]])),
    ],
    "batch of a stored float32 column and a float64 one": [
        (["Typed"], "custom:m", _f32([[2.5]])),
        (["Typed"], "custom:f", np.array([[2.5]], np.float64)),
    ],
}


@_CLIENTS
@pytest.mark.parametrize("state", ["paused", "running"])
@pytest.mark.parametrize("name", list(_OTHER_ELEMENT_WRITES))
def test_values_of_another_element_type_than_stored_are_refused_as_host_code_refuses(
    companion: bool, state: str, name: str
) -> None:
    """Untyped values whose element type is not the stored one are refused whole, as host code refuses them.

    The client's retry with the stored type only renames or reshapes values; it converts no element type, so nothing
    of the write or batch is stored.

    Args:
        companion: Whether the client has a companion stage.
        state: Write while the host pauses, or during a run held open by a participant's activation.
        name: The write.
    """
    batch = _OTHER_ELEMENT_WRITES[name]
    scene = SIMULATION_STAGE_HEADER + _stored_element_copy("R") + _stored_element_copy("H")
    reads = [(prim, attribute) for prims, attribute, _ in batch for prim in prims]
    with _serve(companion, scene, _store_element_types) as (host, client):
        before = [_state(host.hosted, "R", prim, attribute) for prim, attribute in reads]

        def calls() -> tuple[Any, Any]:
            if len(batch) == 1:
                return (
                    _outcome(lambda: client.write(*_columns("R", batch)[0])),
                    _outcome(lambda: host.hosted.write(*_columns("H", batch)[0])),
                )
            return (
                _outcome(lambda: client.write_batch(_columns("R", batch))),
                _outcome(lambda: host.hosted.write_batch(_columns("H", batch))),
            )

        if state == "running":
            remote, local = _held_run(host, calls)
        else:
            remote, local = calls()
            host.simulation.step(_TICK_NS)
        assert local == ("INVALID_ARGUMENT", frozenset()), local
        assert remote == local, remote
        after = [_state(host.hosted, "R", prim, attribute) for prim, attribute in reads]
        # A value read at a later time keeps the time it was stored at, so both values and times are compared.
        assert after == before, (before, after)


@_CLIENTS
def test_a_float64_color_stored_as_float_array_before_the_first_start_takes_host_codes_outcome(companion: bool) -> None:
    """Before the host's first start, float64 colors for a ``color3f[]`` stored as ``float[]`` are taken as host code's.

    The declared type is refused, so the client sends the colors again with their own values, which host code converts
    before the first start.

    Args:
        companion: Whether the client has a companion stage.
    """
    scene = SIMULATION_STAGE_HEADER + _stored_element_copy("R") + _stored_element_copy("H")
    colors = np.array([[0.0, 1, 0]])
    with _serve(companion, scene, _store_element_types, started=False) as (host, client):
        remote = _outcome(lambda: client.write("/R/Colored", "primvars:displayColor", colors))
        local = _outcome(lambda: host.hosted.write("/H/Colored", "primvars:displayColor", colors))
        host.simulation.step(_TICK_NS)
        assert local == ("OK", frozenset()), local
        assert remote == local, remote
        stored = [_state(host.hosted, copy, "Colored", "primvars:displayColor") for copy in ("R", "H")]
        assert stored[0] == stored[1], stored


def _colored_copy(name: str) -> str:
    """A copy of the scene with a cube whose display color _store_color_as_float_array() stores, and an Xform's extent."""
    return _copy(name).rstrip().rstrip("}") + """
    def Cube "Colored"
    {
    }
    def Xform "Boxed"
    {
        float3[] extent = [(0, 0, 0), (1, 1, 1)]
    }
}
"""


def _store_color_as_float_array(hosted: LocalContext) -> None:
    """Store each copy's display color of ``Colored`` as ``float[]``, which its schema declares as ``color3f[]``."""
    for copy in ("R", "H"):
        hosted.create_prim_attribute([f"/{copy}/Colored"], "primvars:displayColor", "float[]")
        hosted.write([f"/{copy}/Colored"], "primvars:displayColor", np.zeros((1, 3), np.float32))


_COLOR = (["Colored"], "primvars:displayColor", _f32([[0, 1, 0]]))

# A number that float32 cannot hold: a float64 engine field written as float32 would store 2^24 instead.
_NOT_FLOAT32 = 16777217.0

# Batches of a float64 engine field, which its engine name takes in any floating-point type though it reads as float32,
# and a color the client sends again with its stored type, as (prims, attribute, values) under a copy; the prim and
# attribute that store the field's effect; and the states each is written in.
_ENGINE_FIELD_BATCHES: dict[str, tuple[list[tuple[list[str], str, np.ndarray]], tuple[str, str], tuple[str, ...]]] = {
    "float64 pose and color": (
        [(["Plain"], "rigid-body:transforms", np.array([[_NOT_FLOAT32, 2, 3, 0, 0, 0, 1]])), _COLOR],
        ("Plain", "omni:xform"),
        ("paused", "running"),
    ),
    "float64 root pose and color": (
        [(["Robot"], "articulation:root-transforms", np.array([[0.0, 0, _NOT_FLOAT32, 0, 0, 0, 1]])), _COLOR],
        ("Robot", "omni:xform"),
        ("paused",),
    ),
    "float64 maximum velocities and color": (
        [(["Robot"], "articulation:dof-max-velocities", np.array([[_NOT_FLOAT32, 6]])), _COLOR],
        ("Robot/joint1", "newton:velocityLimit"),
        ("paused",),
    ),
}


@_CLIENTS
@pytest.mark.parametrize(
    ("name", "state"),
    [(name, state) for name, (_, _, states) in _ENGINE_FIELD_BATCHES.items() for state in states],
)
def test_a_column_of_another_element_type_than_its_read_is_sent_again_as_given(
    companion: bool, name: str, state: str
) -> None:
    """A batch's float64 engine field is sent again with the caller's values, beside a renamed color, as host code's.

    The field reads as float32, which is not its write rule, so it is not converted and does not stop the retry of the
    other column; the host takes the batch as host code's.

    Args:
        companion: Whether the client has a companion stage.
        name: The batch.
        state: Write while the host pauses, or during a run held open by a participant's activation.
    """
    batch, (prim, attribute), _ = _ENGINE_FIELD_BATCHES[name]
    scene = SIMULATION_STAGE_HEADER + _colored_copy("R") + _colored_copy("H")
    with _serve(companion, scene, _store_color_as_float_array) as (host, client):

        def calls() -> tuple[Any, Any]:
            return (
                _outcome(lambda: client.write_batch(_columns("R", batch))),
                _outcome(lambda: host.hosted.write_batch(_columns("H", batch))),
            )

        if state == "running":
            remote, local = _held_run(host, calls)
        else:
            remote, local = calls()
            host.simulation.step(_TICK_NS)
        assert local == ("OK", frozenset()), local
        assert remote == local, remote
        host.simulation.step(_TICK_NS)
        assert [_state(host.hosted, copy, "Colored", "primvars:displayColor")[0] for copy in ("R", "H")] == [
            [[[0.0], [1.0], [0.0]]]
        ] * 2
        # The field keeps the caller's float64 values: a value float32 cannot hold reads as host code's does.
        field = [_state(host.hosted, copy, prim, attribute) for copy in ("R", "H")]
        assert field[0][0] == field[1][0], field


@_CLIENTS
def test_a_float64_extent_of_a_prim_whose_schema_declares_none_is_refused_where_host_code_takes_it(
    companion: bool,
) -> None:
    """A float64 ``extent`` of an Xform, which stores it as ``float3[]``, is refused remotely, and nothing is stored.

    The client sends the values with their own type, ``double3[]``, which the host refuses for the stored ``float3[]``,
    and does not convert them to it; host code takes the float64 points.

    Args:
        companion: Whether the client has a companion stage.
    """
    extent = np.array([[[0.0, 0, 0], [2, 2, 2]]])
    scene = SIMULATION_STAGE_HEADER + _colored_copy("R") + _colored_copy("H")
    with _serve(companion, scene) as (host, client):
        before = _state(host.hosted, "R", "Boxed", "extent")
        remote = _outcome(lambda: client.write("/R/Boxed", "extent", extent))
        local = _outcome(lambda: host.hosted.write("/H/Boxed", "extent", extent))
        host.simulation.step(_TICK_NS)
        assert local == ("OK", frozenset()), local
        assert remote == ("INVALID_ARGUMENT", frozenset()), remote
        assert _state(host.hosted, "R", "Boxed", "extent") == before


@_CLIENTS
def test_writes_after_the_run_ended_take_the_outcome_of_host_code(
    companion: bool,
) -> None:
    """Once the host's run ended, every family takes host code's outcome.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(companion) as (host, client):
        host.simulation.stop()
        _compare(host, client)


# Attributes of every typed layout a joined view or a client writes untyped, as host code reads them.
_IDENTITY_4 = "((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))"
_TYPED_ATTRIBUTES = {
    "matrix4d": f"matrix4d m4 = {_IDENTITY_4}",
    "matrix3d": "matrix3d m3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))",
    "matrix2d": "matrix2d m2 = ((1, 0), (0, 1))",
    "double3": "double3 d3 = (1, 2, 3)",
    "float2": "float2 f2 = (1, 2)",
    "float4": "float4 f4 = (1, 2, 3, 4)",
    "quatf": "quatf qf = (1, 0, 0, 0)",
    "quatd": "quatd qd = (1, 0, 0, 0)",
    "color3f": "color3f c3 = (0.1, 0.2, 0.3)",
    "vector3f": "vector3f v3 = (1, 2, 3)",
    "point3d": "point3d p3 = (1, 2, 3)",
    "double": "double d = 1",
    "int": "int i = 1",
    "int64": "int64 l = 1",
    "uint64": "uint64 u = 1",
    "bool": "bool b = 0",
    "token": 'token t = "x"',
    "point3f[]": "point3f[] points = [(0, 0, 0), (1, 1, 1)]",
    "normal3f[]": "normal3f[] normals = [(0, 0, 1), (0, 1, 0)]",
    "texCoord2f[]": "texCoord2f[] uvs = [(0, 0), (1, 1)]",
    "color3f[]": "color3f[] colors = [(0.1, 0.2, 0.3)]",
    "quatf[]": "quatf[] quats = [(1, 0, 0, 0), (1, 0, 0, 0)]",
    "matrix4d[]": f"matrix4d[] frames = [{_IDENTITY_4}, {_IDENTITY_4}]",
    "matrix2d[]": "matrix2d[] planes = [((1, 0), (0, 1)), ((1, 0), (0, 1))]",
    "quatd[]": "quatd[] turns = [(1, 0, 0, 0)]",
    "int[]": "int[] ints = [1, 2]",
    "float[]": "float[] floats = [1, 2, 3]",
    "double[]": "double[] doubles = [1]",
    "bool[]": "bool[] flags = [0, 1]",
    "timecode[]": "timecode[] times = [1, 2]",
}


def _typed_scene() -> str:
    """Two copies, ``/R/T`` and ``/H/T``, of a prim with every attribute of ``_TYPED_ATTRIBUTES``."""
    body = "".join(f"\n        custom {declaration}" for declaration in _TYPED_ATTRIBUTES.values())
    return SIMULATION_STAGE_HEADER + "".join(
        f'def Xform "{copy}"\n{{\n    def Xform "T"\n    {{{body}\n    }}\n}}\n' for copy in ("R", "H")
    )


def _new_values(hosted: LocalContext, flat: bool) -> dict[str, Any]:
    """New values of every typed attribute, in the layout host code reads them, or with each prim's value flattened.

    Args:
        hosted: The host's context.
        flat: Whether to flatten each prim's numbers into one row.

    Returns:
        The values by attribute name.
    """
    values: dict[str, Any] = {}
    for declaration in _TYPED_ATTRIBUTES.values():
        name = declaration.split(" ")[1]
        read = hosted.read("/H/T", name)
        if not hasattr(read, "numpy"):
            values[name] = ["y"]
            continue
        stored = np.asarray(read.numpy())
        new = ~stored if stored.dtype == np.bool_ else stored + 1
        values[name] = new.reshape(new.shape[0], -1) if flat else new
    return values


def _rank_three() -> dict[str, Any]:
    """Untyped values of rank three of several layouts, which a joined view's write refuses whatever the stored type.

    Returns:
        The values by attribute name: a one-component array, a tuple, an array of pairs, a matrix and timecodes.
    """
    return {
        "floats": np.array([[[2], [3], [4]]], np.float32),
        "c3": np.array([[[0.5, 0.5, 0.5]]], np.float32),
        "uvs": np.array([[[1, 2], [3, 4]]], np.float32),
        "m3": np.eye(3).reshape(1, 3, 3) * 2,
        "times": np.array([[[3], [4]]], np.float64),
    }


def _viewer_pose() -> dict[str, Any]:
    """The camera pose viewer control writes through a joined view: a prim's local transform as one row of 16 doubles.

    Returns:
        The values by attribute name.
    """
    pose = np.eye(4)
    pose[3, :3] = (1, 2, 3)
    return {"omni:xform": pose.reshape(1, 16)}


@pytest.mark.parametrize("layout", ["as-read", "flat", "rank three", "viewer pose"])
def test_a_joined_view_writes_typed_attributes_as_a_view_of_host_code_does(layout: str) -> None:
    """A joined view's untyped writes of typed attributes take what a view of host code takes, and store the same.

    Matrices, tuples, quaternions, roles, one-element rows of scalars, tokens written as strings and arrays of tuples
    are written by a view of a stage-free client to ``/R/T`` and by a view of host code to ``/H/T`` in the same
    activation. The client names no type, so the host must not take the structure the values travel in for a declared
    type. Values of rank three, such as arrays of tuples as read, are refused by the joined view's write, which stores
    nothing of them, and the run goes on; flattened, they are taken. The camera pose that viewer control writes,
    ``omni:xform`` as one row of 16 doubles, is taken.

    Args:
        layout: The values: every attribute as host code reads it (``as-read``), with each prim's numbers as one row
            (``flat``), untyped values of rank three of several layouts (``rank three``), or the camera pose viewer
            control writes (``viewer pose``).
    """
    hosted = LocalContext()
    hosted.create_from_string(_typed_scene())
    hosted.finalize()
    values = (
        _viewer_pose()
        if layout == "viewer pose"
        else _rank_three() if layout == "rank three" else _new_values(hosted, layout == "flat")
    )
    before = {
        name: np.asarray(hosted.read("/R/T", name).numpy()) for name, value in values.items() if np.ndim(value) >= 3
    }
    outcomes: dict[str, dict[str, str]] = {"host": {}, "joined": {}}
    failures: list[str] = []
    try:
        with make_simulation(hosted.stage_id, activation_timeout_ns=30_000_000_000) as simulation:
            simulation.create()
            simulation.attach_participant("host", position=1)
            simulation.attach_participant("joined", position=2)
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            server = SimulationServer.start(
                simulation,
                hosted,
                SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
            )
            client = make_remote_context(
                GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}")), "sim", stage_free=True
            )
            joined = client.simulation
            joined.create()
            joined.attach_participant("joined", position=2)
            views = {
                "host": (simulation.bind_view(SimulationViewContext("host", rate=_RATE)), "/H/T"),
                "joined": (joined.bind_view(SimulationViewContext("joined", rate=_RATE)), "/R/T"),
            }

            def drive(side: str) -> None:
                view, path = views[side]
                activations = 0
                try:
                    while view.step():
                        activations += 1
                        if activations == 2:
                            for name, value in values.items():
                                outcomes[side][name] = _outcome(lambda: view.write(path, name, value))[0]
                except StatusError as error:
                    failures.append(f"{side}: {error}")

            workers = [threading.Thread(target=drive, args=(side,)) for side in views]
            for worker in workers:
                worker.start()
            try:
                for _ in range(3):
                    simulation.step(_TICK_NS)
            except StatusError as error:
                failures.append(f"run: {error}")
            finally:
                simulation.stop()
                for worker in workers:
                    worker.join(timeout=30)
                client.close()
                server.shutdown()
            assert not any(worker.is_alive() for worker in workers)
            assert not failures, failures
            assert outcomes["host"] == dict.fromkeys(values, "OK"), outcomes["host"]
            # Values of rank three: arrays of tuples, matrices and one component, as read.
            refused = {name for name, value in values.items() if np.ndim(value) >= 3}
            assert ({"quats", "planes", "points", "frames", "floats", "times"} <= refused) == (
                layout == "as-read"
            ), refused
            assert outcomes["joined"] == {
                name: "INVALID_ARGUMENT" if name in refused else code for name, code in outcomes["host"].items()
            }
            for name, value in values.items():
                if name in refused:
                    assert np.array_equal(np.asarray(hosted.read("/R/T", name).numpy()), before[name]), name
                elif isinstance(value, list):
                    assert hosted.read("/R/T", name) == hosted.read("/H/T", name) == value, name
                else:
                    assert _state(hosted, "R", "T", name) == _state(hosted, "H", "T", name), name
    finally:
        hosted.close()


@_CLIENTS
def test_one_element_rows_of_scalars_during_a_run_take_the_outcome_of_host_code(companion: bool) -> None:
    """A client's one-element row of a scalar attribute, as host code reads it, takes host code's outcome during a run.

    The client names no type, so the host must not take the array the row travels in for a declared type; the uint64
    row is not renamed by the client's retry either, as it already has the stored element type.

    Args:
        companion: Whether the client has a companion stage.
    """
    scene = _typed_scene()
    with _serve(companion, scene) as (host, client):
        for name in ("d", "i", "l", "u", "b"):
            stored = np.asarray(host.hosted.read("/H/T", name).numpy())
            value = ~stored if stored.dtype == np.bool_ else stored + 1
            assert value.shape == (1, 1), (name, value.shape)
            remote = _outcome(lambda: client.write("/R/T", name, value))
            local = _outcome(lambda: host.hosted.write("/H/T", name, value))
            assert local == ("OK", frozenset()), name
            assert remote == local, name
        host.simulation.step(_TICK_NS)
        for name in ("d", "i", "l", "u", "b"):
            assert _state(host.hosted, "R", "T", name) == _state(host.hosted, "H", "T", name), name
