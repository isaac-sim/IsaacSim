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

"""A remote caller of a PhysX host gets what host code gets from the same call at the same simulation boundary.

The host's stage holds two identical copies of a scene, ``/R`` and ``/H``, with PhysX attached. A remote client,
stage-free or with a companion stage, calls through the host's SimulationServer on ``/R``; host code makes the same call
on the host's context for ``/H``. Calls are pinned to a paused run, or to a run held open
by a participant's activation, so both copies are at the same step: values compare as bytes, with dtype and shape, and
refusals compare by code and transported flags, not by message text.

Each test id is one parity cell. A cell that reproduces a divergence on this branch is a strict xfail that names the
later change that removes it (plan "local/remote parity under option A": E body-field conversion, K remote reads from
the host, M remote write lifecycle). Values
the protocol cannot carry are documented refusals and assert the refusal.

Engine writes during a run, paused or held, are commands that physics applies before its next step, on both sides: the
same turn reads the values from before the write, and both copies read the written values after the next step.
"""

from __future__ import annotations

import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any, NamedTuple

import isaacsim.physics_engines.physx as physx
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics import Articulation, RigidBody, RigidContact
from isaacsim.common.interfaces import IData
from isaacsim.context.local import LocalContext
from isaacsim.context.local.bindings import _bindings
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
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

_HEADER = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""


def _copy(name: str) -> str:
    """A copy of the scene under ``/name``, with no colliders, so the copies do not touch.

    It holds a fixed-base arm of two driven joints about a horizontal axis, which gravity loads; two bodies with mass;
    a body without ``PhysicsMassAPI``; and a cube and an Xform that physics does not simulate.
    """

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
            uniform token physics:axis = "Y"
            point3f physics:localPos0 = (0.25, 0, 0)
            point3f physics:localPos1 = (-0.25, 0, 0)
            float drive:angular:physics:stiffness = 50
            float drive:angular:physics:damping = 5
        }}"""

    def cube(cube: str, y: float, schemas: str, mass: str = "") -> str:
        return f"""
    def Cube "{cube}"{schemas}
    {{
        double size = 0.2{mass}
        double3 xformOp:translate = (0, {y}, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}"""

    body = ' (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])'
    return f"""
def Xform "{name}"
{{
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {{{link("base", 0.0)}{link("link1", 0.5)}{link("link2", 1.0)}
        def PhysicsFixedJoint "root"
        {{
            rel physics:body1 = </{name}/Robot/base>
        }}{revolute("joint1", "base", "link1")}{revolute("joint2", "link1", "link2")}
    }}{cube("Body", 3, body, "\n        float physics:mass = 1")}{cube("Other", 4, body, "\n        float physics:mass = 2")}{
        cube("Bare", 6, ' (prepend apiSchemas = ["PhysicsRigidBodyAPI"])')
    }{cube("Static", 7, "")}
    def Xform "Plain"
    {{
        double3 xformOp:translate = (0, 5, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
}}
"""


_SCENE = _HEADER + _copy("R") + _copy("H")
_GPU_SCENE = _SCENE.replace("enableGPUDynamics = false", "enableGPUDynamics = true").replace('"MBP"', '"GPU"')
_RATE = RationalRate(60)
_TICK_NS = 1_000_000_000 // 60
# The flags a refusal carries over the wire (Status.cpp of isaacsim.protocol.ovsim).
_FLAGS = ("simulation_running", "unpublished", "scalar_fallback", "incompatible_rows", "run_failed", "run_retired")
_CLIENTS = pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
_STATES = pytest.mark.parametrize("state", ["paused", "held"])


def _f32(values: Any) -> np.ndarray:
    return np.array(values, np.float32)


class ParityMismatch(AssertionError):
    """A remote call's outcome differs from host code's: the failure a reproduced divergence expects."""


def _same(remote: Any, local: Any, what: str = "") -> None:
    """Raise ParityMismatch unless the remote and the local outcome are equal."""
    if remote != local:
        raise ParityMismatch(f"{what}: remote {remote!r} != local {local!r}")


def _divergence(owner: str, what: str) -> pytest.MarkDecorator:
    """Mark a cell whose divergence this branch reproduces, which the later change ``owner`` removes.

    Only the parity comparison's ParityMismatch counts as the expected failure; any other error fails the cell.
    """
    return pytest.mark.xfail(
        strict=True,
        raises=ParityMismatch,
        reason=f"reproduced divergence, removed by MR {owner}: {what}",
    )


def _value(value: Any) -> Any:
    """What a result holds, comparable across the copies: arrays as dtype, shape and bytes; tables with their time."""
    if value is None:
        return None
    if hasattr(value, "columns") and hasattr(value, "paths"):
        return (
            "table",
            value.time,
            # The prim path below the copy, so a table of another prim or order differs.
            [str(path).split("/", 2)[2] for path in value.paths],
            [(column.attribute, column.type_name, [_value(row) for row in column.rows]) for column in value.columns],
        )
    if hasattr(value, "numpy"):
        array = np.asarray(value.numpy())
        return (str(array.dtype), array.shape, array.tobytes())
    if isinstance(value, (list, tuple)):
        return [_value(item) for item in value]
    return value


def _outcome(call: Callable[[], Any]) -> tuple[Any, ...]:
    """The result of a call: ``("OK", value)``, or ``("ERR", code, flags)`` of the refusal it raised."""
    try:
        value = call()
    except StatusError as error:
        details = dict(error.details)
        return (
            "ERR",
            error.code.name,
            frozenset(flag for flag in _FLAGS if details.get(flag)),
        )
    return "OK", _value(value)


def _close(remote: tuple[Any, ...], local: tuple[Any, ...], atol: float = 1e-4) -> None:
    """Raise ParityMismatch unless two outcomes have the same code, dtypes and shapes, and values within ``atol``."""
    if remote[0] != "OK" or local[0] != "OK":
        _same(remote, local)
        return
    remote_arrays = remote[1] if isinstance(remote[1], list) else [remote[1]]
    local_arrays = local[1] if isinstance(local[1], list) else [local[1]]
    _same([row[:2] for row in remote_arrays], [row[:2] for row in local_arrays], "dtypes and shapes")
    for remote_row, local_row in zip(remote_arrays, local_arrays, strict=True):
        values = [np.frombuffer(row[2], dtype=row[0]).reshape(row[1]) for row in (remote_row, local_row)]
        if not np.allclose(values[0], values[1], rtol=0, atol=atol):
            raise ParityMismatch(f"values differ by more than {atol}: remote {values[0]} != local {values[1]}")


class _Host(NamedTuple):
    hosted: LocalContext
    simulation: Any
    hold: threading.Event
    held: threading.Event
    port: int


@contextmanager
def _serve(
    companion: bool,
    *,
    start: bool = True,
    publish: bool = True,
    scene: str = _SCENE,
    gpu: bool = False,
) -> Iterator[tuple[_Host, IData]]:
    """Serve the scene with PhysX attached and join it.

    PhysX's tensor mode is process-wide and other tests leave it set, so the cell declares its own and restores it.

    Args:
        companion: Whether the client has a companion stage, or is stage-free.
        start: Whether the host steps once before the client joins, so the run has started.
        publish: Whether physics publishes body transforms.
        scene: The scene, with the copies ``/R`` and ``/H``.
        gpu: Whether PhysX keeps its tensors on CUDA device 0 (the DirectGPU mode), or on the CPU.

    Yields:
        The host, and the client's context.
    """
    hosted = LocalContext()
    hosted.create_from_string(scene)
    hosted.finalize()
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    ordinal = physx.get_tensor_device_ordinal()
    physx.set_suppress_readback(gpu)
    physx.set_tensor_device_ordinal(0 if gpu else -1)
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            # A participant whose activation the test can hold open, which keeps the run running without a step.
            simulation.attach_participant("holder", position=1)
            config = PhysicsConfig()
            config.publish_transforms = publish
            simulation.attach_participant("physics", make_physics(config), position=2)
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
            server = SimulationServer.start(
                simulation,
                hosted,
                SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
            )
            try:
                if start:
                    simulation.step(_TICK_NS)
                connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                if companion:
                    client = make_remote_context(connection, "sim")
                    client.create_from_string(scene)
                    client.finalize()
                else:
                    client = make_remote_context(connection, "sim", stage_free=True)
                try:
                    yield _Host(hosted, simulation, hold, held, listener.port), client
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
        physx.set_tensor_device_ordinal(ordinal)
        # A fresh process does not suppress readback; there is no getter for the previous value.
        physx.set_suppress_readback(False)


@contextmanager
def _boundary(host: _Host, state: str) -> Iterator[None]:
    """Pin the calls of the block to a simulation boundary.

    Args:
        host: The host.
        state: ``paused``; ``held``, a run held open by the holder's activation before physics; or ``stopped``.

    Yields:
        Control while the boundary holds.
    """
    if state == "stopped":
        host.simulation.stop()
    if state != "held":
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
        assert host.held.wait(timeout=30), failures
        yield
    finally:
        host.hold.set()
        stepping.join(timeout=30)
    assert not stepping.is_alive(), "the held step did not end"
    if failures:
        raise failures[0]


def _pair(host: _Host, client: IData, call: Callable[[Any, str], Any]) -> tuple[tuple[Any, ...], tuple[Any, ...]]:
    """Make a call from the client on ``/R`` and from host code on ``/H``; return the remote and the local outcome."""
    return _outcome(lambda: call(client, "R")), _outcome(lambda: call(host.hosted, "H"))


def _states(host: _Host, reads: list[tuple[str, str]]) -> list[tuple[tuple[Any, ...], tuple[Any, ...]]]:
    """What the host's context reads of each prim and attribute of the two copies, as pairs."""
    return [
        (
            _outcome(lambda: host.hosted.read(f"/R/{prim}", attribute)),
            _outcome(lambda: host.hosted.read(f"/H/{prim}", attribute)),
        )
        for prim, attribute in reads
    ]


def _requires_cuda(dynamics: str) -> None:
    if dynamics == "gpu" and wp.get_cuda_device_count() == 0:
        pytest.skip("PhysX GPU dynamics needs a CUDA device")


# GPU dynamics cells run in PhysX's DirectGPU mode (CUDA tensors, see _serve) and without transform publication, which
# needs the engine's output on the CPU and fails the first step in that mode.
_DYNAMICS = pytest.mark.parametrize("dynamics", ["cpu", "gpu"])


# Body velocities.


@_CLIENTS
@_STATES
@_DYNAMICS
def test_velocities_a_body_setter_writes_read_back_as_host_codes(companion: bool, state: str, dynamics: str) -> None:
    """``RigidBody.set_velocities`` then ``get_velocities`` give host code's values, and leave the same engine state.

    Both clients send the twist in one batch, as host code's setter writes it. The write is a command physics applies
    before its next step, so the same turn reads the velocities from before it, on both sides, and both copies hold the
    written velocities after the step. GPU dynamics values compare within 1e-4.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the calls.
        dynamics: PhysX CPU or GPU dynamics.
    """
    _requires_cuda(dynamics)

    exact = dynamics == "cpu"
    with _serve(companion, publish=exact, scene=_SCENE if exact else _GPU_SCENE, gpu=not exact) as (host, client):
        hits: dict[str, tuple[int, int]] = {}

        earlier: dict[str, Any] = {}

        def set_and_get(data: IData, copy: str) -> Any:
            body = RigidBody(data, f"/{copy}/Body")
            earlier[copy] = [np.asarray(row.numpy()).copy() for row in body.get_velocities()]
            body.set_velocities(_f32([[1, 2, 3]]), _f32([[0.1, 0.2, 0.3]]))
            before = _statistics(host)
            velocities = body.get_velocities()
            after = _statistics(host)
            hits[copy] = (after[0] - before[0], after[1] - before[1])
            return velocities

        with _boundary(host, state):
            remote, local = _pair(host, client, set_and_get)
            assert local[0] == "OK", local
            # The write is pending: the same turn reads the velocities from before it.
            linear, angular = (np.frombuffer(row[2], np.float32) for row in local[1])
            np.testing.assert_array_equal(linear, np.ravel(earlier["H"][0]))
            np.testing.assert_array_equal(angular, np.ravel(earlier["H"][1]))
            _same(hits["R"], hits["H"], "hits and misses of the published rows")
            if exact:
                _same(remote, local)
            else:
                _close(remote, local)
        host.simulation.step(_TICK_NS)
        states = _states(host, [("Body", "physics:velocity"), ("Body", "physics:angularVelocity")])
        for remote, local in states:
            if exact:
                _same(remote, local)
            else:
                _close(remote, local)
        # Physics applied the write before the step, which changed the velocities from the earlier ones.
        assert not np.array_equal(np.frombuffer(states[0][1][1][2], np.float32), np.ravel(earlier["H"][0]))


def _statistics(host: _Host) -> tuple[int, int]:
    """Hits and misses of the host stage's publish set (the rows physics publishes of its output names)."""
    return _bindings._publish_set_statistics(host.hosted.stage_id)


@_CLIENTS
def test_held_reads_of_physics_outputs_hit_the_published_rows_as_host_codes(companion: bool) -> None:
    """Reads of physics output names during a held run are served by the published rows for both callers alike.

    The first reads add the selections to the publish set; physics publishes them at its next step. In the next held
    activation, a read of each caller is one hit, with the bytes of the other caller's read.

    Args:
        companion: Whether the client has a companion stage.
    """
    reads = [("Body", "physics:velocity"), ("Body", "physics:angularVelocity"), ("Robot", "articulation:dof-positions")]
    with _serve(companion) as (host, client):
        with _boundary(host, "held"):
            for prim, attribute in reads:
                _pair(
                    host,
                    client,
                    lambda data, copy, prim=prim, attribute=attribute: data.read(f"/{copy}/{prim}", attribute),
                )
        with _boundary(host, "held"):
            for prim, attribute in reads:
                counted = {}
                outcomes = {}
                for data, copy in ((client, "R"), (host.hosted, "H")):
                    before = _statistics(host)
                    outcomes[copy] = _outcome(lambda data=data, copy=copy: data.read(f"/{copy}/{prim}", attribute))
                    after = _statistics(host)
                    counted[copy] = (after[0] - before[0], after[1] - before[1])
                assert counted["H"] == (1, 0), (attribute, counted)
                _same(counted["R"], counted["H"], f"hits and misses of {attribute}")
                _same(outcomes["R"], outcomes["H"], attribute)


_VELOCITY_BATCHES = {
    "twist": [("physics:velocity", _f32([[1, 2, 3]])), ("physics:angularVelocity", _f32([[4, 5, 6]]))],
    "invalid second column": [
        ("physics:velocity", _f32([[1, 2, 3]])),
        ("physics:angularVelocity", _f32([[4, 5, 6]] * 2)),
    ],
}


@_CLIENTS
@_STATES
@pytest.mark.parametrize("batch", list(_VELOCITY_BATCHES))
def test_a_velocity_batch_takes_host_codes_outcome_and_state(companion: bool, state: str, batch: str) -> None:
    """A body's linear and angular velocity in one ``write_batch`` take host code's outcome, and the same state.

    The host files the batch whole or refuses it whole, so an invalid second column leaves the first unwritten. Physics
    applies a filed batch before its next step, so the same turn reads the velocities from before it.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the calls.
        batch: The columns.
    """
    columns = _VELOCITY_BATCHES[batch]
    with _serve(companion) as (host, client):
        # Both copies start at rest, so one copy's velocities are the other's.
        before = {name: np.asarray(host.hosted.read("/H/Other", name).numpy()) for name, _ in columns}
        assert all(
            np.array_equal(np.asarray(host.hosted.read("/R/Other", name).numpy()), before[name]) for name in before
        ), before
        with _boundary(host, state):
            remote, local = _pair(
                host,
                client,
                lambda data, copy: data.write_batch([([f"/{copy}/Other"], name, values) for name, values in columns]),
            )
            pending = _states(
                host,
                [("Other", "physics:velocity"), ("Other", "physics:angularVelocity")],
            )
        host.simulation.step(_TICK_NS)
        after = _states(host, [("Other", "physics:velocity"), ("Other", "physics:angularVelocity")])
    assert local == (("OK", None) if batch == "twist" else ("ERR", "INVALID_ARGUMENT", frozenset())), local
    # A filed batch is pending until physics' next step, then applied whole; a refused batch leaves both fields of both
    # copies as they were, so no client applies part of it.
    for (remote_state, local_state), name in zip(pending, before, strict=True):
        for state_of_copy in (remote_state, local_state):
            np.testing.assert_array_equal(np.frombuffer(state_of_copy[1][2], np.float32), np.ravel(before[name]))
    if batch == "twist":
        # The step applied the batch, then integrated it, so each field moved off its value from before.
        for (_, local_state), name in zip(after, before, strict=True):
            assert not np.allclose(np.frombuffer(local_state[1][2], np.float32), np.ravel(before[name])), name
    _same(remote, local, "outcome of the batch")
    _same([pair[0] for pair in after], [pair[1] for pair in after], "velocities after the batch")


@_CLIENTS
@pytest.mark.parametrize("phase", ["before the first start", "stopped"])
@pytest.mark.parametrize("batch", list(_VELOCITY_BATCHES))
def test_a_velocity_batch_outside_a_run_takes_host_codes_outcome_and_state(
    companion: bool, phase: str, batch: str
) -> None:
    """A velocity batch before the first start or after the run stopped takes host code's outcome and state.

    Before the first start host code's batch is refused whole with the scalar-fallback detail. After stop the host's
    context takes the twist and refuses the invalid second column whole. The one difference is a column that does not
    hold one row per prim before the first start: the server refuses it as the protocol cannot carry it, before the
    host's context sees the batch.

    Args:
        companion: Whether the client has a companion stage.
        phase: Before the run's first start, or after it stopped.
        batch: The columns.
    """
    columns = _VELOCITY_BATCHES[batch]
    reads = [("Other", "physics:velocity"), ("Other", "physics:angularVelocity")]
    with _serve(companion, start=phase == "stopped") as (host, client):
        if phase == "stopped":
            host.simulation.stop()
        before = _states(host, reads)
        remote, local = _pair(
            host,
            client,
            lambda data, copy: data.write_batch([([f"/{copy}/Other"], name, values) for name, values in columns]),
        )
        states = _states(host, reads)
    if phase == "stopped":
        assert local == (("OK", None) if batch == "twist" else ("ERR", "INVALID_ARGUMENT", frozenset())), local
    else:
        assert local == ("ERR", "NOT_SUPPORTED", frozenset({"scalar_fallback"})), local
    if phase != "stopped" and batch != "twist":
        assert remote == ("ERR", "INVALID_ARGUMENT", frozenset()), remote
    else:
        _same(remote, local, "outcome of the batch")
    _same([pair[0] for pair in states], [pair[1] for pair in states], "velocities after the batch")
    if phase == "stopped" and batch == "twist":
        # The stopped host took the batch whole, on both copies.
        for (_, local_state), (name, values) in zip(states, columns, strict=True):
            np.testing.assert_array_equal(np.frombuffer(local_state[1][2], np.float32), np.ravel(values), name)
    else:
        # A refused batch leaves both fields of both copies as they were, so no client applies part of it.
        assert states == before, (before, states)


# Prims physics does not simulate, and authored articulation properties (MR K: remote reads come from the host).


def _table_of(table: Any, paths: list[str]) -> Any:
    """Check that a table lists the queried prims in query order, and return it."""
    assert [str(path) for path in table.paths] == paths, (table.paths, paths)
    return table


def _same_except(results: dict[Any, tuple[Any, Any]], expected: set[Any]) -> None:
    """Check that the remote and local outcomes differ exactly where this branch reproduces a divergence.

    A cell compares several reads. A divergence that appears or disappears elsewhere than ``expected`` fails the cell
    with a plain AssertionError, so a strict xfail never hides it; the expected divergences raise ParityMismatch.

    Args:
        results: The remote and the local outcome of each read.
        expected: The reads whose outcomes differ on this branch.
    """
    differing = {key for key, (remote, local) in results.items() if remote != local}
    assert differing == expected, f"diverging reads changed: new {differing - expected}, gone {expected - differing}"
    if differing:
        raise ParityMismatch({key: results[key] for key in sorted(differing, key=str)})


_UNSIMULATED_READS: dict[str, Callable[[IData, str, str], Any]] = {
    "pose": lambda data, copy, prim: data.read(f"/{copy}/{prim}", "rigid-body:transforms"),
    "masses": lambda data, copy, prim: data.read(f"/{copy}/{prim}", "rigid-body:masses"),
    "inverse masses": lambda data, copy, prim: data.read(f"/{copy}/{prim}", "rigid-body:inv-masses"),
    "densities": lambda data, copy, prim: data.read(f"/{copy}/{prim}", "rigid-body:densities"),
    "batch of poses": lambda data, copy, prim: data.read_batch([f"/{copy}/{prim}"], ["rigid-body:transforms"]),
    "batch of pose and masses": lambda data, copy, prim: data.read_batch(
        [f"/{copy}/{prim}"], ["rigid-body:transforms", "rigid-body:masses"]
    ),
    "body class masses": lambda data, copy, prim: RigidBody(data, f"/{copy}/{prim}").get_masses(),
    "body class poses": lambda data, copy, prim: RigidBody(data, f"/{copy}/{prim}").get_world_poses(),
}
_UNSIMULATED_PRIMS = ("Plain", "Static")


def _unsimulated_cells() -> Iterator[Any]:
    for publish in (True, False):
        for state in ("paused", "held"):
            yield pytest.param(publish, state, id=f"{'published' if publish else 'unpublished'}-{state}")


@_CLIENTS
@pytest.mark.parametrize(("publish", "state"), list(_unsimulated_cells()))
def test_reads_of_a_prim_physics_does_not_simulate_take_host_codes_outcome(
    companion: bool, publish: bool, state: str
) -> None:
    """Poses and masses of an Xform and a cube without physics read as host code reads them, or are refused alike.

    Each read form is made of each prim.

    Args:
        companion: Whether the client has a companion stage.
        publish: Whether physics publishes body transforms.
        state: The simulation boundary of the reads.
    """
    with _serve(companion, publish=publish) as (host, client):
        with _boundary(host, state):
            results = {
                (prim, read): _pair(host, client, lambda data, copy, prim=prim, call=call: call(data, copy, prim))
                for prim in _UNSIMULATED_PRIMS
                for read, call in _UNSIMULATED_READS.items()
            }
    _same_except(results, set())


_LIMIT_READS: dict[str, Callable[[IData, str], Any]] = {
    "read": lambda data, copy: data.read(f"/{copy}/Robot", "articulation:dof-limits"),
    "batch": lambda data, copy: data.read_batch([f"/{copy}/Robot"], ["articulation:dof-limits"]),
    "table": lambda data, copy: _table_of(
        data.read_attributes([f"/{copy}/Robot"], ["articulation:dof-limits"]),
        [f"/{copy}/Robot"],
    ),
    "class": lambda data, copy: Articulation(data, f"/{copy}/Robot").get_dof_limits(),
}


def _limit_cells() -> Iterator[Any]:
    for companion in (False, True):
        for state in ("paused", "held"):
            for read in _LIMIT_READS:
                client = "companion" if companion else "stage-free"
                yield pytest.param(companion, state, read, id=f"{state}-{read}-{client}")


@pytest.mark.parametrize(("companion", "state", "read"), list(_limit_cells()))
def test_dof_limits_read_as_host_code_reads_them_in_every_form(companion: bool, state: str, read: str) -> None:
    """An articulation's DOF limits read the same through a single read, a batch, a table and the class.

    The limits are values the protocol carries as ``float2[]`` once the host names their type (D-typed-values), not a
    documented refusal.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the read.
        read: The read form.
    """
    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote, local = _pair(host, client, _LIMIT_READS[read])
    assert local[0] == "OK", local
    _same(remote, local, f"{read} of the DOF limits")


_ENGINE_READS: dict[str, Callable[[IData, list[str], str], Any]] = {
    "read": lambda data, paths, attribute: data.read(paths, attribute),
    "timestamped": lambda data, paths, attribute: data.read_with_timestamps(paths, attribute)[0],
    "table": lambda data, paths, attribute: _table_of(data.read_attributes(paths, [attribute]), paths),
    "batch": lambda data, paths, attribute: data.read_batch(paths, [attribute]),
}


@_CLIENTS
@_STATES
@pytest.mark.parametrize("dynamics", ["cpu", "gpu"])
def test_engine_values_keep_the_layout_host_code_reads(companion: bool, state: str, dynamics: str) -> None:
    """Values that physics gives without a unit component axis keep host code's shape remotely, alone or in a table.

    A rank-one flag per body, and DOF positions that physics types as a float array, take no axis that a declared
    one-component stage value would. A table row holds one body's flag as one element. A remote batch packs the
    rows the client reads, so it holds the flags with a unit axis that host code's batch does not have
    (RemoteContext::readBatch()).

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the reads.
        dynamics: Whether PhysX keeps its tensors on the CPU or on CUDA device 0.
    """
    _requires_cuda(dynamics)
    gpu = dynamics == "gpu"
    reads = [
        (["Body", "Other"], "rigid-body:disable-simulations"),
        (["Body", "Other"], "rigid-body:disable-gravities"),
        (["Robot"], "articulation:dof-positions"),
    ]
    with _serve(companion, gpu=gpu, scene=_GPU_SCENE if gpu else _SCENE, publish=False) as (host, client):
        with _boundary(host, state):
            for prims, attribute in reads:
                for form, call in _ENGINE_READS.items():
                    remote, local = _pair(
                        host,
                        client,
                        lambda data, copy, call=call: call(data, [f"/{copy}/{prim}" for prim in prims], attribute),
                    )
                    # Host code serves the engine's values; it has no publication times of them to give.
                    assert (local[0] == "OK") == (form != "timestamped"), (form, attribute, local)
                    if form == "table":
                        # Each row is one prim's value as a single read gives it, with one axis at least.
                        read = _outcome(lambda: host.hosted.read([f"/H/{prim}" for prim in prims], attribute))
                        rows = [row[1] for row in local[1][3][0][2]]
                        assert rows == [read[1][1][1:] or (1,)] * len(prims), (attribute, rows, read)
                    if form == "batch" and attribute.startswith("rigid-body:"):
                        # The documented exception: the remote batch has the layout of the table rows the client reads.
                        ((dtype, shape, data),) = local[1]
                        assert len(shape) == 1, local
                        assert remote == ("OK", [(dtype, (*shape, 1), data)]), (attribute, remote, local)
                        continue
                    _same(remote, local, f"{form} of {attribute}")


# Batches of poses: alone, paired with another column, and at a sealed time, which reads every column at that time.
_POSE_BATCHES = {
    "poses": ("Plain", ["rigid-body:transforms"]),
    "poses and masses": ("Plain", ["rigid-body:transforms", "rigid-body:masses"]),
    "static poses": ("Static", ["rigid-body:transforms"]),
    "static poses and masses": ("Static", ["rigid-body:transforms", "rigid-body:masses"]),
    "body poses": ("Body", ["rigid-body:transforms"]),
    "body poses and masses": ("Body", ["rigid-body:transforms", "rigid-body:masses"]),
    "root poses": ("Robot", ["articulation:root-transforms"]),
    "root poses and joint positions": ("Robot", ["articulation:root-transforms", "articulation:dof-positions"]),
}


@_CLIENTS
@_STATES
@pytest.mark.parametrize("timed", [False, True], ids=["latest", "sealed"])
def test_pose_batches_read_as_host_codes(companion: bool, state: str, timed: bool) -> None:
    """A batch of poses, alone or with another column, reads as host code's, without a time and at a sealed time.

    At a time, a batch that the host's table refuses reads each column at that time, so all columns read one state.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the reads.
        timed: Whether the batch reads at the sealed time zero, or without a time.
    """
    time = 0 if timed else None
    with _serve(companion) as (host, client):
        with _boundary(host, state):
            results = {
                name: _pair(
                    host,
                    client,
                    lambda data, copy, prim=prim, fields=fields: data.read_batch([f"/{copy}/{prim}"], fields, time),
                )
                for name, (prim, fields) in _POSE_BATCHES.items()
            }
            singles = {
                name: [_outcome(lambda field=field: host.hosted.read(f"/H/{prim}", field))[1] for field in fields]
                for name, (prim, fields) in _POSE_BATCHES.items()
            }
    # The documented exclusion: during a run, host code's batch reads the published state, which holds no masses of a
    # simulated body, while a remote batch that the host's table refuses reads each column as a single read does.
    excluded = {"body poses and masses"} if state == "held" and not timed else set()
    for name in excluded:
        remote, local = results.pop(name)
        assert local == ("ERR", "PRECONDITION_FAILED", frozenset({"simulation_running"})), local
        assert remote == ("OK", singles[name]), (remote, singles[name])
    _same_except(results, set())


def test_a_companion_reads_columns_of_its_own_stage_while_authoring() -> None:
    """Before it finalizes, a companion reads the columns of an articulation property from its stage, as host code.

    The selection of no prims reads as host code's selection of no prims, with the property's member axes.
    """
    with _serve(False) as (host, _):
        client = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{host.port}")), "sim")
        authoring = LocalContext()
        try:
            for context in (client, authoring):
                context.create_from_string(_SCENE)
            for paths in ([], ["/R/Robot"]):
                remote = _outcome(lambda paths=paths: client.read_columns(paths, "articulation:dof-limits", [0]))
                local = _outcome(lambda paths=paths: authoring.read_columns(paths, "articulation:dof-limits", [0]))
                assert local[0] == "OK", local
                _same(remote, local, f"columns of {paths}")
        finally:
            client.close()
            authoring.close()


_MALFORMED_WRITES = {
    "limits of three numbers": ("articulation:dof-limits", _f32([[1, 2, 3]])),
    "friction properties of five numbers": ("articulation:dof-friction-properties", _f32([[1, 2, 3, 4, 5]])),
}


@_CLIENTS
@pytest.mark.parametrize("write", list(_MALFORMED_WRITES))
def test_a_malformed_articulation_write_is_refused_as_host_codes(companion: bool, write: str) -> None:
    """A write of articulation properties in the wrong shape is refused with host code's refusal.

    The client's retry of a refused write, which names the type the host stores, takes no tuple type that only carries
    a read's values, so physics, not the wire's codec, refuses the shape.

    Args:
        companion: Whether the client has a companion stage.
        write: The malformed write.
    """
    attribute, values = _MALFORMED_WRITES[write]
    with _serve(companion) as (host, client):
        remote, local = (
            _error(lambda data=data, copy=copy: data.write(f"/{copy}/Robot", attribute, values))
            for data, copy in ((client, "R"), (host.hosted, "H"))
        )
    assert local is not None, local
    _same(remote, local, write)


def _error(call: Callable[[], Any]) -> tuple[str, str] | None:
    """The code and message of the refusal a call raised, or no value when it succeeded."""
    try:
        call()
    except StatusError as error:
        return error.code.name, str(error)
    return None


# Masses before and after the first start (MR E: one body-field conversion).

_MASS_WRITES: dict[str, Callable[[IData, str], Any]] = {
    "masses of a body": lambda data, copy: RigidBody(data, f"/{copy}/Body").set_masses(_f32([[3]])),
    "masses of a body without MassAPI": lambda data, copy: RigidBody(data, f"/{copy}/Bare").set_masses(_f32([[3]])),
    "masses of two bodies": lambda data, copy: RigidBody(data, [f"/{copy}/Body", f"/{copy}/Other"]).set_masses(
        _f32([[3], [5]])
    ),
    "one mass for two bodies": lambda data, copy: RigidBody(data, [f"/{copy}/Body", f"/{copy}/Other"]).set_masses(
        _f32([[3]])
    ),
    "densities of a body": lambda data, copy: RigidBody(data, f"/{copy}/Body").set_densities(_f32([[500]])),
    "densities of a body without MassAPI": lambda data, copy: RigidBody(data, f"/{copy}/Bare").set_densities(
        _f32([[500]])
    ),
    "stored inverse mass": lambda data, copy: data.write(f"/{copy}/Body", "rigid-body:inv-masses", _f32([[0.25]])),
    "derived inverse mass": lambda data, copy: data.write(f"/{copy}/Bare", "rigid-body:inv-masses", _f32([[0.25]])),
}
# What each write host code accepts before the first start reads at once, since it authors the stage; host code
# refuses the other writes, as physics derives an inverse mass from the mass.
_MASS_TAKEN: dict[str, dict[tuple[str, str], float]] = {
    "masses of a body": {("Body", "rigid-body:masses"): 3},
    "masses of a body without MassAPI": {("Bare", "rigid-body:masses"): 3},
    "masses of two bodies": {("Body", "rigid-body:masses"): 3, ("Other", "rigid-body:masses"): 5},
    "one mass for two bodies": {("Body", "rigid-body:masses"): 3, ("Other", "rigid-body:masses"): 3},
    "densities of a body": {("Body", "physics:density"): 500},
    "densities of a body without MassAPI": {("Bare", "physics:density"): 500},
}
# What diverges before the first start. One row for two bodies is refused remotely: the client repeats a row only for
# a column it does not send as arrays (RemoteSimulationData.cpp:1175-1193), and the server refuses one row for two keys
# (SimulationServer.cpp:2158), where host code repeats it. The same on develop.
_MASS_DIVERGENT: dict[str, set[str]] = {"one mass for two bodies": {"write", "after the write", "after a step"}}
_MASS_READS = [
    (prim, attribute)
    for prim in ("Body", "Other", "Bare")
    for attribute in ("rigid-body:masses", "rigid-body:inv-masses", "physics:mass", "physics:density")
]


def _mass_cells() -> Iterator[Any]:
    for state in ("before the first start", "paused", "held"):
        for write in _MASS_WRITES:
            marks = []
            if state == "before the first start" and write in _MASS_DIVERGENT:
                marks = [_divergence("one-row broadcast", "the server refuses one row for several prims")]
            yield pytest.param(state, write, marks=marks, id=f"{state}-{write}")


@_CLIENTS
@pytest.mark.parametrize(("state", "write"), list(_mass_cells()))
def test_mass_writes_take_host_codes_outcome_before_and_after_the_first_start(
    companion: bool, state: str, write: str
) -> None:
    """A mass or density write takes host code's outcome, and the copies read the same before and after a step.

    Reads cover the engine's masses and inverse masses and the stage's ``physics:mass`` and ``physics:density``.

    Before the first start both copies' writes author the stage, as host code's do: the new mass reads at once, with
    MassAPI applied where the body lacked it, and physics initializes from it; an inverse mass is refused
    (INVALID_ARGUMENT). A divergence before the first start is listed in ``_MASS_DIVERGENT``; any other divergence
    fails the cell.

    After the first start a mass write is a command physics applies before its next step, so the same turn reads the
    engine's mass from before it, and the step after it reads the new mass.

    Args:
        companion: Whether the client has a companion stage.
        state: Before the first start, or the simulation boundary of the write after it.
        write: The write.
    """
    started = state != "before the first start"
    with _serve(companion, start=started) as (host, client):
        with _boundary(host, state if started else "paused"):
            remote, local = _pair(host, client, _MASS_WRITES[write])
            written = _states(host, _MASS_READS)
            if started and write in ("masses of a body", "masses of two bodies"):
                # The write is pending: the engine still holds the body's authored mass.
                taken = _outcome(lambda: host.hosted.read("/H/Body", "rigid-body:masses"))
                assert np.frombuffer(taken[1][2], np.float32).tolist() == [1]
        host.simulation.step(_TICK_NS)
        published = _states(host, _MASS_READS)
        if started and write in ("masses of a body", "masses of two bodies"):
            taken = _outcome(lambda: host.hosted.read("/H/Body", "rigid-body:masses"))
            assert np.frombuffer(taken[1][2], np.float32).tolist() == [3]
    results = {
        "write": (remote, local),
        "after the write": ([pair[0] for pair in written], [pair[1] for pair in written]),
        "after a step": ([pair[0] for pair in published], [pair[1] for pair in published]),
    }
    _same_except(results, _MASS_DIVERGENT.get(write, set()) if not started else set())
    if started:
        return
    if write not in _MASS_TAKEN:
        assert local == ("ERR", "INVALID_ARGUMENT", frozenset()), local
        return
    assert local == ("OK", None), local
    for states in (written, published):
        values = {read: state[1] for read, state in zip(_MASS_READS, states, strict=True)}
        for read, value in _MASS_TAKEN[write].items():
            assert values[read][0] == "OK", (read, values[read])
            assert np.frombuffer(values[read][1][2], np.float32).tolist() == [value], (read, values[read])
        if "without MassAPI" in write:
            # The write applied MassAPI to the bare body, so its stage mass and density read.
            assert values[("Bare", "physics:mass")][0] == "OK"
            assert values[("Bare", "physics:density")][0] == "OK"


# Engine data before the first start: host code's untyped write cannot create the name, and a wire's type must not.

_ENGINE_ONLY = {
    "joint positions": ("Robot", "articulation:dof-positions", _f32([[0.1, 0.2]])),
    "masked joint positions": ("Robot", "articulation:dof-positions:masked", _f32([[[0.1, 1], [0, 0]]])),
    "root velocities": ("Robot", "articulation:root-velocities", _f32([[0, 0, 0, 0, 0, 0]])),
}


@_CLIENTS
@pytest.mark.parametrize("batch", [False, True], ids=["write", "batch"])
@pytest.mark.parametrize("field", list(_ENGINE_ONLY))
def test_engine_data_written_before_the_first_start_takes_host_codes_refusal(
    companion: bool, batch: bool, field: str
) -> None:
    """A context's write of engine data before the first start is refused as host code's, whatever its wire type.

    PhysX is loaded but simulates no stage yet, so host code's untyped write is refused NOT_FOUND, and a batch that
    holds the column is refused whole as one physics cannot take (NOT_SUPPORTED, scalar_fallback).

    Args:
        companion: Whether the client has a companion stage.
        batch: Whether the field is written in a batch with a stage column.
        field: The engine data written.
    """
    prim, attribute, values = _ENGINE_ONLY[field]

    def write(data: IData, copy: str) -> None:
        if batch:
            data.write_batch(
                [([f"/{copy}/Plain"], "xformOp:translate", np.array([[1, 2, 3]], np.float64))]
                + [([f"/{copy}/{prim}"], attribute, values)]
            )
        else:
            data.write(f"/{copy}/{prim}", attribute, values)

    with _serve(companion, start=False) as (host, client):
        with _boundary(host, "paused"):
            remote, local = _pair(host, client, write)
            stored = _states(host, [(prim, attribute)])
    assert local == (
        ("ERR", "NOT_SUPPORTED", frozenset({"scalar_fallback"})) if batch else ("ERR", "NOT_FOUND", frozenset())
    ), local
    _same(remote, local)
    # Both copies read alike after the refusal: nothing was created on either stage under the engine's name.
    _same(stored[0][0], stored[0][1], "read after the refusal")


def _velocities_copy(name: str) -> str:
    """A rigid body, whose engine lists ``velocities``, and points, which declare it, under ``/name``."""
    return f"""
def Xform "{name}"
{{
    def Cube "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
    }}
    def Points "Cloud"
    {{
        point3f[] points = [(0, 0, 0)]
    }}
}}
"""


_VELOCITIES_SCENE = _HEADER + _velocities_copy("R") + _velocities_copy("H")


@_CLIENTS
def test_an_unscoped_engine_name_written_before_the_first_start_is_decided_by_the_prims_it_names(
    companion: bool,
) -> None:
    """Before the first start, ``velocities`` is engine data on a rigid body and a stage attribute on points.

    On the body host code's untyped write is refused NOT_FOUND, as PhysX simulates no stage yet, and the wire type
    creates nothing; on the points, which declare it, the write authors the stage at once. Both clients get host
    code's outcome.

    Args:
        companion: Whether the client has a companion stage.
    """
    with _serve(companion, start=False, scene=_VELOCITIES_SCENE) as (host, client):
        with _boundary(host, "paused"):
            body = _pair(host, client, lambda data, copy: data.write(f"/{copy}/Body", "velocities", _f32([[1, 2, 3]])))
            cloud = _pair(
                host, client, lambda data, copy: data.write(f"/{copy}/Cloud", "velocities", _f32([[[1, 2, 3]]]))
            )
            stored = _states(host, [("Body", "velocities"), ("Cloud", "velocities")])
    assert body[1] == ("ERR", "NOT_FOUND", frozenset()), body
    _same(*body)
    assert cloud[1] == ("OK", None), cloud
    _same(*cloud)
    _same(stored[0][0], stored[0][1], "body read after the refusal")
    assert stored[1][1][0] == "OK", stored[1]
    _close(stored[1][0], stored[1][1])


@_CLIENTS
def test_a_batch_whose_engine_column_only_some_prims_have_is_refused_whole_before_the_first_start(
    companion: bool,
) -> None:
    """Before the first start, a batch's body velocity on a body and on points, which lack it, is refused whole.

    PhysX is loaded but simulates no stage yet. The column is refused NOT_FOUND, as a single write of it is, without the
    scalar-fallback detail, so the stage column before it is not applied; both clients get host code's outcome.

    Args:
        companion: Whether the client has a companion stage.
    """

    def write(data: IData, copy: str) -> None:
        data.write_batch(
            [
                ([f"/{copy}/Cloud"], "lead", np.array([1.0])),
                ([f"/{copy}/Body", f"/{copy}/Cloud"], "physics:velocity", _f32([[0, 0, 0], [0, 0, 0]])),
            ]
        )

    with _serve(companion, start=False, scene=_VELOCITIES_SCENE) as (host, client):
        with _boundary(host, "paused"):
            remote, local = _pair(host, client, write)
            stored = _states(host, [("Cloud", "lead")])
    assert local == ("ERR", "NOT_FOUND", frozenset()), local
    _same(remote, local)
    assert stored[0][1][0] == "ERR", stored
    _same(stored[0][0], stored[0][1], "read after the refusal")


# Values the protocol cannot carry: documented refusals (isaacsim.context.remote docs).

_UNCARRIED_READS: dict[str, tuple[Callable[[IData, str], Any], dict[str, tuple[str, ...]]]] = {
    # The remote refusal of each state: a paused host's context has no wire form for the value, so the client finds no
    # value; a running host's server refuses the engine's value.
    "link inertias": (
        lambda data, copy: data.read(f"/{copy}/Robot", "articulation:inertias"),
        {"paused": ("INVALID_ARGUMENT",), "held": ("NOT_SUPPORTED",)},
    ),
    "link centers of mass": (
        lambda data, copy: data.read(f"/{copy}/Robot", "articulation:coms"),
        {"paused": ("INVALID_ARGUMENT",), "held": ("NOT_SUPPORTED",)},
    ),
    "link transforms": (
        lambda data, copy: data.read(f"/{copy}/Robot", "articulation:link-transforms"),
        {"paused": ("INVALID_ARGUMENT",), "held": ("NOT_SUPPORTED",)},
    ),
    "table of link inertias": (
        lambda data, copy: data.read_attributes([f"/{copy}/Robot"], ["articulation:inertias"]),
        {"paused": ("INVALID_ARGUMENT",), "held": ("INVALID_ARGUMENT",)},
    ),
}
_UNCARRIED_WRITES: dict[str, Callable[[IData, str], Any]] = {
    "indexed friction properties": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_friction_properties(
        _f32([[0.1]]), _f32([[0.1]]), _f32([[0.1]]), dof_indices=[0]
    ),
    "indexed link gravities": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_link_enabled_gravities(
        np.array([[False]]), link_indices=[1]
    ),
    "masked int64 gains": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_dof_gains(
        np.array([[30]], np.int64), dof_indices=[0]
    ),
    "link inertias": lambda data, copy: Articulation(data, f"/{copy}/Robot").set_link_inertias(
        np.tile(np.eye(3, dtype=np.float32).reshape(1, 1, 9), (1, 3, 1))
    ),
}


@_CLIENTS
@_STATES
@pytest.mark.parametrize("read", list(_UNCARRIED_READS))
def test_reads_of_values_the_protocol_cannot_carry_are_refused_remotely(companion: bool, state: str, read: str) -> None:
    """Per-link tensors without a wire form are refused remotely, where host code reads them.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the read.
        read: The read.
    """
    call, refusals = _UNCARRIED_READS[read]
    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote, local = _pair(host, client, call)
    assert local[0] == "OK", local
    assert remote[0] == "ERR" and remote[1:2] == refusals[state], remote


@_CLIENTS
@_STATES
@pytest.mark.parametrize("write", list(_UNCARRIED_WRITES))
def test_writes_of_values_the_protocol_cannot_carry_are_refused_before_they_are_sent(
    companion: bool, state: str, write: str
) -> None:
    """Masked and per-link values without a wire form are refused by the client, where host code writes them.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the write.
        write: The write.
    """
    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote, local = _pair(host, client, _UNCARRIED_WRITES[write])
    assert local == ("OK", None), local
    assert remote == ("ERR", "INVALID_ARGUMENT", frozenset()), remote


# Contact records: refused remotely (not yet in the isaacsim.context.remote docs).

_CONTACT_SCENE = _HEADER + """
def Cube "Ground" (prepend apiSchemas = ["PhysicsCollisionAPI"])
{
    double size = 1
    double3 xformOp:translate = (0, 0, -0.5)
    double3 xformOp:scale = (10, 10, 1)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
}
def Cube "Box" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI", "PhysicsCollisionAPI", "PhysxContactReportAPI",
                          "PhysxRigidBodyAPI"]
)
{
    double size = 0.2
    float physics:mass = 1
    float physxRigidBody:sleepThreshold = 0
    double3 xformOp:translate = (0, 0, 0.1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


@_CLIENTS
@_STATES
def test_contact_records_are_refused_remotely_and_net_contact_forces_match(companion: bool, state: str) -> None:
    """A body's contact records, which Contacts and a contact sensor's radius read, are refused remotely.

    Its net contact force, which the remote sensor example samples, reads as host code reads it, and is not zero.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the reads.
    """
    with _serve(companion, scene=_CONTACT_SCENE) as (host, client):
        host.simulation.step(10 * _TICK_NS)
        with _boundary(host, state):
            records = _outcome(lambda: client.read("/Box", "raw-contact-data"))
            local_records = _outcome(lambda: host.hosted.read("/Box", "raw-contact-data"))
            forces = _outcome(lambda: RigidContact(client, "/Box").get_net_contact_forces())
            local_forces = _outcome(lambda: RigidContact(host.hosted, "/Box").get_net_contact_forces())
            if state == "paused":
                with pytest.raises(RuntimeError, match="does not report contacts"):
                    RigidContact(client, "/Box").get_raw_contact_data()
            else:
                with pytest.raises(StatusError) as refused:
                    RigidContact(client, "/Box").get_raw_contact_data()
                assert refused.value.code.name == "NOT_SUPPORTED"
            assert RigidContact(host.hosted, "/Box").get_raw_contact_data().forces.shape[0] > 0
    assert local_records[0] == "OK", local_records
    assert records == ("ERR", "INVALID_ARGUMENT" if state == "paused" else "NOT_SUPPORTED", frozenset()), records
    assert local_forces[0] == "OK", local_forces
    assert np.any(np.frombuffer(local_forces[1][2], local_forces[1][0]) != 0), local_forces
    _same(forces, local_forces, "net contact forces")


# Pink's gravity compensation in one turn.


@_CLIENTS
@_STATES
@_DYNAMICS
def test_gravity_compensation_forces_after_a_reset_read_as_host_code_reads_them(
    companion: bool, state: str, dynamics: str
) -> None:
    """Reset an arm's joints and read its gravity compensation forces in the same turn, as Pink's startup does.

    GPU dynamics values compare within an absolute 1e-4.

    The reset is a command physics applies before its next step, so the same turn reads the joint positions from before
    it and their forces, on both sides (decision U8: Pink's startup queries after the applied reset).

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the calls.
        dynamics: PhysX CPU or GPU dynamics.
    """
    _requires_cuda(dynamics)

    def reset_and_query(data: IData, copy: str) -> Any:
        robot = Articulation(data, f"/{copy}/Robot")
        robot.set_dof_positions(_f32([[0.3, -0.4]]))
        robot.set_dof_velocities(_f32([[0, 0]]))
        return robot.get_dof_gravity_compensation_forces(), robot.get_dof_positions()

    with _serve(
        companion,
        publish=dynamics == "cpu",
        scene=_SCENE if dynamics == "cpu" else _GPU_SCENE,
        gpu=dynamics == "gpu",
    ) as (
        host,
        client,
    ):
        with _boundary(host, state):
            remote, local = _pair(host, client, reset_and_query)
    assert local[0] == "OK" and np.any(np.frombuffer(local[1][0][2], np.float32) != 0), local
    # The reset is pending: the same turn reads the joint positions from before it.
    assert not np.allclose(np.frombuffer(local[1][1][2], np.float32), [0.3, -0.4]), local
    if dynamics == "cpu":
        _same(remote, local, "forces and joint positions")
    else:
        _close(remote, local)


# A participant's calls in its own activation (MR M: remote write lifecycle, which includes a companion's writes).


def _participant_trajectory(remote: bool, companion: bool) -> list[dict[str, tuple[Any, ...]]]:
    """Run a participant before physics that writes and reads the scene in each of its activations.

    Args:
        remote: Whether the participant joins from a client, or is the host's own.
        companion: Whether the client has a companion stage.

    Returns:
        The outcome of each call, per activation.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    activations: list[dict[str, tuple[Any, ...]]] = []
    errors: list[BaseException] = []
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("controller", position=1)
            simulation.attach_participant("physics", make_physics(), position=2)
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            server = SimulationServer.start(
                simulation,
                hosted,
                SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
            )
            client = None
            if remote:
                connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                if companion:
                    client = make_remote_context(connection, "sim")
                    client.create_from_string(_SCENE)
                    client.finalize()
                else:
                    client = make_remote_context(connection, "sim", stage_free=True)
                client.simulation.create()
                client.simulation.attach_participant("controller", position=1)
                view = client.simulation.bind_view(SimulationViewContext("controller", rate=_RATE))
                data, copy = client, "R"
            else:
                view = simulation.bind_view(SimulationViewContext("controller", rate=_RATE))
                data, copy = hosted, "H"

            def control() -> None:
                try:
                    step = 0
                    while view.step():
                        calls = {
                            "stage write": lambda: data.write(
                                f"/{copy}/Plain",
                                "xformOp:translate",
                                np.array([[step, 1.0, 2.0]]),
                            ),
                            "stage read": lambda: data.read(f"/{copy}/Plain", "xformOp:translate"),
                            "engine write": lambda: data.write(
                                f"/{copy}/Body",
                                "physics:velocity",
                                _f32([[step, 0, 0]]),
                            ),
                            "engine read": lambda: data.read(f"/{copy}/Body", "physics:velocity"),
                            "pose read": lambda: data.read(f"/{copy}/Body", "rigid-body:transforms"),
                            "target write": lambda: data.write(
                                f"/{copy}/Robot",
                                "articulation:dof-position-targets",
                                _f32([[0.1 * step, -0.1 * step]]),
                            ),
                            "joint read": lambda: data.read(f"/{copy}/Robot", "articulation:dof-positions"),
                        }
                        activations.append({name: _outcome(call) for name, call in calls.items()})
                        step += 1
                except BaseException as error:  # noqa: BLE001 - reported by the test thread
                    errors.append(error)

            worker = threading.Thread(target=control)
            worker.start()
            try:
                simulation.step(5 * _TICK_NS)
            finally:
                simulation.stop()
                worker.join(timeout=30)
                ended = not worker.is_alive()
                if client is not None:
                    client.close()
                server.shutdown()
    finally:
        hosted.close()
    assert ended, "the participant's thread did not end"
    assert not errors, errors
    return activations


@_CLIENTS
def test_a_remote_participants_calls_in_its_activation_take_a_local_participants_outcomes(companion: bool) -> None:
    """A participant before physics that writes and reads stage and engine data in each activation, remote and local.

    Each activation's calls take the outcomes, and read the values, of the host's own participant's calls, bit for bit.

    An engine write in the activation is a command physics applies before its next step, so each activation reads the
    velocity the previous one wrote.

    Args:
        companion: Whether the client has a companion stage.
    """
    local = _participant_trajectory(False, False)
    remote = _participant_trajectory(True, companion)
    assert len(local) == 5
    # Each activation reads the velocity the previous one wrote, which physics applied before its step.
    np.testing.assert_allclose(
        [np.frombuffer(calls["engine read"][1][2], np.float32)[0] for calls in local],
        [0, 0, 1, 2, 3],
        atol=1e-3,
    )
    _same(remote, local, "the activations' outcomes")
