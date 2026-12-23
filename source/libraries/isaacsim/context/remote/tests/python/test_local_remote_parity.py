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

"""A remote caller of a host with no engine gets what host code gets from the same call at the same boundary.

The host's stage holds two identical copies of a scene, ``/R`` and ``/H``. A remote client, stage-free or with a
companion stage, calls through the host's SimulationServer on ``/R``; host code makes the same call on the host's
context for ``/H``. Calls are pinned to the time before the first start, a paused run, or a run held open by a
participant's activation. Values compare as bytes, with dtype and shape; refusals by code and transported flags.

Each test id is one parity cell. A cell that reproduces a divergence on this branch is a strict xfail that names the
later change that removes it (plan "local/remote parity under option A": K remote reads from the host, M remote write
lifecycle).
"""

from __future__ import annotations

import queue
import threading
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any, NamedTuple

import numpy as np
import pytest
from isaacsim.client.prims.meshes import Mesh, Points, TetMesh
from isaacsim.client.prims.physics import RigidBody
from isaacsim.client.prims.shapes import Capsule, Cube, Sphere
from isaacsim.common.interfaces import IData
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import StatusError, make_remote_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER


def _copy(name: str) -> str:
    """A copy of the scene under ``/name``: geometry prims, and two unauthored bodies.

    The geometry is a mesh, a cube, a sphere, a capsule, a point cloud and a tetrahedral mesh.

    An Xform holds authored values of one-component types, which a stage lays out with a unit component axis or not;
    two more hold widths of the same length and an empty one.
    """
    return f"""
def Xform "{name}"
{{
    def Mesh "Mesh"
    {{
        point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
        int[] faceVertexCounts = [3]
        int[] faceVertexIndices = [0, 1, 2]
        float3[] extent = [(0, 0, 0), (1, 1, 0)]
    }}
    def Cube "Cube"
    {{
        double size = 1
        float3[] extent = [(-0.5, -0.5, -0.5), (0.5, 0.5, 0.5)]
    }}
    def Sphere "Sphere"
    {{
    }}
    def Capsule "Cap"
    {{
        double radius = 0.5
        double height = 1
        uniform token axis = "Z"
        float3[] extent = [(-0.5, -0.5, -1), (0.5, 0.5, 1)]
    }}
    def Points "Pts"
    {{
        point3f[] points = [(0, 0, 0), (1, 0, 0)]
        float[] widths = [0.2, 0.2]
        float3[] extent = [(-0.1, -0.1, -0.1), (1.1, 0.1, 0.1)]
    }}
    def TetMesh "Tet"
    {{
        point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 1)]
        int4[] tetVertexIndices = [(0, 1, 2, 3)]
        int3[] surfaceFaceVertexIndices = [(0, 1, 3), (0, 2, 1), (0, 3, 2), (1, 2, 3)]
    }}
    def Xform "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double3 xformOp:translate = (0, 3, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Xform "Other" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])
    {{
    }}
    def Xform "Typed"
    {{
        double weight = 5
        float[] widths = [2, 4]
        uint64 frame = 9
        uint64[] ids = [1, 2]
        string label = "hi"
        string[] names = ["a", "b"]
    }}
    def Xform "Pair"
    {{
        float[] widths = [6, 8]
    }}
    def Xform "Unwidened"
    {{
        float[] widths = []
    }}
}}
"""


_SCENE = SIMULATION_STAGE_HEADER + _copy("R") + _copy("H")
_RATE = RationalRate(100)
_TICK_NS = 10_000_000
# The flags a refusal carries over the wire (Status.cpp of isaacsim.protocol.ovsim).
_FLAGS = ("simulation_running", "unpublished", "scalar_fallback", "incompatible_rows", "run_failed", "run_retired")
_BEFORE_START = "before the first start"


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
        strict=True, raises=ParityMismatch, reason=f"reproduced divergence, removed by MR {owner}: {what}"
    )


def _value(value: Any) -> Any:
    """What a result holds, comparable across the copies: arrays as dtype, shape and bytes; tables with their time.

    Table paths keep their prim path below the copy, so a table of another prim or order differs.
    """
    if value is None:
        return None
    if hasattr(value, "columns") and hasattr(value, "paths"):
        return (
            "table",
            value.time,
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
        return "ERR", error.code.name, frozenset(flag for flag in _FLAGS if details.get(flag))
    return "OK", _value(value)


class _Host(NamedTuple):
    hosted: LocalContext
    simulation: Any
    hold: threading.Event
    held: threading.Event
    inside: queue.SimpleQueue


@contextmanager
def _serve(companion: bool, *, start: bool = True) -> Iterator[tuple[_Host, IData]]:
    """Serve the scene from a host with no engine and join it.

    Args:
        companion: Whether the client has a companion stage, or is stage-free.
        start: Whether the host steps once before the client joins, so the run has started.

    Yields:
        The host, and the client's context.
    """
    hosted = LocalContext()
    hosted.create_from_string(_SCENE)
    hosted.finalize()
    hold = threading.Event()
    held = threading.Event()
    hold.set()
    # Calls the holder makes inside its own activation, right after its step begins.
    inside: queue.SimpleQueue = queue.SimpleQueue()
    try:
        with make_simulation(hosted.stage_id) as simulation:
            simulation.create()
            # A participant whose activation the test can hold open, which keeps the run running without a step.
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=_RATE))
            failures: list[BaseException] = []

            def drive() -> None:
                try:
                    while holder.step():
                        while not inside.empty():
                            inside.get()()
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
                    client.create_from_string(_SCENE)
                    client.finalize()
                else:
                    client = make_remote_context(connection, "sim", stage_free=True)
                try:
                    yield _Host(hosted, simulation, hold, held, inside), client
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
    """Pin the calls of the block to ``state``: before the first start, ``paused``, or ``held`` by the holder."""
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


# Geometry setters: the edit and the bounds or faces derived from it, in one batch, or one by one where the context
# refuses the batch with the scalar-fallback hint (client/prims index, "geometry setters").

# Each setter, the prim it edits, the edited attribute and the derived one, the value it requests, and the derived value
# of the edit.
_GEOMETRY_SETTERS: dict[str, tuple[Callable[[IData, str], Any], str, str, str, list[Any], list[Any]]] = {
    "mesh points": (
        lambda data, copy: Mesh(data, f"/{copy}/Mesh").set_points(
            [np.array([[0, 0, 0], [2, 0, 0], [0, 3, 1]], np.float32)]
        ),
        "Mesh",
        "points",
        "extent",
        [[0, 0, 0], [2, 0, 0], [0, 3, 1]],
        [[[0, 0, 0], [2, 3, 1]]],
    ),
    "cube sizes": (
        lambda data, copy: Cube(data, f"/{copy}/Cube").set_sizes(np.array([[4.0]])),
        "Cube",
        "size",
        "extent",
        [4],
        [[[-2, -2, -2], [2, 2, 2]]],
    ),
    "sphere radii": (
        lambda data, copy: Sphere(data, f"/{copy}/Sphere").set_radii(np.array([[2.0]])),
        "Sphere",
        "radius",
        "extent",
        [2],
        [[[-2, -2, -2], [2, 2, 2]]],
    ),
    "capsule axes": (
        lambda data, copy: Capsule(data, f"/{copy}/Cap").set_axes("X"),
        "Cap",
        "axis",
        "extent",
        ["X"],
        [[[-1, -0.5, -0.5], [1, 0.5, 0.5]]],
    ),
    "points widths": (
        lambda data, copy: Points(data, f"/{copy}/Pts").set_widths([np.array([1.0, 1.0], np.float32)]),
        "Pts",
        "widths",
        "extent",
        [1, 1],
        [[[-0.5, -0.5, -0.5], [1.5, 0.5, 0.5]]],
    ),
    "tetrahedra": (
        lambda data, copy: TetMesh(data, f"/{copy}/Tet").set_tet_vertex_indices([np.array([[0, 1, 2, 4]], np.int32)]),
        "Tet",
        "tetVertexIndices",
        "surfaceFaceVertexIndices",
        [[0, 1, 2, 4]],
        [[[0, 1, 4], [0, 2, 1], [0, 4, 2], [1, 2, 4]]],
    ),
}


def _stored(data: IData, path: str, attribute: str) -> Any:
    """A stored value as a nested list, or a token list as it reads."""
    value = data.read(path, attribute)
    return np.asarray(value.numpy()).tolist() if hasattr(value, "numpy") else list(value)


def _geometry_cells() -> Iterator[Any]:
    for companion in (False, True):
        for state in (_BEFORE_START, "paused", "held"):
            for setter in _GEOMETRY_SETTERS:
                client = "companion" if companion else "stage-free"
                yield pytest.param(companion, state, setter, id=f"{client}-{state}-{setter}")


@pytest.mark.parametrize(("companion", "state", "setter"), list(_geometry_cells()))
def test_a_geometry_setter_publishes_the_edited_value_and_its_bounds_as_host_code(
    companion: bool, state: str, setter: str
) -> None:
    """A geometry setter's edited value, its derived extent or faces, and their publication times match host code's.

    Both copies store the requested value and the value derived from it: during a run from one batch, and before the
    first start from the edit and then the derived value, which the context takes one by one.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the edit.
        setter: The setter.
    """
    call, prim, edited, derived, requested, new = _GEOMETRY_SETTERS[setter]
    with _serve(companion, start=state != _BEFORE_START) as (host, client):
        with _boundary(host, state):
            remote = _outcome(lambda: call(client, "R"))
            local = _outcome(lambda: call(host.hosted, "H"))
        if state != _BEFORE_START:
            host.simulation.step(_TICK_NS)
        stored = {copy: _stored(host.hosted, f"/{copy}/{prim}", edited) for copy in ("R", "H")}
        values = {copy: _stored(host.hosted, f"/{copy}/{prim}", derived) for copy in ("R", "H")}
        compared = {
            attribute: [
                (
                    _outcome(lambda: host.hosted.read(f"/{copy}/{prim}", attribute)),
                    _outcome(lambda: host.hosted.read_with_timestamps(f"/{copy}/{prim}", attribute)),
                )
                for copy in ("R", "H")
            ]
            for attribute in (edited, derived)
        }
    assert remote == local == ("OK", None)
    for copy, value in stored.items():
        if isinstance(requested[0], str):
            assert value == requested, f"{copy}: {edited}"
        else:
            np.testing.assert_array_equal(np.ravel(value), np.ravel(requested), err_msg=f"{copy}: {edited}")
    for copy, value in values.items():
        np.testing.assert_allclose(np.asarray(value, np.float64), np.asarray(new, np.float64), err_msg=f"{copy}")
    for attribute, copies in compared.items():
        _same(copies[0], copies[1], attribute)


@pytest.mark.parametrize("state", ["paused", "held"])
@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_dependent_second_geometry_setter_in_one_step_is_refused_whole(companion: bool, state: str) -> None:
    """During a run, a second setter on one prim before a step is refused with WRITE_CONFLICT and stores nothing.

    Both setters write the capsule's extent, so the second batch repeats a column the first one queued for the same
    input. The prim keeps the first setter's radius and the extent derived from it, on the remote and the host copy.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the edits.
    """
    with _serve(companion) as (host, client):
        outcomes = {}
        with _boundary(host, state):
            for copy, data in (("R", client), ("H", host.hosted)):
                capsule = Capsule(data, f"/{copy}/Cap")
                outcomes[copy] = (
                    _outcome(lambda capsule=capsule: capsule.set_radii(np.array([[2.0]]))),
                    _outcome(lambda capsule=capsule: capsule.set_heights(np.array([[6.0]]))),
                )
        host.simulation.step(_TICK_NS)
        stored = {
            copy: [_stored(host.hosted, f"/{copy}/Cap", attribute) for attribute in ("radius", "height", "extent")]
            for copy in ("R", "H")
        }
    for copy, (first, second) in outcomes.items():
        assert first == ("OK", None), (copy, first)
        assert second[:2] == ("ERR", "WRITE_CONFLICT"), (copy, second)
    for copy, (radius, height, extent) in stored.items():
        assert (np.ravel(radius).tolist(), np.ravel(height).tolist()) == ([2.0], [1.0]), copy
        np.testing.assert_allclose(extent, [[[-2, -2, -2.5], [2, 2, 2.5]]], err_msg=copy)


def test_a_geometry_setter_inside_the_callers_own_activation_derives_from_the_edit() -> None:
    """Host code inside its own participant's activation takes the fallback, and its bounds follow the edit.

    There the context refuses the batch with the scalar-fallback hint, and a read returns the last published geometry,
    so bounds read back after the edit would keep the old geometry. Each setter family writes its edit, then the
    derived value it computed from the edit.
    """
    calls = [
        _GEOMETRY_SETTERS[setter]
        for setter in ("cube sizes", "capsule axes", "mesh points", "points widths", "tetrahedra")
    ]
    with _serve(False) as (host, _):
        done = threading.Event()
        failures: list[BaseException] = []

        def inside() -> None:
            try:
                for call, *_ in calls:
                    call(host.hosted, "H")
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                failures.append(error)
            finally:
                done.set()

        host.inside.put(inside)
        host.simulation.step(_TICK_NS)
        assert done.wait(timeout=30), "the holder did not run the setters"
        assert not failures, failures
        host.simulation.step(_TICK_NS)
        values = [_stored(host.hosted, f"/H/{prim}", derived) for _, prim, _, derived, *_ in calls]
    for (_, prim, _, _, _, new), value in zip(calls, values, strict=True):
        np.testing.assert_allclose(np.asarray(value, np.float64), np.asarray(new, np.float64), err_msg=prim)


# Unauthored attributes that schemas declare, such as those sensors read (MR K).


def _table_of(table: Any, paths: list[str]) -> Any:
    """Check that a table lists the queried prims in query order, and return it."""
    assert [str(path) for path in table.paths] == paths, (table.paths, paths)
    return table


_SCHEMA_ATTRIBUTES = {
    "velocity": ("Body", "physics:velocity"),
    "mass": ("Body", "physics:mass"),
    "center of mass": ("Body", "physics:centerOfMass"),
    "rigid body enabled": ("Body", "physics:rigidBodyEnabled"),
    "radius": ("Sphere", "radius"),
    "visibility": ("Cube", "visibility"),
}
_SCHEMA_READS: dict[str, Callable[[IData, str, str], Any]] = {
    "read": lambda data, path, attribute: data.read(path, attribute),
    "batch": lambda data, path, attribute: data.read_batch([path], [attribute]),
    "table": lambda data, path, attribute: _table_of(data.read_attributes([path], [attribute]), [path]),
    "timestamped": lambda data, path, attribute: data.read_with_timestamps(path, attribute),
}
# Batches that host code declines to the scalar fallback before the first start or while paused, where a remote batch
# serves what single reads of each attribute give (RemoteContext::readBatch()): attributes per state, the
# same for both clients.
_SCHEMA_BATCH_SERVED = {
    _BEFORE_START: {"mass", "center of mass", "radius", "visibility"},
    "paused": {"mass", "center of mass", "radius", "visibility"},
    "held": set(),
}


def _schema_cells() -> Iterator[Any]:
    for state in (_BEFORE_START, "paused", "held"):
        for read in _SCHEMA_READS:
            for attribute in _SCHEMA_ATTRIBUTES:
                yield pytest.param(state, read, attribute, id=f"{state}-{read}-{attribute}")


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize(("state", "read", "attribute"), list(_schema_cells()))
def test_an_unauthored_schema_attribute_reads_as_host_code_reads_it(
    companion: bool, state: str, read: str, attribute: str
) -> None:
    """An attribute a prim's schemas declare and nothing authored reads as host code reads it, or is refused alike.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the read.
        read: The read form: single, batch, table or timestamped.
        attribute: The attribute.
    """
    prim, name = _SCHEMA_ATTRIBUTES[attribute]
    call = _SCHEMA_READS[read]
    with _serve(companion, start=state != _BEFORE_START) as (host, client):
        with _boundary(host, state):
            remote = _outcome(lambda: call(client, f"/R/{prim}", name))
            local = _outcome(lambda: call(host.hosted, f"/H/{prim}", name))
            single = _outcome(lambda: host.hosted.read(f"/H/{prim}", name))
    if read == "batch" and attribute in _SCHEMA_BATCH_SERVED[state]:
        # The documented exclusion: host code declines, and the remote batch holds what a single read gives.
        assert local[0] == "ERR" and local[2] == frozenset({"scalar_fallback"}), local
        assert single[0] == "OK", single
        assert remote == ("OK", [single[1]]), (remote, single)
        return
    _same(remote, local, f"{read} of {name}")


# A write that creates an attribute the prim's schemas declare (item P).

# Each write's prims, attribute, value, the shape the declared type reads in, and the type a table names, where a table
# of the attribute is served (not for body velocities, which a table reads from an engine). The angular velocity is
# written as float64, which the declared `vector3f` converts.
_FIRST_WRITES: dict[str, tuple[tuple[str, ...], str, np.ndarray, tuple[int, ...], str | None]] = {
    "display color": (
        ("Cube",),
        "primvars:displayColor",
        np.array([[[0.0, 1.0, 0.0]]], np.float32),
        (1, 1, 3),
        "color3f_array",
    ),
    "display colors of three prims": (
        ("Cube", "Sphere", "Mesh"),
        "primvars:displayColor",
        np.array([[[0.0, 1.0, 0.0]], [[1.0, 0.0, 0.0]], [[0.0, 0.0, 1.0]]], np.float32),
        (3, 1, 3),
        "color3f_array",
    ),
    "velocity": (("Body",), "physics:velocity", np.array([[0.0, 0.0, 2.0]], np.float32), (1, 3), None),
    "velocities of two bodies": (
        ("Body", "Other"),
        "physics:velocity",
        np.array([[0.0, 0.0, 2.0], [1.0, 0.0, 0.0]], np.float32),
        (2, 3),
        None,
    ),
    "angular velocity": (("Body",), "physics:angularVelocity", np.array([[0.5, 0.0, 0.0]], np.float64), (1, 3), None),
}


def _first_write_cells() -> Iterator[Any]:
    for write, (_, name, _, _, _) in _FIRST_WRITES.items():
        # Inside an activation, host code with no engine refuses body velocities, which are engine data, with
        # PRECONDITION_FAILED: nothing creates them there.
        for state in ("paused",) if name.startswith("physics:") else ("paused", "held"):
            yield pytest.param(state, write, id=f"{state}-{write}")


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize(("state", "write"), list(_first_write_cells()))
def test_a_first_write_of_a_declared_attribute_creates_it_with_the_declared_type(
    companion: bool, state: str, write: str
) -> None:
    """A write of an attribute that the prims lack and their schemas declare creates it with the declared type.

    The run creates the attribute from what it is written, so host code's write and a client's write through the host
    both name the declared type: a display color of shape (prims, 1, 3) is a `color3f[]`, not refused, and a velocity
    reads one row of three numbers, not an array of one-number values.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the write.
        write: The write.
    """
    prims, name, value, shape, type_name = _FIRST_WRITES[write]
    paths = {copy: [f"/{copy}/{prim}" for prim in prims] for copy in ("R", "H")}
    with _serve(companion) as (host, client):
        with _boundary(host, state):
            remote = _outcome(lambda: client.write(paths["R"], name, value))
            local = _outcome(lambda: host.hosted.write(paths["H"], name, value))
        host.simulation.step(_TICK_NS)
        reads = {copy: _outcome(lambda copy=copy: host.hosted.read(paths[copy], name)) for copy in ("R", "H")}
        types = {
            copy: host.hosted.read_attributes(paths[copy], [name]).columns[0].type_name if type_name else None
            for copy in ("R", "H")
        }
    assert local == ("OK", None), local
    _same(remote, local, f"write of {name}")
    expected = ("OK", ("float32", shape, value.astype(np.float32).tobytes()))
    assert reads == {"R": expected, "H": expected}, reads
    assert types == {"R": type_name, "H": type_name}, types


# A body's velocities, unauthored, written through its class, which writes them as one batch: every route creates the
# declared `vector3f`.


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_body_class_creates_its_velocities_with_the_declared_type(companion: bool) -> None:
    """``RigidBody.set_velocities`` creates the unauthored velocities as host code's call does, reading ``(1, 3)``.

    Args:
        companion: Whether the client has a companion stage.
    """
    linear, angular = np.array([[0.0, 0.0, 2.0]], np.float32), np.array([[0.5, 0.0, 0.0]], np.float32)
    with _serve(companion) as (host, client):
        RigidBody(client, "/R/Body").set_velocities(linear, angular)
        RigidBody(host.hosted, "/H/Body").set_velocities(linear, angular)
        host.simulation.step(_TICK_NS)
        read = {copy: _value(RigidBody(host.hosted, f"/{copy}/Body").get_velocities()) for copy in ("R", "H")}
    assert read["R"] == read["H"], read
    assert [(dtype, shape) for dtype, shape, _ in read["H"]] == [("float32", (1, 3))] * 2, read["H"]


# Untyped writes that no prim's declared type fits: values with an axis the type does not have, and fewer rows than
# prims. Host code refuses them, and the prims read as before.
_UNFIT_WRITES: dict[str, tuple[tuple[str, ...], str, np.ndarray]] = {
    "velocity with a unit axis": (("Body",), "physics:velocity", np.array([[[0.0], [0.0], [2.0]]], np.float32)),
    "display color of rank four": (("Cube",), "primvars:displayColor", np.ones((1, 1, 1, 3), np.float32)),
    "one display color for two prims": (("Cube", "Sphere"), "primvars:displayColor", np.ones((1, 1, 3), np.float32)),
    "one velocity for two bodies": (("Body", "Other"), "physics:velocity", np.ones((1, 3), np.float32)),
}


def _unfit_cells() -> Iterator[Any]:
    for write in _UNFIT_WRITES:
        for companion in (False, True):
            # A stage-free client names the declared type of one row for several prims, and the host broadcasts it.
            marks = (
                [_divergence("stage-free naming follow-up", "a stage-free client broadcasts one vector row to prims")]
                if write == "one velocity for two bodies" and not companion
                else []
            )
            client = "companion" if companion else "stage-free"
            yield pytest.param(companion, write, marks=marks, id=f"{write}-{client}")


@pytest.mark.parametrize(("companion", "write"), list(_unfit_cells()))
def test_a_write_that_the_declared_type_does_not_fit_is_refused_as_host_code_refuses_it(
    companion: bool, write: str
) -> None:
    """A write that does not fit the declared type is refused, through the host as in host code, and changes nothing.

    Args:
        companion: Whether the client has a companion stage.
        write: The write.
    """
    prims, name, value = _UNFIT_WRITES[write]
    paths = {copy: [f"/{copy}/{prim}" for prim in prims] for copy in ("R", "H")}
    with _serve(companion) as (host, client):
        before = _outcome(lambda: host.hosted.read(paths["H"], name))
        remote = _outcome(lambda: client.write(paths["R"], name, value))
        local = _outcome(lambda: host.hosted.write(paths["H"], name, value))
        host.simulation.step(_TICK_NS)
        reads = {copy: _outcome(lambda copy=copy: host.hosted.read(paths[copy], name)) for copy in ("R", "H")}
    assert local == ("ERR", "INVALID_ARGUMENT", frozenset()), local
    _same(remote, local, f"write of {name}")
    assert reads == {"R": before, "H": before}, (reads, before)


# Authored values of one-component types: the remote keeps the layout host code reads them in (MR K).

_TYPED_ATTRIBUTES = ("weight", "widths", "frame", "ids", "label", "names")
_TYPED_READS: dict[str, Callable[[IData, str, str, int | None], Any]] = {
    "read": lambda data, path, attribute, time: data.read(path, attribute, time),
    "timestamped": lambda data, path, attribute, time: data.read_with_timestamps(path, attribute, time),
    "table": lambda data, path, attribute, time: _table_of(data.read_attributes([path], [attribute], time), [path]),
    "batch": lambda data, path, attribute, time: data.read_batch([path], [attribute], time),
}
# The boundaries of the reads, each as a state to hold and whether the reads name the first step's time.
_TYPED_STATES = {
    _BEFORE_START: (_BEFORE_START, False),
    "paused": ("paused", False),
    "held": ("held", False),
    "paused, at a time": ("paused", True),
    "held, at a time": ("held", True),
}
# Before the first start, or while paused without a time, the stage's table holds a `uint64[]` column, and the
# dictionary ids of a `string[]` one, untyped, as rows of shape (2, 1) that the protocol carries without the unit axis,
# where no declared type restores it (RemoteContext::readAttributes()).
_TYPED_TABLE_RESIDUAL = {(state, attribute) for state in (_BEFORE_START, "paused") for attribute in ("ids", "names")}
# A remote batch packs the rows of the host's table as the client reads it, which hold a value per prim as one element,
# so a column can take their layout rather than a single read's (RemoteContext::readBatch()): during a run or at a time,
# a `uint64` value and a string's dictionary id gain a unit axis; before the first start, or while paused without a time,
# the rows above lack one.
_TYPED_GAINS_AXIS = {
    (state, attribute) for state in ("held", "paused, at a time", "held, at a time") for attribute in ("frame", "label")
}
_TYPED_LOSES_AXIS = _TYPED_TABLE_RESIDUAL


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize("state", list(_TYPED_STATES))
@pytest.mark.parametrize("read", list(_TYPED_READS))
def test_authored_values_of_one_component_types_read_in_host_codes_layout(
    companion: bool, state: str, read: str
) -> None:
    """Authored scalars, scalar arrays, `uint64` values and strings read as host code reads them, in every form.

    A batch holds what a single read gives, except in the documented layout of the table rows the client reads.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the reads, and whether they name the first step's time.
        read: The read form.
    """
    call = _TYPED_READS[read]
    boundary, timed = _TYPED_STATES[state]
    time = _TICK_NS if timed else None
    with _serve(companion, start=boundary != _BEFORE_START) as (host, client):
        with _boundary(host, boundary):
            results = {
                attribute: (
                    _outcome(lambda attribute=attribute: call(client, "/R/Typed", attribute, time)),
                    _outcome(lambda attribute=attribute: call(host.hosted, "/H/Typed", attribute, time)),
                )
                for attribute in _TYPED_ATTRIBUTES
            }
            singles = {
                attribute: _outcome(lambda attribute=attribute: host.hosted.read("/H/Typed", attribute, time))
                for attribute in _TYPED_ATTRIBUTES
            }
    for attribute, (remote, local) in results.items():
        if read == "table" and (state, attribute) in _TYPED_TABLE_RESIDUAL:
            # The documented residual: the same numbers, one axis fewer.
            assert remote[0] == local[0] == "OK", (remote, local)
            remote_rows, local_rows = remote[1][3][0][2], local[1][3][0][2]
            assert [row[1] for row in local_rows] == [(2, 1)] and [row[1] for row in remote_rows] == [(2,)]
            assert [row[2] for row in remote_rows] == [row[2] for row in local_rows]
            continue
        if read == "batch":
            # Host code's batch declines before the first start and while paused without a time; the remote one holds a
            # single read's numbers, in the layout of the table rows the client reads where that differs.
            single = singles[attribute]
            assert single[0] == "OK", single
            if boundary != "held" and not timed:
                assert local[0] == "ERR" and local[2] == frozenset({"scalar_fallback"}), local
            else:
                assert local == ("OK", [single[1]]), (local, single)
            expected = single[1]
            if (state, attribute) in _TYPED_GAINS_AXIS:
                expected = (expected[0], (*expected[1], 1), expected[2])
            elif (state, attribute) in _TYPED_LOSES_AXIS:
                expected = (expected[0], expected[1][:-1], expected[2])
            assert remote == ("OK", [expected]), (attribute, remote, single)
            continue
        _same(remote, local, f"{read} of {attribute}")


# Batches the host's table refuses, and batches whose columns fail (MR K).

_BATCHES = {
    "engine field": ("Body", ["physics:velocity"]),
    "text": ("Cube", ["visibility"]),
    "text, then a missing attribute": ("Cube", ["visibility", "custom:missing"]),
    "a missing attribute, then text": ("Cube", ["custom:missing", "visibility"]),
    "a prim without the attribute": ("Cube", ["radius"]),
    "numbers and text": ("Cube", ["size", "visibility"]),
}


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize("state", [_BEFORE_START, "paused", "held"])
def test_batch_refusals_take_host_codes_outcome(companion: bool, state: str) -> None:
    """Each kind of refusal a batch meets takes host code's outcome, or the documented exclusion.

    A refusal that allows the scalar fallback reaches the caller; a table the host refuses otherwise is read column by
    column, so the first failing column's refusal is the batch's; any other refusal is the batch's.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the batches.
    """
    with _serve(companion, start=state != _BEFORE_START) as (host, client):
        with _boundary(host, state):
            results = {
                name: (
                    _outcome(lambda prim=prim, fields=fields: client.read_batch([f"/R/{prim}"], fields)),
                    _outcome(lambda prim=prim, fields=fields: host.hosted.read_batch([f"/H/{prim}"], fields)),
                    [
                        _outcome(lambda prim=prim, field=field: host.hosted.read(f"/H/{prim}", field))
                        for field in fields
                    ],
                )
                for name, (prim, fields) in _BATCHES.items()
            }
    for name, (remote, local, singles) in results.items():
        if state != "held" and local[0] == "ERR" and local[2] == frozenset({"scalar_fallback"}) and remote != local:
            # The documented exclusion (Q1): what single reads of each attribute give, or the first one's refusal.
            failed = [single for single in singles if single[0] == "ERR"]
            assert remote == (failed[0] if failed else ("OK", [single[1] for single in singles])), (name, remote)
            continue
        _same(remote, local, name)


# Batches of several prims whose rows differ in length, each with a column the host's table refuses (text), so the client
# reads them column by column.
_RAGGED_BATCHES = {
    "text of three prims": (["Mesh", "Tet", "Cube"], ["visibility", "purpose"]),
    "points of different lengths, then text": (["Mesh", "Tet"], ["points", "visibility"]),
    "text, then points of different lengths": (["Mesh", "Tet"], ["visibility", "points"]),
}
_INCOMPATIBLE_ROWS = ("ERR", "INVALID_ARGUMENT", frozenset({"incompatible_rows"}))


def _refusal(call: Callable[[], Any]) -> tuple[Any, ...]:
    """The code, transported flags and ``attribute`` detail of the refusal a call raised."""
    with pytest.raises(StatusError) as raised:
        call()
    details = dict(raised.value.details)
    return (
        raised.value.code.name,
        frozenset(flag for flag in _FLAGS if details.get(flag)),
        details.get("attribute"),
    )


# Selections whose rows differ in length: two point clouds; and widths of three prims, one of them empty, first or last.
_RAGGED_READS = {
    "points": (["Mesh", "Tet"], "points"),
    "empty widths first": (["Unwidened", "Typed", "Pair"], "widths"),
    "empty widths last": (["Typed", "Pair", "Unwidened"], "widths"),
}


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize("state", [_BEFORE_START, "paused", "held", "timed"])
def test_a_single_read_of_rows_of_different_lengths_takes_host_codes_refusal(companion: bool, state: str) -> None:
    """A single read of numeric arrays of different lengths is refused as host code's, with its code and details.

    The host answers the read as one array per prim, which the client cannot hold as one array of values.

    Args:
        companion: Whether the client has a companion stage.
        state: The simulation boundary of the read; ``timed`` reads at the first step's time while paused.
    """
    when = _TICK_NS if state == "timed" else None
    with _serve(companion, start=state != _BEFORE_START) as (host, client):
        with _boundary(host, "held" if state == "held" else "paused"):
            results = {
                name: (
                    _refusal(lambda prims=prims, field=field: client.read([f"/R/{p}" for p in prims], field, when)),
                    _refusal(
                        lambda prims=prims, field=field: host.hosted.read([f"/H/{p}" for p in prims], field, when)
                    ),
                )
                for name, (prims, field) in _RAGGED_READS.items()
            }
    for name, (remote, local) in results.items():
        assert local == ("INVALID_ARGUMENT", frozenset({"incompatible_rows"}), _RAGGED_READS[name][1]), (name, local)
        _same(remote, local, name)


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
@pytest.mark.parametrize("state", ["held", "timed"])
def test_a_batch_of_several_prims_read_column_by_column_takes_host_codes_outcome(companion: bool, state: str) -> None:
    """A batch of several prims with rows of different lengths, read column by column, takes host code's outcome.

    A batch with numeric rows of different lengths takes the single read's refusal, as host code's does.

    Args:
        companion: Whether the client has a companion stage.
        state: Held by the holder without a time, or at the first step's time.
    """
    when = _TICK_NS if state == "timed" else None
    with _serve(companion) as (host, client):
        with _boundary(host, "held" if state == "held" else "paused"):
            results = {
                name: (
                    _outcome(
                        lambda prims=prims, fields=fields: client.read_batch([f"/R/{p}" for p in prims], fields, when)
                    ),
                    _outcome(
                        lambda prims=prims, fields=fields: host.hosted.read_batch(
                            [f"/H/{p}" for p in prims], fields, when
                        )
                    ),
                    _outcome(lambda prims=prims: client.read([f"/R/{p}" for p in prims], "points", when)),
                )
                for name, (prims, fields) in _RAGGED_BATCHES.items()
            }
    for name, (remote, local, points) in results.items():
        if "points" in name:
            assert local == _INCOMPATIBLE_ROWS, (name, local)
            assert remote == points == _INCOMPATIBLE_ROWS, (name, remote, points)
            continue
        assert remote[0] == "OK" and len(remote[1][0]) == 3, (name, remote)
        _same(remote, local, name)


def _absence(call: Callable[[], Any]) -> tuple[Any, ...]:
    """The refusal a call raised: its code, whether it names an absence, and the path it names under its copy."""
    with pytest.raises(StatusError) as raised:
        call()
    details = dict(raised.value.details)
    return raised.value.code.name, "absent" in details, details.get("path", "")[3:]


@pytest.mark.parametrize("fields", [["mass"], ["visibility"], ["mass", "visibility"]])
@pytest.mark.parametrize("prims", [["Nope"], ["Cube", "Nope"]], ids=["missing", "present-and-missing"])
@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_timed_batch_names_the_absence_host_code_names(companion: bool, prims: list[str], fields: list[str]) -> None:
    """A batch at a time that meets a missing prim or value names the path host code's batch names, as an absence.

    The host's table refuses it without naming the path, so the client names it from the column reads. A remote read
    names a missing prim as a missing value (``absent`` is ``attribute``), as a remote single read does.

    Args:
        companion: Whether the client has a companion stage.
        prims: The prims of the batch, under each copy.
        fields: The attributes of the batch.
    """
    with _serve(companion) as (host, client):
        remote = _absence(lambda: client.read_batch([f"/R/{prim}" for prim in prims], fields, _TICK_NS))
        local = _absence(lambda: host.hosted.read_batch([f"/H/{prim}" for prim in prims], fields, _TICK_NS))
    assert remote == local == ("INVALID_ARGUMENT", True, remote[2]), (remote, local)
    assert remote[2] in prims


# A visibility edit before the first start, as the remote_control example makes (MR M).


@pytest.mark.parametrize("state", [_BEFORE_START, "paused"])
@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_visibility_edit_reads_as_host_codes_before_and_after_the_run_steps(companion: bool, state: str) -> None:
    """Hide a cube before the first start or while paused; it reads as host code's cube before and after a step.

    The comparisons run in order, so a cell expecting a divergence expects the first mismatch only.

    Args:
        companion: Whether the client has a companion stage.
        state: Before the first start, or paused.
    """
    with _serve(companion, start=state != _BEFORE_START) as (host, client):
        client.simulation.create()
        hidden = np.array([[False]])
        assert _outcome(lambda: Cube(client, "/R/Cube").set_visibilities(hidden)) == ("OK", None)
        assert _outcome(lambda: Cube(host.hosted, "/H/Cube").set_visibilities(hidden)) == ("OK", None)
        written = [
            _outcome(lambda: Cube(data, f"/{copy}/Cube").get_visibilities())
            for data, copy in ((client, "R"), (host.hosted, "H"))
        ]
        host.simulation.step(_TICK_NS)
        stepped = [
            _outcome(lambda: Cube(data, f"/{copy}/Cube").get_visibilities())
            for data, copy in ((client, "R"), (host.hosted, "H"))
        ]
    hidden_now = ("OK", ("bool", (1, 1), b"\x00"))
    assert stepped[0] == stepped[1] == hidden_now
    # Host code's edit before the first start authors the stage, visible at once; while paused it is the run's input,
    # visible once the run steps.
    assert written[1] == (hidden_now if state == _BEFORE_START else ("OK", ("bool", (1, 1), b"\x01")))
    _same(written[0], written[1], "visibility before the step")


# A participant view's invalid output (MR M).


def _view_outputs(remote: bool, companion: bool) -> tuple[list[tuple[str, tuple[Any, ...]]], list[tuple[Any, ...]]]:
    """Write two outputs and a repeated one in a participant's first activation, remote or in-process.

    Any failure of the participant's step fails the test.

    Args:
        remote: Whether the participant joins from a client, or is the host's own.
        companion: Whether the client has a companion stage.

    Returns:
        The outcome of each write, and what the host reads of the two outputs once the run stopped.
    """
    log: list[tuple[str, tuple[Any, ...]]] = []
    failures: list[BaseException] = []
    with _serve(companion, start=False) as (host, client):
        host.simulation.attach_participant("controller", position=2)
        if remote:
            client.simulation.create()
            client.simulation.attach_participant("controller", position=2)
            view = client.simulation.bind_view(SimulationViewContext("controller", rate=_RATE))
        else:
            view = host.simulation.bind_view(SimulationViewContext("controller", rate=_RATE))
        path = "/R/Cube" if remote else "/H/Cube"

        def control() -> None:
            try:
                first = True
                while True:
                    stepped = _outcome(view.step)
                    if stepped[0] != "OK":
                        raise AssertionError(f"the participant's step failed: {stepped}")
                    if not stepped[1]:
                        return
                    if first:
                        log.append(("output", _outcome(lambda: view.write(path, "custom:a", np.array([1.0])))))
                        log.append(("other output", _outcome(lambda: view.write(path, "custom:b", np.array([2.0])))))
                        log.append(("repeated output", _outcome(lambda: view.write(path, "custom:a", np.array([3.0])))))
                        first = False
            except BaseException as error:  # noqa: BLE001 - reported by the test thread
                failures.append(error)

        worker = threading.Thread(target=control)
        worker.start()
        try:
            host.simulation.step(3 * _TICK_NS)
        finally:
            host.simulation.stop()
            worker.join(timeout=30)
        assert not worker.is_alive(), "the participant did not end with the run"
        assert not failures, failures
        outputs = [_outcome(lambda: host.hosted.read(path, name)) for name in ("custom:a", "custom:b")]
    return log, outputs


@pytest.mark.parametrize("companion", [False, True], ids=["stage-free", "companion"])
def test_a_remote_views_repeated_output_fails_its_write_and_keeps_the_others_as_an_in_process_views(
    companion: bool,
) -> None:
    """A participant's repeated output fails its ``write()`` and keeps the activation's other outputs, remote or not.

    The comparisons run in order, so the expected divergence is the first mismatch only.

    Args:
        companion: Whether the client has a companion stage.
    """
    local_log, local_outputs = _view_outputs(False, False)
    assert local_log[2] == ("repeated output", ("ERR", "WRITE_CONFLICT", frozenset()))
    assert [outcome[0] for outcome in local_outputs] == ["OK", "OK"]
    remote_log, remote_outputs = _view_outputs(True, companion)
    _same(remote_log, local_log, "outcomes of the writes")
    _same(remote_outputs, local_outputs, "outputs")
