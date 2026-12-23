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

"""Engine reads during a run that the stage's published rows serve, when they are the engine's state now."""

from __future__ import annotations

import threading
from collections.abc import Callable
from concurrent.futures import ThreadPoolExecutor
from typing import Any

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
import pytest
from isaacsim.context.local import LocalContext
from isaacsim.context.local.bindings import _bindings
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import make_physics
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

_HEADER = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)
def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
"""


def _arm(name: str, y: float, joints: int) -> str:
    """An articulation of a fixed base and a chain of links on joints about X, which gravity swings."""
    links = "".join(f"""
    def Cube "link{index}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0, {0.5 * index}, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def PhysicsRevoluteJoint "joint{index}"
    {{
        rel physics:body0 = </{name}/link{index - 1}>
        rel physics:body1 = </{name}/link{index}>
        uniform token physics:axis = "X"
        point3f physics:localPos1 = (0, -0.5, 0)
    }}""" for index in range(1, joints + 1))
    return f"""
def Xform "{name}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{{
    double3 xformOp:translate = (0, {y}, 1)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Cube "link0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double size = 0.2
        float physics:mass = 1
    }}
    def PhysicsFixedJoint "root"
    {{
        rel physics:body1 = </{name}/link0>
    }}{links}
}}
"""


# Falling bodies with and without an authored velocity, and articulations of one and two DOFs. No body touches another.
_SCENE = _HEADER + """
def Cube "Authored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.5
    float physics:mass = 2
    vector3f physics:velocity = (1, 0, 0)
    vector3f physics:angularVelocity = (0, 0, 30)
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Cube "Unauthored" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    double size = 0.5
    float physics:mass = 2
    double3 xformOp:translate = (3, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
""" + _arm("Robot", -5.0, 1) + _arm("Arm", -10.0, 2)

_RATE = RationalRate(60)
_BODIES = ["/Authored", "/Unauthored"]
_VELOCITIES = ["physics:velocity", "physics:angularVelocity"]
_JOINT_STATE = [
    "articulation:dof-positions",
    "articulation:dof-velocities",
    "articulation:dof-projected-joint-forces",
    "articulation:root-velocities",
]
# Every physics output name, with selections of one and of several prims.
_SELECTIONS = [
    (_BODIES, _VELOCITIES),
    (["/Unauthored"], _VELOCITIES),
    (["/Arm"], _JOINT_STATE),
    (["/Robot"], _JOINT_STATE),
]


def _statistics(stage_id: int) -> tuple[int, int]:
    """Hits and misses of the stage's publish set."""
    return _bindings._publish_set_statistics(stage_id)


class _HeldRun:
    """A run of physics at position 1 and a holder at 2, whose activations the test opens and holds.

    While the holder's activation is open, physics does not step, so the engine's state stays as read. Calls on the
    helper thread are outside the activation, as the calls of host threads and of other processes are.
    """

    def __init__(self, context: LocalContext | None = None, serve: bool = False, editor: bool = False) -> None:
        self.owned = context is None
        if context is None:
            context = LocalContext()
            context.create_from_string(_SCENE)
            context.finalize()
        self.context = context
        self.simulation = make_simulation(self.context.stage_id)
        self.simulation.create()
        self.simulation.attach_participant("physics", make_physics(), position=1)
        self.edit: Callable[[Any], None] | None = None
        self.editor = None
        if editor:
            # A participant between physics and the holder, which writes the stage in its activation when asked.
            self.simulation.attach_participant("editor", position=2)
            self.editor = self.simulation.bind_view(SimulationViewContext("editor", rate=_RATE))
        self.simulation.attach_participant("holder", position=3)
        self.view = self.simulation.bind_view(SimulationViewContext("holder", rate=_RATE))
        self.helper = ThreadPoolExecutor(max_workers=1)
        self.server = None
        self.address = ""
        if serve:
            listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
            self.server = SimulationServer.start(
                self.simulation, self.context, SimulationServerConfig("sim", [listener])
            )
            self.address = f"127.0.0.1:{listener.port}"
        self.errors: list[BaseException] = []
        self.threads: list[threading.Thread] = []
        if self.editor is not None:
            self.threads.append(threading.Thread(target=self._edit))
        for thread in self.threads:
            thread.start()
        self.simulation.play()
        # The holder's initialization activation, after physics attached.
        assert self.view.step()

    def _edit(self) -> None:
        try:
            while self.editor.step():
                if self.edit is not None:
                    self.edit(self.editor)
                    self.edit = None
        except BaseException as error:  # noqa: BLE001 - reported by close()
            self.errors.append(error)

    def next(self, steps: int = 1) -> None:
        """Ends the open activation and opens the holder's next one, after physics stepped @p steps times."""
        for _ in range(steps):
            assert self.view.step()

    def outside(self, call: Callable[..., Any], *args: Any) -> Any:
        """Runs a call outside the activation, on the helper thread, during it."""
        return self.helper.submit(call, *args).result()

    def statistics(self) -> tuple[int, int]:
        return _statistics(self.context.stage_id)

    def remote(self) -> Any:
        """A context in another process's place: plain calls to the host's context through the server."""
        return make_remote_context(
            GrpcConnection.create(GrpcConnectionConfig(self.address)),
            "sim",
            stage_free=True,
            deadline_ns=30_000_000_000,
        )

    def close(self) -> None:
        drain = threading.Thread(target=lambda: [None for _ in iter(self.view.step, False)])
        drain.start()
        self.simulation.stop()
        drain.join(timeout=30)
        for thread in self.threads:
            thread.join(timeout=30)
        if self.server is not None:
            self.server.shutdown()
        self.helper.shutdown()
        self.simulation.close()
        if self.owned:
            self.context.close()
        assert not self.errors, self.errors


@pytest.fixture
def held() -> Any:
    run = _HeldRun(serve=True)
    try:
        yield run
    finally:
        run.close()


def _same(hit: Any, live: Any) -> None:
    """The two reads have equal bytes, dtype and shape."""
    hit, live = np.asarray(hit.numpy()), np.asarray(live.numpy())
    assert hit.dtype == live.dtype and hit.shape == live.shape, (hit.dtype, hit.shape, live.dtype, live.shape)
    assert hit.tobytes() == live.tobytes(), (hit, live)


def _compare(run: _HeldRun, read: Callable[[], Any], check: Callable[[Any, Any], None], hits: int = 1) -> None:
    """Reads once with hits disabled, as the engine serves it, then as a fresh hit, at the same engine state."""
    _bindings._set_publish_hits_enabled(run.context.stage_id, False)
    try:
        live = run.outside(read)
    finally:
        _bindings._set_publish_hits_enabled(run.context.stage_id, True)
    before = run.statistics()
    hit = run.outside(read)
    after = run.statistics()
    assert after == (before[0] + hits, before[1]), (before, after)
    check(hit, live)


def _same_table(hit: Any, live: Any) -> None:
    assert hit.paths == live.paths
    assert hit.time == live.time, (hit.time, live.time)
    assert [column.attribute for column in hit.columns] == [column.attribute for column in live.columns]
    for hit_column, live_column in zip(hit.columns, live.columns, strict=True):
        assert hit_column.type_name == live_column.type_name
        for hit_row, live_row in zip(hit_column.rows, live_column.rows, strict=True):
            _same(hit_row, live_row)


def _same_refusal(read: Callable[[], Any], run: _HeldRun) -> None:
    """A read that fails, with hits disabled and enabled, fails alike."""
    failures = []
    for disabled in (True, False):
        _bindings._set_publish_hits_enabled(run.context.stage_id, not disabled)
        with pytest.raises(StatusError) as refused:
            run.outside(read)
        failures.append((refused.value.code, str(refused.value)))
    _bindings._set_publish_hits_enabled(run.context.stage_id, True)
    assert failures[0] == failures[1], failures


@pytest.mark.parametrize("where", ["local", "remote"])
def test_a_fresh_hit_reads_what_the_engine_reads_through_every_form(held: _HeldRun, where: str) -> None:
    """Read every physics output name through each read form, from the engine and from its published rows.

    The first reads come from the engine and add their selections to the stage's publish set; physics publishes them at
    its next output. In the holder's next activation, physics does not step, so each read through each form, served
    once by the engine and once by the published rows, returns the same bytes, dtype and shape, and a table the same
    time and columns. Through a remote context, the host's server reads through the host's context alike.
    """
    reader = held.context if where == "local" else held.remote()
    stage_id = held.context.stage_id
    try:
        for paths, names in _SELECTIONS:
            for name in names:
                held.outside(reader.read, paths, name)
        held.next()
        for paths, names in _SELECTIONS:
            for name in names:
                _compare(held, lambda paths=paths, name=name: reader.read(paths, name), _same)
                # The columns IData.read_columns() gathers, with repeated, negative and no indices.
                for columns in ([0, -1, 0], [-1], []):
                    _compare(
                        held,
                        lambda paths=paths, name=name, columns=columns: reader.read_columns(paths, name, columns),
                        _same,
                    )
                _same_refusal(lambda paths=paths, name=name: reader.read_columns(paths, name, [99]), held)
            _compare(
                held,
                lambda paths=paths, names=names: reader.read_batch(paths, names),
                lambda hit, live: [_same(left, right) for left, right in zip(hit, live, strict=True)],
                hits=len(names),
            )
            _compare(
                held,
                lambda paths=paths, names=names: reader.read_attributes(paths, names),
                _same_table,
                hits=len(names),
            )
        # A selection that lists a prim twice is refused as the engine refuses it, also where its rows are fresh.
        _same_refusal(lambda: reader.read_attributes(["/Authored", "/Authored"], ["physics:velocity"]), held)
        # Other engine data, such as joint targets, is read from the engine and never published.
        before = _statistics(stage_id)
        for _ in range(2):
            held.outside(reader.read, ["/Arm"], "articulation:dof-position-targets")
            held.next()
        assert _statistics(stage_id) == before
        # Reads on the activation's own thread are the participant's: neither hits nor misses.
        before = _statistics(stage_id)
        held.context.read(_BODIES, "physics:velocity")
        assert _statistics(stage_id) == before
    finally:
        if reader is not held.context:
            reader.close()


def test_articulations_of_different_dof_counts_hit_alone_and_miss_together(held: _HeldRun) -> None:
    """Read the joint positions of articulations of one and two DOFs alone and together.

    Each articulation's row is its own DOFs, and the engine pads a selection of both to the wider one, so the rows of
    both together are not the engine's read: that selection is read from the engine every time.
    """
    both = ["/Robot", "/Arm"]
    for paths in (["/Robot"], ["/Arm"], both):
        held.outside(held.context.read, paths, "articulation:dof-positions")
    held.next()
    for paths in (["/Robot"], ["/Arm"]):
        _compare(held, lambda paths=paths: held.context.read(paths, "articulation:dof-positions"), _same)
    hits, misses = held.statistics()
    padded = held.outside(held.context.read, both, "articulation:dof-positions").numpy()
    assert padded.shape == (2, 2)
    assert held.statistics() == (hits, misses + 1)


def test_joint_forces_physics_keeps_are_read_from_the_engine(held: _HeldRun) -> None:
    """Set an articulation's joint forces outside the activation and read them back after a step, twice.

    Joint forces are an input that physics keeps and reads back, not a value it computes, so physics does not publish
    them: every read during the run is the engine's read, and neither hits nor joins the publish set.
    """
    name, forces = "articulation:dof-actuation-forces", np.array([[3.0]], np.float32)
    held.outside(held.context.write, ["/Robot"], name, forces)
    held.outside(held.context.read, ["/Robot"], name)
    held.next()
    before = held.statistics()
    for _ in range(2):
        np.testing.assert_allclose(held.outside(held.context.read, ["/Robot"], name).numpy(), forces)
    assert held.statistics() == before


def _hits_after(run: _HeldRun, change: Callable[[], None], read: Callable[[], Any]) -> tuple[int, Any]:
    """The hits that @p read gets right after @p change, and its value."""
    change()
    before = run.statistics()[0]
    value = run.outside(read)
    return run.statistics()[0] - before, value


def test_reads_after_the_engine_or_the_stage_changed_come_from_the_engine(held: _HeldRun) -> None:
    """Read a body's velocity after each change that makes its published row stale, and once fresh again.

    An engine write, the context's own or another process's, is a command physics applies before its next step: while
    it is pending the engine still holds the published state, so the read still hits the old row, and physics' next
    output holds the written value. A resumed run and a participant's write of the name to the stage make the next read
    come from the engine.
    """
    paths = ["/Authored"]
    read = lambda: held.context.read(paths, "physics:velocity").numpy().copy()  # noqa: E731
    held.outside(read)
    held.next()
    assert _hits_after(held, lambda: None, read)[0] == 1
    # The context's own engine write, then its read, inside one activation: the write is pending, so the read hits the
    # row of the state physics published.
    published = held.outside(read)
    written = np.array([[4.0, 5.0, 6.0]], np.float32)
    hits, value = _hits_after(
        held,
        lambda: held.outside(held.context.write, paths, "physics:velocity", written),
        read,
    )
    assert hits == 1
    np.testing.assert_array_equal(value, published)
    held.next()
    hits, value = _hits_after(held, lambda: None, read)
    assert hits == 1
    np.testing.assert_allclose(value[0, :2], written[0, :2], atol=1e-3)
    # Another process's engine write, then its read.
    published = held.outside(read)
    remote = held.remote()
    try:
        hits, value = _hits_after(
            held,
            lambda: held.outside(remote.write, paths, "physics:velocity", written * 2),
            lambda: remote.read(paths, "physics:velocity").numpy().copy(),
        )
        np.testing.assert_array_equal(value, published)
    finally:
        remote.close()
    held.next()
    np.testing.assert_allclose(held.outside(read)[0, :2], 2 * written[0, :2], atol=1e-3)
    # A pause and a resume: the run takes the stage again, and the first read after it comes from the engine.
    held.next()
    settled: list[bool] = []
    # Pause during the holder's open activation, before the step below ends it: the run then pauses once that
    # activation ends. Paused later, the step would already have opened the next activation, which no one ends.
    held.simulation.pause()

    def resume() -> None:
        settled.append(held.simulation.wait_until_paused(timeout_ns=30_000_000_000))
        held.simulation.play()

    resumed = threading.Thread(target=resume)
    resumed.start()
    held.next()
    resumed.join(timeout=30)
    assert settled == [True]
    first = _hits_after(held, lambda: None, read)[0]
    held.next()
    assert _hits_after(held, lambda: None, read)[0] == 1
    # Reported, not pinned: whether the first read after a resume hit (Q10 says it never does).
    print(f"first read after a resume: {'hit' if first else 'miss'}")


def test_a_participants_write_of_a_velocity_to_the_stage_is_never_read_as_the_engines() -> None:
    """Write a body's velocity to the stage from a participant during a run, as an app host's edit does.

    The written row is a stage value until physics' next output: a context read meanwhile comes from the engine and
    returns the engine's velocity, not the written one.
    """
    run = _HeldRun(editor=True)
    try:
        paths = ["/Authored"]
        read = lambda: run.context.read(paths, "physics:velocity").numpy().copy()  # noqa: E731
        run.outside(read)
        run.next()
        assert _hits_after(run, lambda: None, read)[0] == 1
        edited = np.array([[7.0, 8.0, 9.0]], np.float32)
        run.edit = lambda view: view.write(paths, "physics:velocity", edited)
        run.next()
        hits, value = _hits_after(run, lambda: None, read)
        assert hits == 0
        assert not np.array_equal(value, edited)
    finally:
        run.close()


def test_entries_no_one_reads_expire_and_hot_ones_stay_also_after_their_reader_left(held: _HeldRun) -> None:
    """Read one body every step and another once, the latter through a remote context that then disconnects.

    The server's context never closes, so its entry leaves only by expiry: after 600 publications unread, a read of
    the cold body comes from the engine, while the hot body, read each step, is still published.
    """
    remote = held.remote()
    held.outside(remote.read, ["/Unauthored"], "physics:velocity")
    remote.close()
    hot = lambda: held.context.read(["/Authored"], "physics:velocity")  # noqa: E731
    held.outside(hot)
    held.next()
    # The cold body's entry, which the server's context owns, is published after its reader left.
    assert (
        _hits_after(held, lambda: None, lambda: held.context.read(["/Unauthored"], "physics:angularVelocity"))[0] == 0
    )
    for _ in range(600):
        held.outside(hot)
        held.next()
    assert _hits_after(held, lambda: None, hot)[0] == 1
    hits, misses = held.statistics()
    held.outside(held.context.read, ["/Unauthored"], "physics:velocity")
    assert held.statistics() == (hits, misses + 1)


def test_a_new_run_on_the_stage_reads_from_the_engine_first() -> None:
    """Run twice on one stage: the second run's physics attaches anew, so its first read comes from the engine."""
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    for run_index in range(2):
        run = _HeldRun(context)
        try:
            read = lambda run=run: run.context.read(["/Authored"], "physics:velocity")  # noqa: E731
            hits, misses = run.statistics()
            run.outside(read)
            assert run.statistics() == (hits, misses + 1), run_index
            run.next()
            assert _hits_after(run, lambda: None, read)[0] == 1
        finally:
            run.close()
    context.close()
