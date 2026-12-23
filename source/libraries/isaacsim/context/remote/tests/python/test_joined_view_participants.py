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

"""Run a PythonParticipant in a process that joins a remote run, over the host's participant route.

Each test runs its host and joined process in a child process with a deadline, so a wait that never ends fails the test
instead of blocking the suite.
"""

from __future__ import annotations

import os
import subprocess
import sys
import threading
from collections.abc import Generator, Iterator
from contextlib import contextmanager
from typing import Any

import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import SimulationState
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import RemoteContext, make_remote_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import PythonParticipant, RationalRate, Simulation, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

_RATE = RationalRate(100)
_TICK_NS = 10_000_000
_SCENE = SIMULATION_STAGE_HEADER + """
def Camera "Camera"
{
    double3 xformOp:translate = (0, 0, 5)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
def Xform "Typed"
{
    custom matrix4d m = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
    custom double3 v = (0, 0, 0)
    custom float3 f = (0, 0, 0)
    custom quatf q = (1, 0, 0, 0)
    custom double d = 0
    custom int i = 0
    custom bool b = 0
    custom uint64 u = 0
    custom token t = ""
    custom float3[] a = [(0, 0, 0)]
}
def Xform "Other"
{
    custom float3[] a = [(0, 0, 0)]
}
"""


def _camera(time_ns: int) -> np.ndarray:
    """An untyped (1, 16) float64 camera matrix whose x translation is the time in seconds, as viewer control writes."""
    matrix = np.eye(4)
    matrix[3, 0] = time_ns / 1e9
    matrix[3, 2] = 5.0
    return matrix.reshape(1, 16)


@contextmanager
def _hosted(slots: list[str]) -> Iterator[tuple[Simulation, LocalContext, str, list[tuple[int, float]]]]:
    """A host over the scene that serves the named slots at 100 Hz, and a reader at position 9 of the camera.

    Yields:
        The host's simulation, its context, the server's address, and the reader's (time, camera x) per activation.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    seen: list[tuple[int, float]] = []
    holder: dict[str, PythonParticipant] = {}

    def read(view: Any) -> Generator[None, None, None]:
        while True:
            camera = np.asarray(view.read("/Camera", "omni:xform").numpy()).reshape(-1)
            seen.append((holder["reader"].activation.time, float(camera[12])))
            yield None

    holder["reader"] = PythonParticipant(read, rate=_RATE)
    simulation = make_simulation(context.stage_id, startup_timeout_ns=120_000_000_000)
    try:
        simulation.create()
        for position, slot in enumerate(slots, start=1):
            simulation.attach_participant(slot, position=position)
        simulation.attach_participant("reader", holder["reader"], position=9)
        listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
        server = SimulationServer.start(
            simulation,
            context,
            SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(_RATE)),
        )
        try:
            yield simulation, context, f"127.0.0.1:{listener.port}", seen
        finally:
            simulation.stop()
            server.shutdown()
    finally:
        simulation.close()
        context.close()


def _join(address: str, *, stage: str) -> RemoteContext:
    """A joining process's context: stage-free, over an authored stage, or over a finalized one."""
    connection = GrpcConnection.create(GrpcConnectionConfig(address))
    if stage == "free":
        return make_remote_context(connection, "sim", stage_free=True, poll_interval_ns=50_000_000)
    context = make_remote_context(connection, "sim", poll_interval_ns=50_000_000)
    context.create_from_string(_SCENE)
    if stage == "finalized":
        context.finalize()
    return context


class _CameraTask:
    """The generator of an unchanged PythonParticipant that writes the camera each activation."""

    def __init__(self) -> None:
        self.participant = PythonParticipant(self.run, rate=_RATE)
        self.first_read: float | None = None
        self.local = threading.local()
        self.locals_seen: list[int] = []
        self.view: Any = None

    def run(self, view: Any) -> Generator[None, None, None]:
        self.view = view
        while True:
            # Thread-local state set in one activation persists into the next, as on the host.
            self.local.count = getattr(self.local, "count", 0) + 1
            self.locals_seen.append(self.local.count)
            if self.first_read is None:
                self.first_read = float(np.asarray(view.read("/Camera", "omni:xform").numpy()).reshape(-1)[12])
            view.write("/Camera", "omni:xform", _camera(self.participant.activation.time))
            yield None


def _in_child(function: str, *args: str) -> None:
    """Run a function of this module in a child process, which must end successfully within 120 s.

    Args:
        function: Name of the module function to run.
        *args: Its arguments, as text.
    """
    # The child imports what this process imports, from the same paths.
    env = {**os.environ, "PYTHONPATH": os.pathsep.join(path for path in sys.path if path)}
    child = subprocess.run(
        [sys.executable, __file__, function, *args], capture_output=True, text=True, timeout=120, check=False, env=env
    )
    assert child.returncode == 0, child.stdout[-4000:] + child.stderr[-4000:]


@pytest.mark.parametrize("stage", ["free", "authored", "finalized"])
def test_a_python_participant_of_a_joined_process_writes_its_activations_output(stage: str) -> None:
    """Verify a joined PythonParticipant's camera writes reach a later host position in the same step."""
    _in_child("_writes_its_activations_output", stage)


def _writes_its_activations_output(stage: str) -> None:
    """Run a joined PythonParticipant that writes the camera each activation, and check what the host read.

    Args:
        stage: How the joining process holds its stage: free, authored or finalized.
    """
    task = _CameraTask()
    with _hosted(["camera"]) as (simulation, host, address, seen):
        joined_context = _join(address, stage=stage)
        joined = joined_context.simulation
        joined.create()
        joined.attach_participant("camera", task.participant, position=1)
        simulation.step(10 * _TICK_NS)
        simulation.stop()
        joined.wait()
        assert joined.state == SimulationState.COMPLETED
        joined.close()
        joined_context.close()
    # The reader saw the value written for each activation's time at that same time.
    assert len(seen) >= 10
    assert all(x == pytest.approx(t / 1e9) for t, x in seen)
    # Reads see the activation's input: the authored camera before the first write.
    assert task.first_read == 0.0
    assert task.locals_seen == list(range(1, len(task.locals_seen) + 1))
    # Once closed, a view the generator kept no longer reaches the run.
    with pytest.raises(StatusError) as raised:
        task.view.write("/Camera", "omni:xform", _camera(0))
    assert raised.value.code == StatusCode.UNAVAILABLE


# Values as Python code writes them, for each stored type, in the element type the host also requires. A host view
# also refuses Python text for a string attribute, so only the token kind carries text.
_VALUES = {
    "m": np.arange(16, dtype=np.float64).reshape(1, 16),
    "v": [[1.0, 2.0, 3.0]],
    "f": np.array([[1.5, 2.5, 3.5]], np.float32),
    "q": np.array([[0.0, 1.0, 0.0, 0.0]], np.float32),
    "d": [2.5],
    "i": np.array([7], np.int32),
    "b": [True],
    "u": np.array([9], np.uint64),
    "t": ["token"],
}


def test_a_joined_python_participant_writes_each_kind_of_value_as_host_code_does() -> None:
    """Verify matrices, vectors, quaternions, scalars, strings and arrays written in a joined process are stored."""
    _in_child("_writes_each_kind_of_value")


def _writes_each_kind_of_value() -> None:
    """Run a joined PythonParticipant that writes each kind of value once, and check what the host stored."""
    stored: dict[str, Any] = {}

    def write(view: Any) -> Generator[None, None, None]:
        for name, value in _VALUES.items():
            view.write("/Typed", name, value)
        # Arrays of different lengths on two prims, in separate writes, each prim's tuples flattened.
        view.write("/Typed", "a", np.array([[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]], np.float32))
        view.write("/Other", "a", np.array([[7.0, 8.0, 9.0]], np.float32))
        while True:
            yield None

    participant = PythonParticipant(write, rate=_RATE)
    with _hosted(["writer"]) as (simulation, host, address, _):
        joined_context = _join(address, stage="free")
        joined = joined_context.simulation
        joined.create()
        joined.attach_participant("writer", participant, position=1)
        simulation.step(2 * _TICK_NS)
        for name in [*_VALUES, "a"]:
            stored[name] = host.read_typed(["/Typed"], name) if name == "t" else host.read("/Typed", name)
        stored["other a"] = host.read("/Other", "a")
        simulation.stop()
        joined.wait()
        assert joined.state == SimulationState.COMPLETED
        joined.close()
        joined_context.close()

    def flat(values: Any) -> list[Any]:
        return np.asarray(values.numpy()).ravel().tolist()

    assert flat(stored["m"]) == list(range(16))
    assert flat(stored["v"]) == [1.0, 2.0, 3.0]
    assert flat(stored["f"]) == [1.5, 2.5, 3.5]
    assert flat(stored["q"]) == [0.0, 1.0, 0.0, 0.0]
    assert flat(stored["d"]) == [2.5]
    assert flat(stored["i"]) == [7]
    assert flat(stored["b"]) == [True]
    assert flat(stored["u"]) == [9]
    assert list(stored["t"].values) == ["token"]
    assert flat(stored["a"]) == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    assert flat(stored["other a"]) == [7.0, 8.0, 9.0]


if __name__ == "__main__":
    globals()[sys.argv[1]](*sys.argv[2:])
