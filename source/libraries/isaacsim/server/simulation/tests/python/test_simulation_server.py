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

"""Serve a simulation over the World State protocol from Python."""

from __future__ import annotations

import gc
import importlib.util
import subprocess
import sys
import threading
import time
import weakref
from collections.abc import Iterator
from typing import Any

import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import IExecutionEndpoint
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.server.simulation.bindings._bindings import _InProcessReads
from isaacsim.simulation import PythonParticipant, RationalRate, Simulation, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig
from isaacsim_test import find_mapped_grpc_libraries

_STAGES: list[UsdContext] = []


def new_stage() -> UsdContext:
    """Create a new in-memory OVStage stage, closed after the test.

    Returns:
        The stage.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    _STAGES.append(stage)
    return stage


def new_host(stage: UsdContext | None = None) -> tuple[Simulation, LocalContext]:
    """Create a simulation and the host's context over its stage, or over a new in-memory OVStage stage.

    Args:
        stage: The OVStage stage, or None for a new one.

    Returns:
        The simulation, in the PAUSED state, and the context.
    """
    stage = stage or new_stage()
    return new_simulation(stage), make_local_context(stage.stage_id, Backend.OVSTAGE)


def new_simulation(stage: UsdContext | None = None) -> Simulation:
    """Create a simulation over a stage, or a new in-memory OVStage stage.

    Args:
        stage: The OVStage stage, or None for a new one.

    Returns:
        The simulation, in the PAUSED state.
    """
    simulation = make_simulation((stage or new_stage()).stage_id)
    simulation.create()
    return simulation


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


def new_listener() -> GrpcListener:
    """Create a gRPC listener on a free loopback port.

    Returns:
        The listener, not yet bound.
    """
    return GrpcListener.create(GrpcListenerConfig())


@pytest.mark.parametrize("package", ["isaacsim.context.remote", "isaacsim.transport.grpc"])
def test_server_package_does_not_import_the_client_or_the_transport(package: str) -> None:
    """Verify importing the server package loads neither the remote client package nor the gRPC transport.

    Args:
        package: The package the server must not import.
    """
    # The package is installed here, so the check below would catch the server importing it.
    assert importlib.util.find_spec(package) is not None
    code = f"import sys, isaacsim.server.simulation; sys.exit(int({package!r} in sys.modules))"
    assert subprocess.run([sys.executable, "-c", code], check=False).returncode == 0


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads the process's memory map")
def test_importing_the_server_package_maps_no_grpc_library() -> None:
    """Verify importing the server package maps no gRPC library and no library of the gRPC transport."""
    assert find_mapped_grpc_libraries("isaacsim.server.simulation") == []


def test_settings_are_checked() -> None:
    """Verify server settings keep their defaults and invalid settings raise."""
    listener = new_listener()
    config = SimulationServerConfig("sim", [listener])
    assert config.listeners == (listener,) and config.listeners[0] is listener
    # The listeners are a tuple, so they change only by assigning new ones.
    with pytest.raises(AttributeError):
        config.listeners.append(new_listener())  # type: ignore[attr-defined]
    other = new_listener()
    config.listeners = [listener, other]
    assert config.listeners == (listener, other)
    config.listeners = (listener,)
    assert (config.access_token, config.accept_control, config.maximum_wait_ns) == ("", False, 5_000_000_000)
    # Durations are kept in whole milliseconds, rounded up, so a positive one stays positive.
    config.maximum_wait_ns = 1_500_000
    assert config.maximum_wait_ns == 2_000_000
    with pytest.raises(TypeError):
        SimulationServerConfig("sim", [listener], bind_participant=5)  # type: ignore[arg-type]
    # A server needs a list of listeners.
    with pytest.raises(TypeError):
        SimulationServerConfig("sim")  # type: ignore[call-arg]
    with pytest.raises(TypeError):
        SimulationServerConfig("sim", None)  # type: ignore[arg-type]
    for not_listeners in ("127.0.0.1:0", listener, ["127.0.0.1:0"]):
        with pytest.raises(TypeError):
            SimulationServerConfig("sim", not_listeners)  # type: ignore[arg-type]
    simulation, context = new_host()
    for config in (
        SimulationServerConfig("", [listener]),
        SimulationServerConfig("sim", [listener], access_token="short"),
        SimulationServerConfig("sim", []),
        SimulationServerConfig("sim", [listener, listener]),
        SimulationServerConfig("sim", [listener, None]),  # type: ignore[list-item]
    ):
        with pytest.raises(StatusError) as raised:
            SimulationServer.start(simulation, context, config)
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
    # A server serves its simulation through the host's context only.
    with pytest.raises(TypeError):
        SimulationServer.start(simulation, SimulationServerConfig("sim", [listener]))  # type: ignore[call-arg]
    # A refused server leaves its listener unbound.
    assert listener.port == 0
    simulation.close()


def test_a_server_listens_on_its_listener_and_shuts_down_on_exit() -> None:
    """Verify a server binds its listener, which reports the port, and leaving its context shuts it down."""
    simulation, context = new_host()
    listener = new_listener()
    assert listener.port == 0
    with SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener])) as server:
        assert listener.port > 0
        # A listener serves one server. A server that lists it second starts the first listener, then shuts it down.
        other = new_listener()
        with pytest.raises(StatusError) as raised:
            SimulationServer.start(simulation, context, SimulationServerConfig("sim", [other, listener]))
        assert raised.value.code == StatusCode.PRECONDITION_FAILED
        # The refused server shut down the listener it started first, so that one cannot serve again.
        with pytest.raises(StatusError) as raised:
            SimulationServer.start(simulation, context, SimulationServerConfig("sim", [other]))
        assert raised.value.code == StatusCode.PRECONDITION_FAILED
    # Shutting down again has no effect.
    server.shutdown()
    simulation.close()


def test_shutting_down_releases_the_binder() -> None:
    """Verify a binder that holds its server's owner is released at shutdown, so the owner can be collected."""

    class Host:
        """Owner of a server whose binder is one of its methods."""

        def __init__(self, simulation: Simulation, context: LocalContext) -> None:
            self.server = SimulationServer.start(
                simulation, context, SimulationServerConfig("sim", [new_listener()], bind_participant=self._bind)
            )

        def _bind(self, participant_id: str) -> IExecutionEndpoint | None:
            return None

    simulation, context = new_host()
    host = Host(simulation, context)
    owner = weakref.ref(host)
    host.server.shutdown()
    del host
    gc.collect()
    assert owner() is None
    simulation.close()


def test_a_server_takes_the_context_of_its_simulation_only() -> None:
    """Verify a server takes a context over its simulation's stage, and refuses one over another before listening."""
    stage = new_stage()
    simulation = new_simulation(stage)
    listener = new_listener()
    # The other context serves the run of a simulation over its own stage.
    other_stage = new_stage()
    other_simulation = new_simulation(other_stage)
    other = make_local_context(other_stage.stage_id, Backend.OVSTAGE)
    with pytest.raises(StatusError) as raised:
        SimulationServer.start(simulation, other, SimulationServerConfig("sim", [listener]))
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    other_simulation.close()
    # The refused server never started the listener, which a listener does once, so it can serve this one.
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    with SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener])):
        assert listener.port > 0
    simulation.close()


def test_in_process_reads_serve_the_run_and_stop_with_the_server() -> None:
    """Verify the in-process listener reads the served run, converts its times, and refuses once shut down."""
    stage = new_stage()
    stage.define_prim("/Body", "Xform")
    simulation, context = new_host(stage)
    listener = _InProcessReads.create()

    def deadline() -> int:
        return time.time_ns() + 10_000_000_000

    def publish(data: Any) -> Iterator[None]:
        while True:
            data.write("/Body", "seed", [5.0])
            yield

    simulation.attach_participant("writer", PythonParticipant(publish, rate=RationalRate(100)), position=1)
    with SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener])):
        # Before the first start the run has no progress, and no mapping to convert times with.
        with pytest.raises(StatusError) as raised:
            listener.read_simulation_time("sim", deadline())
        assert raised.value.code == StatusCode.OUT_OF_RANGE and "call_code" not in raised.value.details
        simulation.step_to(20_000_000)
        now = listener.read_simulation_time("sim", deadline())
        assert now == simulation.current_time == 20_000_000
        # A path that names no single prim is left out, as a prim that does not exist.
        sets, left_out = listener.read("sim", ["seed"], ["/Body", "/bad path"], [], now, None, deadline())
        assert left_out is None
        assert [(time_ns, paths) for time_ns, paths, _ in sets] == [(now, ["/Body"])]
        ((attribute, kind, type_name, rows),) = sets[0][2]
        assert (attribute, kind, type_name) == ("seed", "packed_double", None)
        assert rows.numpy().ravel().tolist() == [5.0]
        assert listener.arms("sim", ["/Body", "/bad path"], ["seed"], deadline()) == {
            ("/Body", "seed"): "packed_double"
        }
        # A failure the server reports keeps its call code.
        with pytest.raises(StatusError) as raised:
            listener.read_simulation_time("other", deadline())
        assert raised.value.details["call_code"] == "NOT_FOUND"
    with pytest.raises(StatusError) as raised:
        listener.read_simulation_time("sim", deadline())
    assert raised.value.code == StatusCode.STOPPED and "call_code" not in raised.value.details
    simulation.close()


def test_in_process_simulation_time_waits_for_step_zero() -> None:
    """Verify the in-process listener reports no simulation time until time step 0 is sealed, then reads it."""
    stage = new_stage()
    stage.define_prim("/Body", "Xform")
    simulation, context = new_host(stage)
    listener = _InProcessReads.create()
    inside = threading.Event()
    release = threading.Event()

    def deadline() -> int:
        return time.time_ns() + 10_000_000_000

    def publish(data: Any) -> Iterator[None]:
        inside.set()
        release.wait(30)
        while True:
            data.write("/Body", "seed", [5.0])
            yield

    simulation.attach_participant("writer", PythonParticipant(publish, rate=RationalRate(100)), position=1)
    with SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener])):
        stepping = threading.Thread(target=simulation.step_to, args=(1,))
        stepping.start()
        try:
            # The run started, and its only participant is inside time step 0.
            assert inside.wait(10)
            with pytest.raises(StatusError) as raised:
                listener.read_simulation_time("sim", deadline())
            assert raised.value.code == StatusCode.OUT_OF_RANGE and "call_code" not in raised.value.details
        finally:
            release.set()
            stepping.join(30)
        assert not stepping.is_alive()
        # Time step 0 is sealed: its time reads, and so does its state.
        assert listener.read_simulation_time("sim", deadline()) == simulation.current_time
        sets, _ = listener.read("sim", ["seed"], ["/Body"], [], 0, None, deadline())
        assert [paths for _, paths, _ in sets] == [["/Body"]]
    simulation.close()
