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

"""Join a simulation that another process hosts through a remote context, from Python."""

from __future__ import annotations

import gc
import threading
import time
from collections.abc import Generator, Iterator

import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import SimulationState
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.remote import make_remote_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import PythonParticipant, RationalRate, Simulation, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig

_STAGES: list[UsdContext] = []
# Each simulation a test created, with the host's context over its stage, which its server serves through.
_HOSTS: list[tuple[Simulation, LocalContext]] = []


def host_context(simulation: Simulation) -> LocalContext:
    """Get the host's context over a simulation's stage.

    Args:
        simulation: A simulation that new_simulation() created.

    Returns:
        The context new_simulation() created with it.
    """
    return next(context for hosted, context in _HOSTS if hosted is simulation)


def new_simulation() -> Simulation:
    """Create a simulation over a new in-memory OVStage stage with a /Body prim.

    Returns:
        The simulation, in the PAUSED state.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Body", "Xform")
    _STAGES.append(stage)
    simulation = make_simulation(stage.stage_id)
    simulation.create()
    _HOSTS.append((simulation, make_local_context(stage.stage_id, Backend.OVSTAGE)))
    return simulation


def connect(address: str) -> GrpcConnection:
    """Create a gRPC connection to an address; nothing is sent before the first call.

    Args:
        address: Address of the host's server, as ``host:port``.

    Returns:
        The connection.
    """
    return GrpcConnection.create(GrpcConnectionConfig(address))


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the contexts and stages created by a test after its simulations are released."""
    yield
    contexts = [context for _, context in _HOSTS]
    _HOSTS.clear()
    gc.collect()
    for context in contexts:
        context.close()
    while _STAGES:
        _STAGES.pop().close()


def test_joined_view_steps_over_the_hosts_run() -> None:
    """Verify a view of a joined simulation steps as the host's participant and owner data is the host's."""
    host = new_simulation()
    host.attach_participant("producer", position=1)
    rate = RationalRate(100)
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(
        host,
        host_context(host),
        SimulationServerConfig(
            "sim",
            [listener],
            bind_participant=host.endpoint_binder(rate),
        ),
    )
    # A process of views only needs no stage.
    context = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim", poll_interval_ns=50_000_000)
    joined = context.simulation
    joined.create()
    joined.attach_participant("producer", position=1)
    view = joined.bind_view(SimulationViewContext("producer", rate=rate))
    times: list[int] = []

    def produce() -> None:
        while view.step():
            times.append(view.current_time)
            view.write("/Body", "position", [float(len(times))])

    worker = threading.Thread(target=produce)
    worker.start()
    try:
        host.step(20_000_000)
        # The view's writes reached the host's data.
        assert host_context(host).read("/Body", "position").numpy().ravel().tolist() == [3.0]
        # A host whose server does not accept control refuses run control.
        with pytest.raises(StatusError) as raised:
            joined.play()
        assert raised.value.code == StatusCode.NOT_SUPPORTED
    finally:
        host.stop()
        worker.join()
    joined.wait()
    joined.close()
    server.shutdown()
    host.close()
    assert times == [0, 10_000_000, 20_000_000]


def test_joining_checks_its_settings_and_can_borrow_a_stage() -> None:
    """Verify invalid settings raise, and a borrowed OVStage stage starts the simulation phase."""
    with pytest.raises(StatusError) as raised:
        make_remote_context(connect("127.0.0.1:1"), "sim", poll_interval_ns=0)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as raised:
        make_remote_context(connect("127.0.0.1:1"), "sim", 987654, Backend.OVSTAGE)
    assert raised.value.code == StatusCode.NOT_FOUND
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    _STAGES.append(stage)
    context = make_remote_context(connect("127.0.0.1:1"), "sim", stage.stage_id, Backend.OVSTAGE)
    assert context.is_simulating
    assert context.stage_id == stage.stage_id
    assert isinstance(context.simulation, Simulation)
    context.close()


def test_joining_checks_the_inputs_it_keeps_in_sync() -> None:
    """Verify a context takes inputs to keep in sync, and rejects invalid paths and attribute names."""
    context = make_remote_context(connect("127.0.0.1:1"), "sim", sync=[(["/World/Light"], "inputs:intensity")])
    assert not context.is_simulating
    invalid = (
        (["/World/Light"], ""),
        (["/World/Light"], "_hidden"),
        (["/World/Light"], "usd-hidden"),
        (["/World/Light"], "a*"),
        (["World/Light"], "visibility"),
        ([], "visibility"),
    )
    for paths, attribute in invalid:
        with pytest.raises(StatusError) as raised:
            make_remote_context(connect("127.0.0.1:1"), "sim", sync=[(paths, attribute)])
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
    valid = (["/World/Light"], "inputs:intensity")
    several = [valid, (["/A", "/B"], "visibility"), (["/C"], "omni:xform")]
    assert not make_remote_context(connect("127.0.0.1:1"), "sim", sync=several).is_simulating
    with pytest.raises(StatusError) as raised:
        make_remote_context(connect("127.0.0.1:1"), "sim", sync=[valid, (["/A"], "")])
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    _STAGES.append(stage)
    with pytest.raises(StatusError) as raised:
        make_remote_context(connect("127.0.0.1:1"), "sim", stage.stage_id, Backend.OVSTAGE, sync=[(["/A"], "")])
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as raised:
        make_remote_context(connect("127.0.0.1:1"), "sim", stage.stage_id, Backend.OVSTAGE, sync=[valid, (["/A"], "")])
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    several_borrowed = make_remote_context(connect("127.0.0.1:1"), "sim", stage.stage_id, Backend.OVSTAGE, sync=several)
    assert several_borrowed.is_simulating
    several_borrowed.close()
    borrowing = make_remote_context(
        connect("127.0.0.1:1"), "sim", stage.stage_id, Backend.OVSTAGE, sync=[(["/A"], "visibility")]
    )
    assert borrowing.is_simulating
    borrowing.close()


def test_a_joined_simulation_controls_a_host_that_accepts_control() -> None:
    """Verify a process without participants plays, pauses, steps and stops the host's run."""
    host = new_simulation()
    host.attach_participant("producer", position=1)
    producer = host.bind_view(SimulationViewContext("producer", rate=RationalRate(100)))
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(
        host, host_context(host), SimulationServerConfig("sim", [listener], accept_control=True)
    )

    def produce() -> None:
        while producer.step():
            pass

    thread = threading.Thread(target=produce)
    thread.start()
    try:
        controller = make_remote_context(
            connect(f"127.0.0.1:{listener.port}"), "sim", poll_interval_ns=50_000_000
        ).simulation
        controller.create()
        controller.step(30_000_000)
        assert host.current_time == 30_000_000
        controller.step_to(50_000_000)
        assert host.current_time == 50_000_000

        controller.play()
        assert controller.state == SimulationState.RUNNING
        controller.pause()
        deadline = time.monotonic() + 10.0
        while controller.state != SimulationState.PAUSED and time.monotonic() < deadline:
            time.sleep(0.001)
        assert controller.state == SimulationState.PAUSED
        held = host.current_time
        assert controller.run_until(held + 40_000_000) == held + 40_000_000
        while controller.state != SimulationState.PAUSED and time.monotonic() < deadline:
            time.sleep(0.001)
        assert host.current_time == held + 40_000_000

        controller.stop()
        controller.wait()
        assert host.state == SimulationState.COMPLETED
    finally:
        host.stop()
        thread.join()
        server.shutdown()


def test_a_host_refuses_control_unless_it_accepts_it() -> None:
    """Verify run control from another process fails with NOT_SUPPORTED unless the host's server accepts it."""
    host = new_simulation()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, host_context(host), SimulationServerConfig("sim", [listener]))
    try:
        controller = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim").simulation
        controller.create()
        with pytest.raises(StatusError) as error:
            controller.play()
        assert error.value.code == StatusCode.NOT_SUPPORTED
        assert host.state == SimulationState.PAUSED
    finally:
        server.shutdown()


def test_a_joined_simulation_keeps_membership_changes_on_the_host() -> None:
    """Verify a joined simulation cannot remove participants and rejects the host's reserved positions."""
    host = new_simulation()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, host_context(host), SimulationServerConfig("sim", [listener]))
    try:
        joined = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim").simulation
        joined.create()
        joined.attach_participant("highest", position=2**32 - 3)
        with pytest.raises(StatusError) as error:
            joined.attach_participant("reserved", position=2**32 - 2)
        assert error.value.code == StatusCode.INVALID_ARGUMENT
        with pytest.raises(StatusError) as error:
            joined.remove_participant("highest")
        assert error.value.code == StatusCode.NOT_SUPPORTED
        joined.close()
    finally:
        server.shutdown()


def _idle(_data: object) -> Generator[None, None, None]:
    """Step without reading or writing anything.

    Args:
        _data: The participant's data, unused.

    Yields:
        Nothing, once per activation.
    """
    while True:
        yield


@pytest.mark.parametrize("ending", ["close", "stop", "fail"])
def test_a_joined_simulation_reads_0_once_the_host_closes(ending: str) -> None:
    """Verify that a joined simulation's current time reads 0 once the host closed its run, after an earlier read.

    The host's server refuses ``ReadSimulationTime`` once the run retired, also after an earlier read found a time, and
    the joined simulation reports 0 for a time it cannot read.

    Args:
        ending: How the host ends its run before ``close()``: ``close`` alone, ``stop`` or ``fail``.
    """
    host = new_simulation()
    host.attach_participant("idle", PythonParticipant(_idle, rate=RationalRate(100)), position=1)
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, host_context(host), SimulationServerConfig("sim", [listener]))
    try:
        joined = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim").simulation
        joined.create()
        host.step_to(20_000_000)
        assert joined.current_time == 20_000_000
        # The host accepts no control, so a process without participants cannot see its run state.
        assert joined.state == SimulationState.UNSPECIFIED
        host.step_to(50_000_000)
        if ending == "stop":
            host.stop()
            assert host.state == SimulationState.COMPLETED
        elif ending == "fail":
            host.fail("the run failed")
            assert host.state == SimulationState.FAILED
        host.close()
        assert joined.current_time == 0
        joined.close()
    finally:
        server.shutdown()
