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

"""Serve a simulation's participants to remote endpoints from Python."""

from __future__ import annotations

import gc
import threading
import time
from collections.abc import Callable, Iterator

import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.interfaces import IExecutionEndpoint
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.remote import RemoteExecutionEndpoint, RemoteExecutionEndpointConfig
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, Simulation, SimulationView, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import read_stored_column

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


def host_command(simulation: Simulation) -> int:
    """Read /Controller's command as the host's context has it at the simulation's current time.

    Args:
        simulation: A simulation that new_simulation() created.

    Returns:
        The command.
    """
    return int(host_context(simulation).read("/Controller", "command", time=simulation.current_time).numpy().ravel()[0])


def new_simulation() -> Simulation:
    """Create a simulation over a new in-memory OVStage stage with /Sensor and /Controller prims.

    Returns:
        The simulation, in the PAUSED state.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Sensor", "Xform")
    stage.define_prim("/Controller", "Xform")
    _STAGES.append(stage)
    simulation = make_simulation(stage.stage_id)
    simulation.create()
    _HOSTS.append((simulation, make_local_context(stage.stage_id, Backend.OVSTAGE)))
    return simulation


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


def serve(simulation: Simulation, bind: Callable[[str], IExecutionEndpoint | None]) -> tuple[SimulationServer, str]:
    """Serve a simulation's participants with a binder.

    Args:
        simulation: Simulation to serve.
        bind: Binder of the participants.

    Returns:
        The server and its address.
    """
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(
        simulation, host_context(simulation), SimulationServerConfig("sim", [listener], bind_participant=bind)
    )
    return server, f"127.0.0.1:{listener.port}"


def connect(address: str) -> GrpcConnection:
    """Create a gRPC connection to an address; nothing is sent before the first call.

    Args:
        address: Address of the server, as ``host:port``.

    Returns:
        The connection.
    """
    return GrpcConnection.create(GrpcConnectionConfig(address))


def remote_endpoint(address: str, participant_id: str, *, deadline_ns: int = 10_000_000_000) -> RemoteExecutionEndpoint:
    """Connect a remote endpoint of a served participant.

    Args:
        address: Address of the server.
        participant_id: Identity of the participant.
        deadline_ns: Deadline of the endpoint's calls.

    Returns:
        The endpoint.
    """
    return RemoteExecutionEndpoint.connect(
        RemoteExecutionEndpointConfig(
            connect(address), "sim", participant_id, deadline_ns=deadline_ns, poll_interval_ns=50_000_000
        )
    )


def remote_view(address: str, participant_id: str, *, deadline_ns: int = 10_000_000_000) -> SimulationView:
    """Make a view over a remote endpoint of a served participant.

    Args:
        address: Address of the server.
        participant_id: Identity of the participant.
        deadline_ns: Deadline of the endpoint's calls.

    Returns:
        The view.
    """
    return SimulationView.create(remote_endpoint(address, participant_id, deadline_ns=deadline_ns))


def run_controller(remote: bool) -> list[tuple[int, int]]:
    """Run a 60 Hz producer and a 30 Hz controller, in-process or remote, for 100 ms.

    Args:
        remote: Whether the controller steps through a remote endpoint.

    Returns:
        The controller's activation times and commands.
    """
    simulation = new_simulation()
    simulation.attach_participant("producer", position=1)
    simulation.attach_participant("controller", position=2)
    controller_context = SimulationViewContext("controller", rate=RationalRate(30))
    server, address = serve(simulation, lambda participant_id: simulation.bind_endpoint(controller_context))
    with server:
        producer = simulation.bind_view(SimulationViewContext("producer", rate=RationalRate(60)))
        controller = remote_view(address, "controller") if remote else simulation.bind_view(controller_context)
        commands: list[tuple[int, int]] = []
        errors: list[Exception] = []

        def produce() -> None:
            count = 0
            while producer.step():
                count += 1
                producer.write("/Sensor", "observation", [count])

        def control() -> None:
            try:
                while controller.step():
                    command = int(controller.read("/Sensor", "observation").numpy()[0]) * 10
                    controller.write("/Controller", "command", [command])
                    commands.append((controller.current_time, command))
            except Exception as error:
                errors.append(error)
                simulation.fail(str(error))

        threads = [threading.Thread(target=produce), threading.Thread(target=control)]
        for thread in threads:
            thread.start()
        try:
            simulation.step(100_000_000)
        finally:
            simulation.stop()
            for thread in threads:
                thread.join()
        assert not errors
        assert host_command(simulation) == commands[-1][1]
    simulation.close()
    return commands


def test_remote_participant_steps_as_in_process() -> None:
    """Verify a Python remote participant produces the in-process participant's commands."""
    local = run_controller(remote=False)
    remote = run_controller(remote=True)
    assert local == [(0, 10), (33_333_333, 30), (66_666_667, 50), (100_000_000, 70)]
    assert remote == local


def test_remote_participant_publishes_body_velocities() -> None:
    """Read back the velocity components a rigid body publishes during its remote activation."""
    import numpy as np
    from isaacsim.client.prims.physics import RigidBody

    simulation = new_simulation()
    binding = SimulationViewContext("body", rate=RationalRate(100))
    simulation.attach_participant("body", position=1)
    server, address = serve(simulation, lambda participant_id: simulation.bind_endpoint(binding))
    with simulation, server:
        view = remote_view(address, "body")
        velocity = np.array([[1, 2, 3]], dtype=np.float32)
        errors = []

        def publish() -> None:
            try:
                while view.step():
                    RigidBody(view, "/Sensor").set_velocities(velocity, -velocity)
            except Exception as error:
                errors.append(error)
                simulation.fail(str(error))

        worker = threading.Thread(target=publish)
        worker.start()
        try:
            simulation.step(5_000_000)
            # The run stores the velocities the participant wrote, the angular one in degrees; read through the context,
            # a velocity is the engine's.
            context = host_context(simulation)
            linear = read_stored_column(context.stage_pointer, "/Sensor", "physics:velocity")
            angular = read_stored_column(context.stage_pointer, "/Sensor", "physics:angularVelocity")
            assert linear is not None and angular is not None
            np.testing.assert_allclose(linear[0], velocity.ravel())
            np.testing.assert_allclose(angular[0], -np.degrees(velocity.ravel()), rtol=1e-6)
        finally:
            simulation.stop()
            worker.join()
        assert not errors


def test_binder_failures_reach_the_participant() -> None:
    """Verify a binder's StatusError code, a None result, and a wrong type reach the remote participant."""
    simulation = new_simulation()

    class CodedError(Exception):
        """An exception with a ``code`` attribute that is not a StatusError."""

        code = 5

    def bind(participant_id: str) -> IExecutionEndpoint | None:
        if participant_id == "missing":
            raise StatusError("no such participant", StatusCode.NOT_FOUND)
        if participant_id == "wrong":
            return "not an endpoint"  # type: ignore[return-value]
        if participant_id == "coded":
            raise CodedError("not a status")
        return None

    server, address = serve(simulation, bind)
    with server:
        for participant_id, code in (
            ("missing", StatusCode.NOT_FOUND),
            ("unserved", StatusCode.NOT_FOUND),
            ("wrong", StatusCode.INVALID_ARGUMENT),
            ("coded", StatusCode.INTERNAL_ERROR),
        ):
            with pytest.raises(StatusError) as raised:
                remote_view(address, participant_id).step()
            assert raised.value.code == code, participant_id
    simulation.close()


def test_a_remote_participant_reports_its_failure() -> None:
    """Verify a remote participant's reported failure fails the host's run with its message."""
    simulation = new_simulation()
    simulation.attach_participant("sensor", position=1)
    server, address = serve(
        simulation,
        simulation.endpoint_binder(RationalRate(30)),
    )
    with server:
        endpoint = RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connect(address), "sim", "sensor"))
        endpoint.participant_failed("sensor disconnected")
        with pytest.raises(StatusError) as raised:
            simulation.step(1_000_000)
        assert "sensor disconnected" in str(raised.value)
        endpoint.close()
    simulation.close()


def test_settings_are_checked() -> None:
    """Verify invalid endpoint settings raise INVALID_ARGUMENT, and a connection is required."""
    connection = connect("127.0.0.1:1")
    with pytest.raises(StatusError) as raised:
        RemoteExecutionEndpoint.connect(RemoteExecutionEndpointConfig(connection, "", "controller"))
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as raised:
        SimulationView.create(None)  # type: ignore[arg-type]
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    # Only a connection handle passes, so an address alone is refused.
    for not_a_connection in (None, "127.0.0.1:1"):
        with pytest.raises(TypeError):
            RemoteExecutionEndpointConfig(not_a_connection, "sim", "controller")  # type: ignore[arg-type]
    config = RemoteExecutionEndpointConfig(connection, "sim", "controller")
    config.participant_id = "sensor"
    assert config.connection is connection
    assert (config.simulation_id, config.participant_id) == ("sim", "sensor")
    assert (config.deadline_ns, config.poll_interval_ns) == (10_000_000_000, 1_000_000_000)
    config.deadline_ns = 2_500_000_000
    assert config.deadline_ns == 2_500_000_000
    # Durations are kept in whole milliseconds, rounded up, so a positive one stays positive.
    config.deadline_ns = 1_500_000
    assert config.deadline_ns == 2_000_000
    config.poll_interval_ns = 500_000
    assert config.poll_interval_ns == 1_000_000
    RemoteExecutionEndpoint.connect(config).close()


def test_an_unreachable_host_fails_the_step() -> None:
    """Verify a remote participant whose host cannot be reached fails within its deadline."""
    with pytest.raises(StatusError) as raised:
        remote_view("127.0.0.1:1", "controller", deadline_ns=500_000_000).step()
    assert raised.value.code in (StatusCode.UNAVAILABLE, StatusCode.TIMEOUT)


def test_two_remote_participants_step_together() -> None:
    """Verify a remote producer and a remote reactive controller of it step one run."""
    simulation = new_simulation()
    simulation.attach_participant("producer", position=1)
    simulation.attach_participant("controller", position=2, reactive=True, trigger_producers=["producer"])
    contexts = {
        "producer": SimulationViewContext("producer", rate=RationalRate(60)),
        "controller": SimulationViewContext("controller"),
    }
    server, address = serve(simulation, lambda participant_id: simulation.bind_endpoint(contexts[participant_id]))
    with server:
        producer = remote_view(address, "producer")
        controller = remote_view(address, "controller")
        counts = {"producer": 0, "controller": 0}

        def produce() -> None:
            while producer.step():
                counts["producer"] += 1
                producer.write("/Sensor", "observation", [counts["producer"]])

        def control() -> None:
            while controller.step():
                counts["controller"] += 1
                controller.write("/Controller", "command", [int(controller.read("/Sensor", "observation").numpy()[0])])

        threads = [threading.Thread(target=produce), threading.Thread(target=control)]
        for thread in threads:
            thread.start()
        try:
            simulation.step(50_000_000)
        finally:
            simulation.stop()
            for thread in threads:
                thread.join()
        assert counts["producer"] == counts["controller"] == 4
        assert host_command(simulation) == 4
    simulation.close()


def test_remote_participants_step_together_through_different_listeners() -> None:
    """Verify participants that reach one server through different listeners step one run, each bound once."""
    simulation = new_simulation()
    simulation.attach_participant("producer", position=1)
    simulation.attach_participant("controller", position=2, reactive=True, trigger_producers=["producer"])
    contexts = {
        "producer": SimulationViewContext("producer", rate=RationalRate(60)),
        "controller": SimulationViewContext("controller"),
    }
    binds: list[str] = []

    def bind(participant_id: str) -> IExecutionEndpoint:
        binds.append(participant_id)
        return simulation.bind_endpoint(contexts[participant_id])

    listeners = [GrpcListener.create(GrpcListenerConfig()) for _ in range(2)]
    with SimulationServer.start(
        simulation, host_context(simulation), SimulationServerConfig("sim", listeners, bind_participant=bind)
    ):
        first, second = (f"127.0.0.1:{listener.port}" for listener in listeners)
        assert first != second
        producer = remote_view(first, "producer")
        controller = remote_view(second, "controller")
        counts = {"producer": 0, "controller": 0}

        def produce() -> None:
            while producer.step():
                counts["producer"] += 1
                producer.write("/Sensor", "observation", [counts["producer"]])

        def control() -> None:
            while controller.step():
                counts["controller"] += 1
                controller.write("/Controller", "command", [int(controller.read("/Sensor", "observation").numpy()[0])])

        threads = [threading.Thread(target=produce), threading.Thread(target=control)]
        for thread in threads:
            thread.start()
        try:
            simulation.step(50_000_000)
        finally:
            simulation.stop()
            for thread in threads:
                thread.join()
        assert counts["producer"] == counts["controller"] == 4
        assert host_command(simulation) == 4
        # A bound participant's requests through the other listener reach the same endpoint, which reports the
        # stopped run, without a second bind; a second bind would fail with ALREADY_EXISTS.
        assert not remote_view(first, "controller").step()
        assert sorted(binds) == ["controller", "producer"]
    simulation.close()


@pytest.mark.parametrize("stop", ["shutdown", "collect"])
def test_stopping_the_server_during_a_bind_returns(stop: str) -> None:
    """Verify shutting the server down, or collecting it, while a binder runs neither deadlocks nor hangs."""
    simulation = new_simulation()
    entered = threading.Event()

    def bind(participant_id: str) -> IExecutionEndpoint | None:
        entered.set()
        time.sleep(0.5)
        # Use Python after the sleep, so the binder needs the GIL while the server stops.
        return [None][0]

    server, address = serve(simulation, bind)
    failures: list[StatusCode] = []

    def step() -> None:
        try:
            remote_view(address, "late", deadline_ns=5_000_000_000).step()
        except StatusError as error:
            failures.append(error.code)

    client = threading.Thread(target=step)
    client.start()
    assert entered.wait(5)
    started = time.monotonic()
    if stop == "shutdown":
        server.shutdown()
    else:
        del server
        gc.collect()
    assert time.monotonic() - started < 5
    client.join(10)
    assert not client.is_alive()
    assert len(failures) == 1
    simulation.close()


def test_closing_an_endpoint_ends_its_use() -> None:
    """Verify a closed remote endpoint, and a closed local one, refuse later calls."""
    simulation = new_simulation()
    simulation.attach_participant("controller", position=1)
    endpoint = remote_endpoint("127.0.0.1:1", "controller")
    endpoint.close()
    started = time.monotonic()
    with pytest.raises(StatusError) as raised:
        SimulationView.create(endpoint).step()
    # A closed endpoint refuses at once, where an open one would retry the unreachable address until its deadline.
    assert raised.value.code == StatusCode.UNAVAILABLE
    assert "closed" in str(raised.value)
    assert time.monotonic() - started < 1
    local = simulation.bind_endpoint(SimulationViewContext("controller", rate=RationalRate(30)))
    local.close()
    with pytest.raises(StatusError) as raised:
        local.participant_failed("too late")
    assert raised.value.code == StatusCode.UNAVAILABLE
    simulation.close()
