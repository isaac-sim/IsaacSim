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

"""Read Newton engine data from host threads and over gRPC while physics steps freely."""

from __future__ import annotations

import itertools
import threading
import time
from contextlib import closing

import isaacsim_test
import numpy as np
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import NewtonConfig, register, unregister
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import SimulationState, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

_BODY_COUNT = 8
_PATHS = [f"/Body{index}" for index in range(_BODY_COUNT)]
_READERS = ("host 0", "host 1", "remote")
# Identical bodies, side by side without colliders, that fall from one height.
_SCENE = (
    SIMULATION_STAGE_HEADER
    + 'def PhysicsScene "Scene" {}\n'
    + "".join(f"""def Cube "Body{index}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{{
    double size = 0.5
    float physics:mass = 1
    double3 xformOp:translate = ({index * 2}, 0, 100)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}}
""" for index in range(_BODY_COUNT))
)
# Newton compiles its kernels when it first steps, which takes minutes on a cold cache.
_TIMEOUT_NS = 420_000_000_000
# Simulated time physics must advance while every reader keeps reading.
_ADVANCE_NS = 1_000_000_000


def _read_back_to_back(
    name: str,
    data: object,
    stop: threading.Event,
    samples: dict[str, list[float]],
    devices: set[str],
    failures: list[BaseException],
) -> None:
    """Read the bodies' velocities, then their velocities in both forms in one batch, by turns, until stopped.

    The bodies fall alike, so every row of one result must hold the same values: rows taken from different engine
    states differ. A batch is one engine state, so its packed velocities must equal its linear velocities. Each
    sample is the vertical velocity read.

    Args:
        name: The reader's name, which keys its samples.
        data: The host's context or the client's.
        stop: Ends the reads.
        samples: Receives the reader's samples.
        devices: Receives the device of each velocity result.
        failures: Receives the reader's failure.
    """
    try:
        batch = False
        while not stop.is_set():
            if batch:
                velocities, packed = data.read_batch(_PATHS, ["physics:velocity", "rigid-body:velocities"])
                twist = np.asarray(packed.numpy())
                assert twist.shape == (_BODY_COUNT, 6), twist.shape
                assert (twist == twist[0]).all(), twist
            else:
                velocities, twist = data.read(_PATHS, "physics:velocity"), None
            devices.add(str(velocities.device))
            velocity = np.asarray(velocities.numpy())
            assert velocity.shape == (_BODY_COUNT, 3), velocity.shape
            assert (velocity == velocity[0]).all(), velocity
            if twist is not None:
                assert (twist[:, :3] == velocity).all(), (twist, velocity)
            samples[name].append(float(velocity[0, 2]))
            batch = not batch
    except BaseException as error:  # noqa: BLE001 - reported by the test thread
        failures.append(error)


def _check_samples(samples: dict[str, list[float]]) -> None:
    """Check that every reader saw the bodies fall: its vertical velocities never increase, and they decrease.

    Args:
        samples: Each reader's vertical velocities, in reading order.
    """
    for name, velocities in samples.items():
        assert all(np.isfinite(velocities)), name
        assert all(later <= earlier for earlier, later in itertools.pairwise(velocities)), name
        assert velocities[-1] < velocities[0], (name, velocities[0], velocities[-1])


def _wait_for_progress(simulation: object, samples: dict[str, list[float]], failures: list[BaseException]) -> None:
    """Wait until physics advanced ``_ADVANCE_NS`` while every reader read on, within a bounded time.

    Args:
        simulation: The running simulation.
        samples: The samples each reader took so far.
        failures: Failures of the readers, which end the wait.
    """
    deadline = time.monotonic() + 120.0
    while time.monotonic() < deadline and not failures and not all(len(taken) >= 5 for taken in samples.values()):
        time.sleep(0.01)
    assert not failures, failures[:3]
    assert simulation.state == SimulationState.RUNNING
    start = simulation.current_time
    before = {name: len(taken) for name, taken in samples.items()}
    while time.monotonic() < deadline and not failures:
        if simulation.current_time - start >= _ADVANCE_NS and all(
            len(taken) > before[name] for name, taken in samples.items()
        ):
            return
        time.sleep(0.01)
    assert not failures, failures[:3]
    raise AssertionError(
        f"physics advanced {simulation.current_time - start} ns while the readers made "
        f"{ {name: len(taken) - before[name] for name, taken in samples.items()} } reads"
    )


def _read_while_newton_steps(configured: bool) -> None:
    """Read falling bodies from two host threads and over gRPC while Newton runs on the CPU; every read sees one step.

    The server's RPC threads read the host's context for the client.

    Args:
        configured: Whether physics runs a configured Newton execution, or the Newton simulation registered under its
            default name.
    """
    context = LocalContext()
    context.create_from_string(_SCENE)
    context.finalize()
    config = PhysicsConfig()
    config.engine = "newton"
    config.hierarchy_computation_model = "cpu"
    registered = None
    if configured:
        config.engine_config = NewtonConfig(device="cpu", use_cuda_graph=False)
    else:
        registered = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    stop = threading.Event()
    failures: list[BaseException] = []
    samples: dict[str, list[float]] = {name: [] for name in _READERS}
    devices: set[str] = set()
    try:
        with closing(make_physics(config)) as physics:
            # Data calls use the one engine selected for the process.
            assert PhysicsManager.get_instance().switch_physics_engine("newton")
            with make_simulation(
                context.stage_id, startup_timeout_ns=_TIMEOUT_NS, activation_timeout_ns=_TIMEOUT_NS
            ) as simulation:
                simulation.create()
                simulation.attach_participant("physics", physics, position=1)
                listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
                server = SimulationServer.start(simulation, context, SimulationServerConfig("sim", [listener]))
                client = None
                started: list[threading.Thread] = []
                try:
                    # A first step attaches physics, so every read below is of the running engine.
                    simulation.step_to(20_000_000)
                    connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                    client = make_remote_context(connection, "sim", stage_free=True)
                    simulation.play()
                    for name in _READERS:
                        data = client if name == "remote" else context
                        thread = threading.Thread(
                            target=_read_back_to_back, args=(name, data, stop, samples, devices, failures)
                        )
                        thread.start()
                        started.append(thread)
                    _wait_for_progress(simulation, samples, failures)
                finally:
                    stop.set()
                    for thread in started:
                        thread.join(timeout=60)
                    simulation.stop()
                    if client is not None:
                        client.close()
                    server.shutdown()
                assert not any(thread.is_alive() for thread in started), "a reader did not finish its last read"
    finally:
        if registered is not None:
            unregister(registered)
        context.close()
    assert not failures, failures[:3]
    assert devices == {"cpu"}, devices
    _check_samples(samples)


def _read_while_registered_newton_steps() -> None:
    _read_while_newton_steps(configured=False)


def _read_while_configured_newton_steps() -> None:
    _read_while_newton_steps(configured=True)


def test_reads_from_host_threads_and_over_grpc_see_one_step_of_registered_newton() -> None:
    """Check that host-thread and RPC reads of registered Newton succeed, each at one step, while physics steps."""
    isaacsim_test.run_in_subprocess(__file__, "_read_while_registered_newton_steps", timeout=600)


def test_reads_from_host_threads_and_over_grpc_see_one_step_of_configured_newton() -> None:
    """Check that host-thread and RPC reads of configured Newton succeed, each at one step, while physics steps."""
    isaacsim_test.run_in_subprocess(__file__, "_read_while_configured_newton_steps", timeout=600)
