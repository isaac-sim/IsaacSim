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

"""Read PhysX engine data through a local context from several threads at once, also while physics steps."""

from __future__ import annotations

import itertools
import threading
import time

import isaacsim.physics_engines.physx as physx
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.context.local import LocalContext
from isaacsim.context.remote import make_remote_context
from isaacsim.physics.manager import PhysicsConfig, make_physics
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import SimulationState, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig

_BODIES = 16
_THREADS = 4
_READS = 300


def _scene() -> str:
    lines = [
        "#usda 1.0",
        '(\n    metersPerUnit = 1\n    upAxis = "Z"\n)',
        'def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])',
        "{",
        "    bool physxScene:enableGPUDynamics = false",
        '    token physxScene:broadphaseType = "MBP"',
        "}",
    ]
    for index in range(_BODIES):
        lines += [
            f'def Cube "Body{index}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"])',
            "{",
            "    double size = 0.5",
            f"    double3 xformOp:translate = ({index * 2}, 0, 2)",
            '    uniform token[] xformOpOrder = ["xformOp:translate"]',
            "}",
        ]
    return "\n".join(lines)


def _read_velocities_from_several_threads() -> None:
    """Read velocities of changing selections from several threads while nothing runs; every read must succeed."""
    paths = [f"/Body{index}" for index in range(_BODIES)]
    context = LocalContext()
    context.create_from_string(_scene())
    context.finalize()
    failures: list[BaseException] = []
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("physics", make_physics(), position=1)
            simulation.step_to(100_000_000)
            start = threading.Barrier(_THREADS)

            def read(seed: int) -> None:
                start.wait()
                try:
                    for index in range(_READS):
                        # Selections change from read to read, so the threads also create views at the same time.
                        count = 1 + (index * 7 + seed) % _BODIES
                        first = (index * 3 + seed * 5) % _BODIES
                        selection = [paths[(first + offset) % _BODIES] for offset in range(count)]
                        if seed == 0 and index % 4 == 0:
                            # One thread also writes, so setters race the other threads' reads too.
                            context.write(selection, "physics:velocity", np.zeros((count, 3), np.float32))
                        assert context.read(selection, "physics:velocity").shape == (count, 3)
                except BaseException as error:  # noqa: BLE001 - reported by the main thread
                    failures.append(error)

            threads = [threading.Thread(target=read, args=(seed,)) for seed in range(_THREADS)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            simulation.stop()
    finally:
        context.close()
    assert not failures, failures[:3]


def test_reads_from_several_threads_take_the_engine_one_at_a_time() -> None:
    """Check that concurrent engine reads through a local context neither crash PhysX nor fail."""
    isaacsim_test.run_in_subprocess(__file__, "_read_velocities_from_several_threads", timeout=240)


_BODY_COUNT = 8
_PATHS = [f"/Body{index}" for index in range(_BODY_COUNT)]
_READERS = ("host 0", "host 1", "remote")
# Simulated time physics must advance while every reader keeps reading.
_ADVANCE_NS = 2_000_000_000


def _falling_gpu_scene() -> str:
    """Identical bodies, side by side without colliders, that fall from one height on PhysX GPU dynamics.

    Returns:
        The scene as USDA text.
    """
    lines = [
        "#usda 1.0",
        '(\n    metersPerUnit = 1\n    upAxis = "Z"\n)',
        'def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])',
        "{",
        "    vector3f physics:gravityDirection = (0, 0, -1)",
        "    float physics:gravityMagnitude = 9.81",
        "    bool physxScene:enableGPUDynamics = true",
        '    token physxScene:broadphaseType = "GPU"',
        "}",
    ]
    for index in range(_BODY_COUNT):
        lines += [
            f'def Cube "Body{index}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])',
            "{",
            "    double size = 0.5",
            "    float physics:mass = 1",
            f"    double3 xformOp:translate = ({index * 2}, 0, 100)",
            '    uniform token[] xformOpOrder = ["xformOp:translate"]',
            "}",
        ]
    return "\n".join(lines)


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


def _read_gpu_bodies_while_physics_steps() -> None:
    """Read falling bodies from two host threads and over gRPC while GPU physics runs; every read sees one step.

    PhysX keeps its tensors on CUDA device 0. A read outside a participant during a run gets a CPU copy of them, taken
    while it has the engine, on the host threads and on the server's RPC threads that read for the client.
    """
    physx.set_suppress_readback(True)
    physx.set_tensor_device_ordinal(0)
    context = LocalContext()
    context.create_from_string(_falling_gpu_scene())
    context.finalize()
    stop = threading.Event()
    failures: list[BaseException] = []
    samples: dict[str, list[float]] = {name: [] for name in _READERS}
    devices: set[str] = set()
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            # Transform publication needs PhysX's CPU output, which the DirectGPU mode does not give.
            config = PhysicsConfig()
            config.publish_transforms = False
            simulation.attach_participant("physics", make_physics(config), position=1)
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
        context.close()
    assert not failures, failures[:3]
    assert devices == {"cpu"}, devices
    _check_samples(samples)


def test_reads_from_host_threads_and_over_grpc_see_one_step_of_gpu_physics() -> None:
    """Check that host-thread and RPC reads of GPU dynamics succeed, each at one step, while physics keeps stepping."""
    if wp.get_cuda_device_count() == 0:
        pytest.skip("PhysX GPU dynamics needs a CUDA device")
    isaacsim_test.run_in_subprocess(__file__, "_read_gpu_bodies_while_physics_steps", timeout=300)
