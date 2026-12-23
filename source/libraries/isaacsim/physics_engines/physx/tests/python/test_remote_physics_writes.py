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

"""Articulation writes to a host whose physics runs in another process, which take no effect on that physics."""

from __future__ import annotations

import queue
import subprocess
import sys
import threading
from time import monotonic
from typing import Any

import numpy as np
import pytest
from isaacsim.context.local import make_local_context
from isaacsim.context.remote import StatusCode, StatusError, make_remote_context
from isaacsim.context.usd import Backend
from isaacsim.physics.manager import make_physics
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "physicsScene" (prepend apiSchemas = ["PhysxSceneAPI"])
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
    bool physxScene:enableGPUDynamics = false
    token physxScene:broadphaseType = "MBP"
}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
{
    def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
    }
    def Cube "link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {
        double size = 0.2
        float physics:mass = 1
        double3 xformOp:translate = (0.5, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
    def PhysicsFixedJoint "root"
    {
        rel physics:body1 = </Robot/base>
    }
    def PhysicsRevoluteJoint "joint" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {
        rel physics:body0 = </Robot/base>
        rel physics:body1 = </Robot/link>
        uniform token physics:axis = "Z"
        point3f physics:localPos0 = (0.25, 0, 0)
        point3f physics:localPos1 = (-0.25, 0, 0)
        float drive:angular:physics:stiffness = 50
        float drive:angular:physics:damping = 5
    }
}
"""

# The host's process: it loads no engine, serves the physics participant to this process, and steps on command.
_HOST = """
import sys
import threading
from isaacsim.context.local import make_local_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, make_simulation
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

context = make_local_context()
context.create_from_string(open(sys.argv[1]).read())
context.finalize()
with make_simulation(context.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("physics", position=1, initialization=True)
    listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
    config = SimulationServerConfig("sim", [listener], bind_participant=simulation.endpoint_binder(RationalRate(60)))
    with SimulationServer.start(simulation, context, config):
        print("port", listener.port, flush=True)
        for command in sys.stdin:
            if command.strip() == "stop":
                break
            simulation.step(int(command))
            print("time", simulation.current_time, flush=True)
        simulation.stop()
        # Serve until the joined process saw the run end, which it says, or until it closes stdin; at most 60 s.
        acknowledged = threading.Thread(target=sys.stdin.readline, daemon=True)
        acknowledged.start()
        acknowledged.join(timeout=60)
context.close()
if acknowledged.is_alive():
    sys.exit("The joined process did not report the end of the run within 60 s")
"""

_STEPS_NS = 20 * (1_000_000_000 // 60)
_REPLY_TIMEOUT_S = 120.0


def test_articulation_writes_to_a_host_without_an_engine_leave_remote_physics_unchanged(
    tmp_path: Any,
) -> None:
    """Write a joint's position target through a host whose physics joined from this process: accepted, no effect.

    The host's context has no engine, so it takes the target as stage input of the joints' drive attributes, before
    the first start and while paused, as for host code, and refuses one at a time. Physics in this process parsed the
    joints when it started, and the stage input does not reach its engine, so the joint keeps its target and stays
    where it is, as this process's own engine reads them. Remote physics with engine writes is a follow-up.

    Args:
        tmp_path: Directory for the scene the host's process opens.
    """
    scene = tmp_path / "arm.usda"
    scene.write_text(_SCENE)
    host = subprocess.Popen(
        [sys.executable, "-c", _HOST, str(scene)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
    )
    assert host.stdin is not None and host.stdout is not None
    lines: queue.Queue[str | None] = queue.Queue()

    def pump() -> None:
        for line in host.stdout:
            lines.put(line)
        lines.put(None)

    threading.Thread(target=pump, daemon=True).start()

    def reply(name: str) -> int:
        # The host's output also holds its libraries' log lines. A host that stalls fails the test with queue.Empty
        # instead of hanging it.
        deadline = monotonic() + _REPLY_TIMEOUT_S
        while (line := lines.get(timeout=max(0.0, deadline - monotonic()))) is not None:
            if line.startswith(f"{name} "):
                return int(line.split()[1])
        raise RuntimeError(f"The host's process ended without a {name}")

    def step(nanoseconds: int) -> int:
        host.stdin.write(f"{nanoseconds}\n")
        host.stdin.flush()
        return reply("time")

    try:
        address = f"127.0.0.1:{reply('port')}"
        worker = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), "sim")
        worker.create_from_string(_SCENE)
        worker.finalize()
        worker.simulation.create()
        worker.simulation.attach_participant("physics", make_physics(), position=1)
        engine = make_local_context(worker.stage_id, Backend.OVSTAGE)
        client = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), "sim", stage_free=True)
        try:
            target = np.array([[0.5]], np.float32)
            # Before the first start, the server queues the target as the run's input.
            client.write("/Robot", "articulation:dof-position-targets", target)
            step(_STEPS_NS)
            # While paused, whole and masked, and at the next input time.
            client.write("/Robot", "articulation:dof-position-targets", target)
            step(_STEPS_NS)
            client.write(
                "/Robot",
                "articulation:dof-position-targets:masked",
                np.array([[[0.5, 1]]], np.float32),
            )
            step(_STEPS_NS)
            # A write at a time is refused: the client has no participant identity.
            with pytest.raises(StatusError) as timed:
                client.write("/Robot", "articulation:dof-position-targets", target, time=1)
            assert timed.value.code == StatusCode.INVALID_ARGUMENT
            step(_STEPS_NS)
            np.testing.assert_allclose(
                engine.read("/Robot", "articulation:dof-position-targets").numpy(),
                [[0.0]],
            )
            np.testing.assert_allclose(
                engine.read("/Robot", "articulation:dof-positions").numpy(),
                [[0.0]],
                atol=1e-3,
            )
            # This process's own write reaches its engine, which the reads above would show.
            engine.write("/Robot", "articulation:dof-position-targets", target)
            step(_STEPS_NS)
            np.testing.assert_allclose(
                engine.read("/Robot", "articulation:dof-position-targets").numpy(),
                target,
            )
            assert engine.read("/Robot", "articulation:dof-positions").numpy()[0, 0] > 0.1
        except BaseException:
            failed = True
            raise
        else:
            failed = False
        finally:
            client.close()
            try:
                if failed:
                    # A host that failed or stalled in a step does not read "stop": end its process, which ends the run
                    # this process joined. Its clients close first, and nothing waits on the ended run, so the failure
                    # above is the one reported.
                    host.kill()
                    host.wait(timeout=60)
                else:
                    if host.poll() is None:
                        host.stdin.write("stop\n")
                        host.stdin.flush()
                    # The host serves until told that this process saw its run end: it would otherwise shut its
                    # server down first, and the wait would fail with the lost connection.
                    worker.simulation.wait()
                    if host.poll() is None:
                        host.stdin.write("ended\n")
                        host.stdin.flush()
            finally:
                # Detach this process's engine also after a failure, so later tests can attach one.
                try:
                    engine.close()
                finally:
                    worker.close()
        assert host.wait(timeout=60) == 0
    finally:
        host.stdin.close()
        if host.poll() is None:
            host.kill()
            host.wait()
