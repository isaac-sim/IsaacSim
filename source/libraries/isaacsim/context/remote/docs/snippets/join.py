# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Host a simulation and serve it; run again with the host's address, join it and run PhysX."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import subprocess
import sys
import threading

import isaacsim.physics_engines.physx  # noqa: F401
from isaacsim.context import usd
from isaacsim.physics.manager import make_physics

usda_text = """#usda 1.0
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
def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

if len(sys.argv) > 1:
    # The joining process.
    address = sys.argv[1]
    physics = make_physics()
    # isort: off
    # [start-join]
    from isaacsim.context.remote import make_remote_context
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig

    context = make_remote_context(GrpcConnection.create(GrpcConnectionConfig(address)), "sim")
    context.create_from_string(usda_text)
    context.finalize()
    simulation = context.simulation
    simulation.create()
    simulation.attach_participant("physics", physics, position=1)
    simulation.wait()
    context.close()
    # [end-join]
    # isort: on
    sys.exit(0)

stage = usd.make_usd_context(usd.Backend.OVSTAGE)
stage.create_from_string(usda_text)

# isort: off
# [start-host]
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend
from isaacsim.simulation import RationalRate, make_simulation
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.transport.grpc import GrpcListener, GrpcListenerConfig

host = make_simulation(stage.stage_id)
host.create()
host.attach_participant("physics", position=1, initialization=True)
# The host's context over the stage serves the tables a joined context reads.
context = make_local_context(stage.stage_id, Backend.OVSTAGE)
listener = GrpcListener.create(GrpcListenerConfig("127.0.0.1:0"))
config = SimulationServerConfig(
    "sim",
    [listener],
    bind_participant=host.endpoint_binder(RationalRate(60)),
)
server = SimulationServer.start(host, context, config)
# [end-host]
# isort: on

joining = subprocess.Popen([sys.executable, __file__, f"127.0.0.1:{listener.port}"])


def watch() -> None:
    """Fail the run instead of stalling it when the joining process exits early."""
    if joining.wait() != 0:
        host.fail("The joining process failed")


watcher = threading.Thread(target=watch)
watcher.start()
try:
    host.step(500_000_000)
    height = context.read("/Cube", "omni:fabric:worldMatrix").numpy().reshape(16)[14]
finally:
    host.stop()
    watcher.join(timeout=120)
    if watcher.is_alive():
        joining.kill()
        watcher.join()
server.shutdown()
# The binder lambda refers back to these globals through C++, a cycle the GC cannot break.
del config, server
host.close()
context.close()
stage.close()

assert joining.returncode == 0, f"The joining process exited with {joining.returncode}"
assert 0.5 < height < 1.9, f"Expected PhysX in the joining process to drop the cube, got height {height}"
