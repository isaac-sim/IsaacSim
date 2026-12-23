# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Push a rigid body from a controller participant placed before the physics participant."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from isaacsim.context.local import make_local_context

USDA = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)

def PhysicsScene "PhysicsScene"
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 0
}

def Cube "Cube" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
)
{
    float physics:mass = 1
    double size = 1
    double3 xformOp:translate = (0, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

stage = make_local_context()
stage.create_from_string(USDA)
stage.finalize()
stage_id = stage.stage_id

# [start-participant]
import threading

import isaacsim.physics_engines.physx  # noqa: F401  # Loads the engine.
import isaacsim.simulation as runtime
import numpy as np
from isaacsim.client.prims.physics import RigidBody
from isaacsim.common.interfaces import RationalRate
from isaacsim.context.physics import PhysicsContext
from isaacsim.physics.manager import PhysicsManager, make_physics

PhysicsManager.get_instance().switch_physics_engine("physx")
with runtime.make_simulation(stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("controller", position=1)
    simulation.attach_participant("physics", make_physics(), position=2)
    controller = simulation.bind_view(runtime.SimulationViewContext("controller", rate=RationalRate(60)))

    def control() -> None:
        """Push the cube in each controller activation until the simulation stops."""
        cube = None
        while controller.step():
            if cube is None:  # Created inside the first activation, once the engine is attached.
                cube = RigidBody(PhysicsContext(), "/Cube")
            cube.apply_forces(np.array([[6.0, 0.0, 0.0]], dtype=np.float32))

    worker = threading.Thread(target=control)
    worker.start()
    simulation.step(50_000_000)
    simulation.stop()
    worker.join()
# [end-participant]

# The controller's force pushed the weightless cube along +x during the physics steps.
x, y, z = stage.read(["/Cube"], "xform:world:position").numpy()[0]
assert 0.005 < x < 0.05 and abs(y) < 1e-6 and abs(z) < 1e-6, (x, y, z)
stage.close()
