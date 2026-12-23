# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create a PhysX participant that derives world transforms on the CPU."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from contextlib import closing

from isaacsim.context.local import make_local_context
from isaacsim.simulation import make_simulation

USDA = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)

def PhysicsScene "PhysicsScene"
{
    vector3f physics:gravityDirection = (0, 0, -1)
    float physics:gravityMagnitude = 9.81
}

def Cube "Cube" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
)
{
    double3 xformOp:translate = (0, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

# [start-config]
import isaacsim.physics_engines.physx  # noqa: F401  # Loads the engine.
from isaacsim.physics.manager import PhysicsConfig, make_physics

config = PhysicsConfig()
config.engine = "physx"
config.hierarchy_computation_model = "cpu"
physics = make_physics(config)
# [end-config]

# Invalid strings raise ValueError without changing the configuration.
try:
    config.hierarchy_computation_model = "fast"
    raise AssertionError("an unknown model must be rejected")
except ValueError:
    assert config.hierarchy_computation_model == "cpu"

# The participant runs with the explicit CPU model: it publishes body poses, from which OVStage derives world
# transforms. An explicit model that cannot run fails publication instead of falling back.
stage = make_local_context()
stage.create_from_string(USDA)
stage.finalize()
with closing(physics), closing(stage), make_simulation(stage.stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("physics", physics, position=1)
    simulation.step(500_000_000)
    simulation.stop()
    height = stage.read(["/Cube"], "xform:world:position").numpy()[0, 2]
assert height < 9.0, height
