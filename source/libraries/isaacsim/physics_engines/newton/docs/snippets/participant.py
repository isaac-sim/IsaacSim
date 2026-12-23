# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Run a configured Newton physics participant on an OVStage stage for one second."""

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
    float physics:gravityMagnitude = 9.81
}

def Cube "Cube" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
)
{
    double size = 1
    double3 xformOp:translate = (0, 0, 10)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""

stage = make_local_context()
stage.create_from_string(USDA)
stage.finalize()
stage_id = stage.stage_id

# [start-participant]
from contextlib import closing

from isaacsim.physics.manager import PhysicsConfig, PhysicsManager, make_physics
from isaacsim.physics_engines.newton import NewtonConfig
from isaacsim.simulation import make_simulation


def run_newton(stage_id: int) -> None:
    """Step a Newton simulation on the supplied OVStage stage for one second.

    Args:
        stage_id: Identifier of the open stage.

    Raises:
        RuntimeError: If the physics manager cannot select Newton.
    """
    config = PhysicsConfig()
    config.engine = "newton"
    config.engine_config = NewtonConfig(device="cpu")
    config.hierarchy_computation_model = "cpu"
    with closing(make_physics(config)) as physics:
        if not PhysicsManager.get_instance().switch_physics_engine("newton"):
            raise RuntimeError("The Newton physics engine is unavailable.")
        with make_simulation(
            stage_id,
            startup_timeout_ns=420_000_000_000,
            activation_timeout_ns=420_000_000_000,
        ) as simulation:
            simulation.create()
            simulation.attach_participant("physics", physics, position=1)
            simulation.step(1_000_000_000)


run_newton(stage_id)
# [end-participant]

# One second of free fall from a height of 10 moves the cube down by about g / 2.
height = stage.read(["/Cube"], "xform:world:position").numpy()[0, 2]
assert 4.0 < height < 6.0, height
stage.close()
