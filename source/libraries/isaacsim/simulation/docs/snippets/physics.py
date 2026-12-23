# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Advance a physics-only simulation to an absolute target and read the result."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from isaacsim.context.usd import Backend, make_usd_context

stage = make_usd_context(Backend.OVSTAGE)
stage.create_from_string("""#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "World" {
    def PhysicsScene "physicsScene" {}
    def Cube "Cube" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 10)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
""")
stage_id = stage.stage_id

# [start-physics]
import isaacsim.physics_engines.physx  # noqa: F401  # Loads the engine.
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend
from isaacsim.physics.manager import make_physics
from isaacsim.simulation import make_simulation

# stage_id identifies an open OVStage containing the authored scene; a context over it reads the results.
context = make_local_context(stage_id, Backend.OVSTAGE)
with make_simulation(stage_id) as simulation:
    simulation.create()
    simulation.attach_participant("physics", make_physics(), position=1)
    simulation.step_to(500_000_000)
    timing = simulation.inspect_timing()
    final = context.read("/World/Cube", "omni:fabric:worldMatrix")
# [end-physics]

from isaacsim.simulation import SimulationState

assert timing.state == SimulationState.PAUSED and timing.current_time == 500_000_000 and timing.failure is None
# Under gravity the cube falls about 1.2 m from z = 10 in 0.5 s. The context reads each prim's matrix in one row.
height = final.numpy().reshape(-1, 4, 4)[0, 3, 2]
assert 8.5 < height < 9.0, height
context.close()
stage.close()
