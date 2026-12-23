# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read and write simulated rigid-body and articulation state through a physics context."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from contextlib import ExitStack

from isaacsim.context.local import make_local_context
from isaacsim.physics.manager import PhysicsManager
from isaacsim.physics_engines import physx

WHEEL = """
    def Cylinder "{name}_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        double radius = 0.3
        double height = 0.1
        token axis = "Y"
        float physics:mass = 1
        double3 xformOp:translate = (0, {y}, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def PhysicsRevoluteJoint "{name}" (prepend apiSchemas = ["PhysicsDriveAPI:angular"])
    {{
        rel physics:body0 = </World/Robot/base>
        rel physics:body1 = </World/Robot/{name}_link>
        uniform token physics:axis = "Y"
        point3f physics:localPos0 = (0, {y}, 0)
        point3f physics:localPos1 = (0, 0, 0)
        float drive:angular:physics:damping = 1000
    }}
"""
SCENE = f"""#usda 1.0
(metersPerUnit = 1
 upAxis = "Z")
def Xform "World"
{{
    def PhysicsScene "physicsScene"
    {{
        float physics:gravityMagnitude = 0
    }}
    def Cube "Cube_0" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Cube "Cube_1" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
    {{
        float physics:mass = 1
        double3 xformOp:translate = (5, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {{
        double3 xformOp:translate = (0, 10, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Cube "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {{
            double size = 0.5
            float physics:mass = 2
        }}
{WHEEL.format(name="left_wheel", y=0.5)}
{WHEEL.format(name="right_wheel", y=-0.5)}
    }}
}}
"""

with ExitStack() as cleanup:
    stage = make_local_context()
    cleanup.callback(stage.close)
    stage.create_from_string(SCENE)
    stage.finalize()
    physx.set_suppress_readback(False)
    manager = PhysicsManager.get_instance()
    assert manager.switch_physics_engine("physx")
    manager.setup(delta_time=1.0 / 60.0)
    cleanup.callback(manager.invalidate)
    assert manager.initialize(stage.stage_pointer, stage.stage_id)
    assert manager.step() == 1

    # [start-simulated-state]
    import numpy as np
    from isaacsim.client.prims.physics import Articulation, RigidBody
    from isaacsim.context.physics import PhysicsContext

    context = PhysicsContext()  # an engine must be active
    cubes = RigidBody(context, ["/World/Cube_0", "/World/Cube_1"])
    positions, orientations = cubes.get_world_poses()
    cubes.apply_forces(np.array([[0.0, 0.0, 10.0]], dtype=np.float32))

    robot = Articulation(context, "/World/Robot")  # the paths are the articulation roots
    wheels = robot.get_dof_indices(["left_wheel", "right_wheel"])
    robot.set_dof_velocity_targets([[1.0, 1.0]], dof_indices=wheels)
    # [end-simulated-state]

    # The cubes rest where the stage authors them; 10 N on 1 kg for one 1/60 s step gives 1/6 m/s upward.
    assert np.allclose(positions.numpy(), [[0.0, 0.0, 2.0], [5.0, 0.0, 2.0]])
    assert manager.step() == 1
    assert np.allclose(cubes.get_velocities()[0].numpy(), [[0.0, 0.0, 10.0 / 60.0]] * 2, rtol=1e-4)
    assert robot.get_dof_velocity_targets(dof_indices=wheels).numpy().tolist() == [[1.0, 1.0]]
