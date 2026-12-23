# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Author a stage, finalize it, and read a rigid body through the physics manager."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import isaacsim.physics.manager
import isaacsim.physics_engines.physx
import numpy as np

usda_text = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def PhysicsScene "PhysicsScene"
    {
    }

    def Cube "Cube" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
    )
    {
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""

# [start-simulate]
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import PhysicsManager

context = LocalContext()
context.create_from_string(usda_text)
context.finalize()
physics_manager = PhysicsManager.get_instance()
physics_manager.initialize(context.stage_pointer, context.stage_id)
transforms = context.read(["/World/Cube"], "transforms")
physics_manager.invalidate()
context.close()
# [end-simulate]

# Position (0, 0, 2) and the identity quaternion in xyzw order.
np.testing.assert_allclose(transforms.numpy(), [[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0]])
assert not context.is_simulating
assert not physics_manager.is_initialized()
assert isaacsim.physics.manager.get_attached_stage() == 0
