# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Read and write physics entity attributes of two rigid bodies through a PhysicsContext."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.context.local import LocalContext
from isaacsim.physics.manager import PhysicsManager

USDA = """#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "World"
{
    def PhysicsScene "PhysicsScene"
    {
    }

    def Cube "A" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
    )
    {
        double3 xformOp:translate = (0, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }

    def Cube "B" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]
    )
    {
        double3 xformOp:translate = (3, 0, 1)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""

# Attach the physics engine to a stage with the two bodies, and give them a velocity that the example clears.
stage = LocalContext()
stage.create_from_string(USDA)
stage.finalize()
physics_manager = PhysicsManager.get_instance()
assert physics_manager.initialize(stage.stage_pointer, stage.stage_id)
velocities = "velocities"
stage.write(["/World/A", "/World/B"], velocities, np.ones((2, 6), dtype=np.float32))
assert np.all(stage.read(["/World/A", "/World/B"], velocities).numpy() == 1.0)

# [start-read-write]
import numpy as np
from isaacsim.context.physics import PhysicsContext

context = PhysicsContext()
paths = ["/World/A", "/World/B"]
transforms = context.read(paths, "transforms")  # warp.array, shape (2, 7)
context.write(paths, "velocities", np.zeros((2, 6), dtype=np.float32))
# [end-read-write]

assert transforms.shape == (2, 7)
np.testing.assert_allclose(transforms.numpy()[:, :3], [[0.0, 0.0, 1.0], [3.0, 0.0, 1.0]])
np.testing.assert_array_equal(context.read(paths, velocities).numpy(), np.zeros((2, 6)))

# [start-batch-velocity]
fields = ["physics:velocity", "physics:angularVelocity"]
linear, angular = context.read_batch(paths, fields)  # warp.array each, shape (2, 3)
new_linear = np.array([[0.5, 0.0, 0.0], [0.0, -0.5, 0.0]], dtype=np.float32)
new_angular = np.array([[0.0, 0.0, 90.0], [45.0, 0.0, 0.0]], dtype=np.float32)  # degrees per second
context.write_batch([(paths, fields[0], new_linear), (paths, fields[1], new_angular)])
# [end-batch-velocity]

# The arrays read before the write keep the values they read.
np.testing.assert_array_equal(linear.numpy(), np.zeros((2, 3)))
np.testing.assert_array_equal(angular.numpy(), np.zeros((2, 3)))
linear, angular = context.read_batch(paths, fields)
np.testing.assert_allclose(linear.numpy(), new_linear)
np.testing.assert_allclose(angular.numpy(), new_angular, rtol=1e-5)
# The engine packs linear velocity, then angular velocity in radians per second.
np.testing.assert_allclose(
    context.read(paths, velocities).numpy(), np.hstack([new_linear, np.deg2rad(new_angular)]), rtol=1e-6
)
assert physics_manager.invalidate()
stage.close()
