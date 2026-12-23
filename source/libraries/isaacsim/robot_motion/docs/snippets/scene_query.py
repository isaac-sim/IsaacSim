# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Define collision geometry on an explicit OpenUSD context and query the colliders in a bounding box."""

# [start-scene-query]
from isaacsim.client.prims.physics import ColliderBody
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.robot_motion.motion_generation import SceneQuery, TrackableApi

context = make_usd_context(Backend.OPENUSD)
context.create()
try:
    cube = Cube.define(context, "/World/Cube", sizes=1.0)
    cube.set_world_poses(orientations=[0.0, 0.0, 0.0, 1.0])
    ColliderBody.apply(context, "/World/Cube")
    far = Cube.define(context, "/World/Far", sizes=1.0)  # a collider outside the query box
    far.set_world_poses(positions=[5.0, 0.0, 0.0])
    ColliderBody.apply(context, "/World/Far")
    Cube.define(context, "/World/Visual", sizes=1.0)  # inside the box, but not a collider
    query = SceneQuery(context)
    paths = query.get_prims_in_aabb(
        [0.0, 0.0, 0.0],
        [-1.0, -1.0, -1.0],
        [1.0, 1.0, 1.0],
        TrackableApi.PHYSICS_COLLISION,
    )
finally:
    context.close()
# [end-scene-query]

assert paths == ["/World/Cube"]
