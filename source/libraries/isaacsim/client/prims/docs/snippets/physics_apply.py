# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Apply collider and rigid-body physics to a prim, then wrap prims that already have it."""

# [start-apply]
from isaacsim.client.prims.physics import ColliderBody, RigidBody
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.usd import make_usd_context

stage = make_usd_context()
stage.create()
Cube.define(stage, "/World/Cube")

ColliderBody.apply(stage, "/World/Cube", approximations="convexHull")
cube = RigidBody.apply(stage, "/World/Cube", masses=1.0)  # set up physics
cubes = RigidBody(stage, "/World/Cube.*")  # wrap only
# [end-apply]

assert cubes.paths == ["/World/Cube"]
assert cubes.get_masses().numpy().tolist() == [[1.0]]
assert ColliderBody(stage, "/World/Cube").get_collision_approximations() == ["convexHull"]
stage.close()
