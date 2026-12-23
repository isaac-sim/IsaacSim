# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Define a PhysX physics scene, set its timing, and toggle its mutually exclusive GPU dynamics and CCD."""

# [start-scene]
import numpy as np
from isaacsim.client.prims.physics_scenes import PhysicsScene, PhysxScene
from isaacsim.context.usd import make_usd_context

context = make_usd_context()
context.create()
scene = PhysxScene.define(context, "/World/PhysicsScene")

scene.set_delta_times(1 / 120)  # stored as a step frequency of 120 Hz
scene.set_gravities([0.0, 0.0, -9.81])
scene.set_enabled_gpu_dynamics(True)
scene.set_enabled_ccds(True)  # CCD needs CPU dynamics, so this turns GPU dynamics off
# [end-scene]

assert scene.get_time_steps_per_second().numpy().tolist() == [[120]]
# the solver-agnostic step frequency is kept in sync
assert PhysicsScene(context, "/World/PhysicsScene").get_time_steps_per_second().numpy().tolist() == [[120]]
assert np.allclose(scene.get_delta_times().numpy(), 1 / 120)
assert scene.get_enabled_ccds().numpy().tolist() == [[True]]
assert scene.get_enabled_gpu_dynamics().numpy().tolist() == [[False]]
context.close()
