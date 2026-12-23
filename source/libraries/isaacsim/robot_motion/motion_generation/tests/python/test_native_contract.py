# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify native stage isolation and xyzw poses at planner boundaries."""

import numpy as np
from isaacsim.client.prims.physics import ColliderBody
from isaacsim.client.prims.shapes import Cube
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.robot_motion.motion_generation import ObstacleStrategy, SceneQuery, TrackableApi, WorldBinding

from .mirror_world_interface import MirrorWorldInterface
from .stage_fixture import StandaloneStageTestCase


class NativeWorld(MirrorWorldInterface):
    """Record poses using the native quaternion convention."""


class TestNativeContract(StandaloneStageTestCase):
    """Exercise the native API without any compatibility stage scope."""

    def test_pose_layout_and_stage_isolation(self) -> None:
        """Initial and synchronized poses preserve non-identity xyzw rotations."""
        context = self._local_context
        cube = Cube.define(context, "/World/Cube", sizes=1.0)
        initial = np.array([1.0, 2.0, 3.0, 4.0]) / np.sqrt(30.0)
        cube.set_world_poses(positions=[1.0, 2.0, 3.0], orientations=initial)
        ColliderBody.apply(context, "/World/Cube")
        other = make_usd_context(Backend.OPENUSD)
        other.create()
        self.addCleanup(other.close)
        Cube.define(other, "/World/Cube", sizes=9.0)
        world = NativeWorld()
        binding = WorldBinding(
            context,
            world_interface=world,
            obstacle_strategy=ObstacleStrategy(context),
            tracked_prims=["/World/Cube"],
            tracked_collision_api=TrackableApi.PHYSICS_COLLISION,
        )
        binding.initialize()
        self.assertIs(binding.get_world_interface(), world)
        obstacle = world.collision_objects["/World/Cube"]
        self.assertAlmostEqual(obstacle.size, 1.0)
        np.testing.assert_allclose(obstacle.pose[1], initial, atol=1e-6)
        updated = np.array([3.0, -2.0, 1.0, 4.0]) / np.sqrt(30.0)
        cube.set_world_poses(orientations=updated)
        binding.synchronize_transforms()
        np.testing.assert_allclose(world.collision_objects["/World/Cube"].pose[1], updated, atol=1e-6)
        with self.assertRaisesRegex(ValueError, "same stage"):
            WorldBinding(
                context,
                world_interface=world,
                obstacle_strategy=ObstacleStrategy(other),
                tracked_prims=[],
                tracked_collision_api=TrackableApi.PHYSICS_COLLISION,
            )

    def test_closed_context_is_rejected(self) -> None:
        """Queries cannot attach silently to a different stage after context closure."""
        context = make_usd_context(Backend.OPENUSD)
        context.create()
        query = SceneQuery(context)
        context.close()
        with self.assertRaises((ValueError, RuntimeError)):
            query.get_robots_in_stage()
        with self.assertRaises((ValueError, RuntimeError)):
            SceneQuery(context)
