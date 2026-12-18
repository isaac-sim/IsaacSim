# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Newton tests for the MicroDuck policy and the goal-navigation example scene.

Only the Newton extension test suite runs this module; the MicroDuck spec has no PhysX artifact.
"""

import asyncio
import math

import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.simulation_manager.impl.isaac_events import IsaacEvents
from isaacsim.robot.policy.examples.interactive.microduck.driver import NavigationDriver
from isaacsim.robot.policy.examples.interactive.microduck.scene import GOAL_PRESETS, SPAWN_POSITION, build_scene
from isaacsim.robot.policy.examples.utils.navigation import NavigationMode
from isaacsim.storage.native import get_assets_root_path


class TestMicroDuckNavigation(omni.kit.test.AsyncTestCase):
    """Walk the MicroDuck through the example scene with the goal navigator."""

    async def setUp(self) -> None:
        """Build the example scene and spawn the robot."""
        await stage_utils.create_new_stage_async()
        stage_utils.set_stage_up_axis("Z")
        stage_utils.set_stage_units(meters_per_unit=1.0)
        stage_utils.define_prim("/World/PhysicsScene", "PhysicsScene")
        SimulationManager.set_physics_sim_device("cuda")
        self._driver = NavigationDriver(build_scene(get_assets_root_path()))
        self._driver.spawn()
        SimulationManager.set_physics_dt(self._driver.runner.physics_dt)
        self._callback_id = SimulationManager.register_callback(self._on_physics_step, IsaacEvents.POST_PHYSICS_STEP)
        self._timeline = omni.timeline.get_timeline_interface()
        await omni.kit.app.get_app().next_update_async()

    async def tearDown(self) -> None:
        """Stop the timeline and release the runner."""
        self._timeline.stop()
        SimulationManager.deregister_callback(self._callback_id)
        self._driver.close()
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            await asyncio.sleep(1.0)
        await omni.kit.app.get_app().next_update_async()

    def _on_physics_step(self, dt: float, context: object) -> None:
        self._driver.step(dt)

    async def _run_until(self, seconds: float, done=lambda: False) -> None:
        self._timeline.play()
        start = self._driver.time
        # Bound app updates too, so a timeline that never advances cannot hang the test.
        for _ in range(int(seconds * 200) + 600):
            if self._driver.time - start >= seconds or self._driver.failed or done():
                break
            await omni.kit.app.get_app().next_update_async()
        self.assertFalse(self._driver.failed, "policy deployment failed")

    async def test_stands_without_goal(self) -> None:
        """With no goal the robot holds its spawn position upright."""
        await self._run_until(3.0)
        pose = self._driver.base_pose()
        self.assertGreater(pose.up, 0.9)
        self.assertLess(math.dist(pose.position[:2], SPAWN_POSITION[:2]), 0.25)
        self.assertEqual(self._driver.navigator.mode, NavigationMode.HOLD)
        self.assertEqual(self._driver.navigator.restarts, 0)

    async def test_reaches_goal_behind_wall(self) -> None:
        """The robot plans around the crate wall and stops at the goal without a restart."""
        navigator = self._driver.navigator
        self.assertTrue(navigator.set_goal(GOAL_PRESETS["Behind wall"]))

        def arrived() -> bool:
            position = self._driver.base_pose().position
            return (
                navigator.mode == NavigationMode.HOLD
                and math.dist(navigator.goal, position[:2]) < navigator.config.arrive_radius
            )

        await self._run_until(30.0, arrived)
        self.assertTrue(arrived(), f"robot stopped at {self._driver.base_pose().position} in {navigator.mode.name}")
        self.assertEqual(navigator.restarts, 0)
        self.assertGreater(self._driver.base_pose().up, 0.9)
