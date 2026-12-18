# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Regression tests for tracking lifecycle and joint binding."""

from unittest.mock import MagicMock, patch

import numpy as np
import omni.kit.test
import omni.usd
from isaacsim.replicator.teleop import FloatingRigidBodyController, RobotIKController, TeleopManager
from isaacsim.replicator.teleop.controllers.grasp import GraspController, JointMapping, _GraspState


class TestTrackingLifecycle(omni.kit.test.AsyncTestCase):
    """Stopping tracking must not introduce motion or lose the user's intent."""

    async def setUp(self) -> None:
        """Exercise the mocked controller paths without any stage open."""
        context = omni.usd.get_context()
        if context.get_stage() is not None:
            await context.close_stage_async()
        self.assertIsNone(context.get_stage())
        self.manager = TeleopManager()

    async def tearDown(self) -> None:
        """Release the resources created by this test."""
        self.manager.destroy()

    def test_disabling_floating_tracking_clears_velocity_without_commanding_origin(self) -> None:
        """Stopping clears velocities and targets without moving the body."""
        controller = FloatingRigidBodyController()
        self.manager.set_floating_controller(controller)
        body = MagicMock()
        controller._left_rigid_prim = body
        controller._left_active = True
        controller._enabled = True
        controller.set_targets((3.0, 4.0, 5.0), (0.0, 0.0, 0.0, 1.0))
        self.manager._floating_tracking_enabled = True

        with patch.object(controller, "_apply_velocity_side") as apply_velocity:
            self.manager.set_floating_tracking(False)
            controller.apply_tracking()
            apply_velocity.assert_not_called()

        body.set_velocities.assert_called_once()
        velocities = body.set_velocities.call_args.kwargs
        np.testing.assert_array_equal(velocities["linear_velocities"], np.zeros((1, 3)))
        np.testing.assert_array_equal(velocities["angular_velocities"], np.zeros((1, 3)))
        body.set_world_poses.assert_not_called()
        self.assertIsNone(controller._left_target_pos)
        controller.set_targets((6.0, 7.0, 8.0))
        self.assertEqual(controller._left_target_pos, (6.0, 7.0, 8.0))

    def test_play_resumes_enabled_arms_but_preserves_explicit_disable(self) -> None:
        """Only an explicitly enabled arm resumes after Stop and Play."""
        controller = RobotIKController()
        controller._arm("left").ctrl = MagicMock()
        controller._arm("right").ctrl = MagicMock()
        self.manager.set_ik_controller(controller)
        self.assertTrue(controller.enable("left"))

        self.manager._on_timeline_stop()
        self.assertFalse(controller.is_running("left"))
        self.assertTrue(controller.is_enabled("left"))
        self.manager._on_timeline_play()
        self.assertTrue(controller.is_running("left"))
        self.assertFalse(controller.is_running("right"))

        self.manager._on_timeline_stop()
        controller.disable("left")
        self.manager._on_timeline_play()
        self.assertFalse(controller.is_running("left"))
        self.assertFalse(controller.is_enabled("left"))

    def test_ambiguous_grasp_dofs_keep_exact_path_bindings(self) -> None:
        """Duplicate names cannot send grasp commands to an arbitrary tensor DOF."""
        controller = GraspController()
        state = _GraspState()
        path = "/World/Robot/Left/finger"
        state.active_joints[path] = (JointMapping(name="finger"), MagicMock())
        robot = MagicMock()
        robot.dof_names = ["finger", "finger"]
        with patch("isaacsim.replicator.teleop.controllers.grasp.Articulation", return_value=robot):
            error = controller._bind_articulation(state, "/World/Robot")
        self.assertIn("Ambiguous", error)
        self.assertIsNone(state.articulation)
        self.assertEqual(state.art_joint_map, {})
        self.assertIn(path, state.active_joints)

    def test_ambiguous_ik_dof_names_are_rejected(self) -> None:
        """IK refuses a chain whose joint names match multiple articulation DOFs."""
        controller = RobotIKController()
        controller.set_articulation_path("left", "/World/Robot")
        controller.set_ee_link_name("left", "tool")
        robot = MagicMock()
        robot.link_names = ["base", "tool"]
        robot.link_paths = [["/World/Robot/base", "/World/Robot/tool"]]
        robot.dof_paths = []
        robot.dof_names = ["shoulder", "shoulder"]
        module = "isaacsim.replicator.teleop.controllers.robot_ik"
        with (
            patch(f"{module}.Articulation", return_value=robot) as articulation,
            patch(f"{module}._find_articulation_root_paths", return_value=["/World/Robot"]),
            patch(
                f"{module}._collect_chain_joint_records",
                return_value=[{"joint_path": "/World/Robot/shoulder", "joint_name": "shoulder", "is_fixed": False}],
            ),
            patch(f"{module}._read_physics_fixed_base", return_value=True),
        ):
            articulation.fetch_articulation_root_api_prim_paths.return_value = ["/World/Robot"]
            result = controller.validate("left")
        self.assertFalse(result.valid)
        self.assertIn("Ambiguous", result.message)
        self.assertIn("shoulder", result.message)
        self.assertEqual(result.arm_dof_indices, [])
