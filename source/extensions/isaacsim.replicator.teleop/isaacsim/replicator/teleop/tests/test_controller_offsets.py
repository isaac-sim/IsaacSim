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

"""Regression tests for aim-to-tool transform composition and runtime target offsets."""

from __future__ import annotations

from unittest.mock import MagicMock, patch

import numpy as np
import omni.kit.test
from isaacsim.replicator.teleop import FloatingRigidBodyController, RobotIKController
from isaacsim.replicator.teleop._controller_offsets import (
    offset_target_position,
)
from isaacsim.replicator.teleop.coordinate_utils import CoordinateSystem
from pxr import Gf


class TestControllerOffsets(omni.kit.test.AsyncTestCase):
    """Check local frame composition and both controller consumers."""

    async def test_position_offset_rotates_in_the_input_frame(self) -> None:
        """A local X displacement turns into world Y after a 90-degree input turn."""
        half = np.sqrt(0.5)
        actual = offset_target_position((1, 2, 3), (0, 0, half, half), (0.2, 0, 0))
        np.testing.assert_allclose(actual, (1, 2.2, 3), atol=1e-7)

    async def test_floating_absolute_rotation_and_local_position(self) -> None:
        """An absolute target offset does not double-apply a captured spawn orientation."""
        controller = FloatingRigidBodyController()
        controller._enabled = True
        controller._right_quat_offset = (0.0, 0.0, 1.0, 0.0)
        controller.set_absolute_target_rotation("right", True)
        controller.set_target_position_offset("right", (0.1, 0.0, 0.0))
        controller.set_target_rotation_offsets("right", 0, 0, 37.5)
        controller.set_targets(right_wrist_position=(1, 2, 3), right_wrist_orientation=(0, 0, 0, 1))
        np.testing.assert_allclose(controller._right_target_pos, (1.1, 2, 3), atol=1e-7)
        expected = Gf.Rotation(Gf.Vec3d(0, 0, 1), 37.5).GetQuat()
        np.testing.assert_allclose(controller._right_target_orient, (*expected.GetImaginary(), expected.GetReal()))

    async def test_ik_consumer_offsets_position_before_rotating_tool(self) -> None:
        """IK applies translation in the aim frame rather than the corrected tool frame."""
        controller = RobotIKController(target_coordinate_system=CoordinateSystem.RAW)
        arm = controller._arm("right")
        arm.running = True
        arm.ctrl = MagicMock()
        controller.set_target_position_offset("right", (0.1, 0, 0))
        controller.set_ee_rotation_offsets("right", 0, 0, 90)
        with patch("isaacsim.replicator.teleop.controllers.robot_ik.app_utils.is_playing", return_value=False):
            controller.update_targets(None, None, (1, 2, 3), (0, 0, 0, 1))
        np.testing.assert_allclose(arm.ctrl.set_target.call_args.args[0], (1.1, 2, 3), atol=1e-7)
