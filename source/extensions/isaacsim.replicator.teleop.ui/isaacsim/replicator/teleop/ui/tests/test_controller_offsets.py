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

"""Verify manual controller offsets round-trip through the UI and profiles."""

from __future__ import annotations

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
from isaacsim.replicator.teleop.ui.teleop_window import TeleopWindow
from pxr import UsdGeom, UsdPhysics


class TestControllerOffsetsUI(omni.kit.test.AsyncTestCase):
    """Keep arbitrary manual rotations and local position offsets independent of input meshes."""

    async def setUp(self) -> None:
        """Create a rigid-body target and the Teleop controls."""
        await stage_utils.create_new_stage_async()
        stage = stage_utils.get_current_stage()
        body = UsdGeom.Xform.Define(stage, "/World/Body")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        self.window = TeleopWindow("Controller offsets test")

    async def tearDown(self) -> None:
        """Release the window and target stage."""
        app_utils.stop()
        self.window.destroy()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    async def test_arbitrary_angles_and_position_round_trip_through_profiles(self) -> None:
        """Both controller panels retain custom angles and all position components."""
        for panel, prefix, path_key in (
            (self.window._floating_panel, "target_rot", "prim_path"),
            (self.window._ik_panel, "ee_rot", "robot_path"),
        ):
            settings = {path_key: "/World/Body", f"{prefix}_z_deg": 37.5, "target_pos_x": 0.125}
            panel._apply_config_to_side("right", settings)
            collected = panel.collect_profile().right.settings
            self.assertAlmostEqual(collected[f"{prefix}_z_deg"], 37.5)
            self.assertAlmostEqual(collected["target_pos_x"], 0.125)
            self.assertEqual(collected["target_pos_y"], 0.0)
