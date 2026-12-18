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

"""Tests for teleop marker lifecycle behavior."""

from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
from isaacsim.replicator.teleop import MarkersManager, TeleopCommand, TeleopManager
from pxr import Gf, UsdGeom


class TestMarkersManager(omni.kit.test.AsyncTestCase):
    """Verify marker cleanup with and without an anonymous marker layer."""

    async def setUp(self) -> None:
        """Create a fresh stage and marker manager."""
        await app_utils.update_app_async()
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async()
        self._manager = MarkersManager()

    async def tearDown(self) -> None:
        """Clear marker state and close the test stage."""
        self._manager.remove_all_markers()
        stage_utils.close_stage()
        await app_utils.update_app_async()
        while stage_utils.is_stage_loading():
            await app_utils.update_app_async()

    def test_disconnect_restores_default_marker_poses(self) -> None:
        """Stop input before resetting existing marker poses while retaining their prims."""
        stage = stage_utils.get_current_stage()

        for side in ("left", "right", "head"):
            self.assertTrue(self._manager.ensure_marker(side)[0])
        self._manager.update_marker_world_transforms(
            left_position=(3.0, 4.0, 5.0),
            left_orientation=(0.0, 0.0, 0.0, 1.0),
            right_position=(6.0, 7.0, 8.0),
            right_orientation=(0.0, 0.0, 0.0, 1.0),
            head_position=(9.0, 10.0, 11.0),
            head_orientation=(0.0, 0.0, 0.0, 1.0),
        )
        manager = TeleopManager()
        manager.set_markers_manager(self._manager)
        manager.set_debug_tracking(True)
        try:
            self.assertTrue(manager.execute_command(TeleopCommand.DISCONNECT)[0])
            self.assertFalse(manager.debug_tracking_enabled)
            self.assertTrue(self._manager.has_active_markers)
            for side in ("left", "right", "head"):
                position, orientation = self._manager.get_marker_world_pose(side)
                expected_position, expected_orientation = self._manager.DEFAULT_MARKER_POSES[side]
                for actual, expected in zip(position, expected_position):
                    self.assertAlmostEqual(actual, expected, places=5)
                for actual, expected in zip(orientation, expected_orientation):
                    self.assertAlmostEqual(actual, expected, places=5)
                self.assertTrue(stage.GetPrimAtPath(self._manager.MARKER_PATHS[side]))
        finally:
            manager.destroy()

    def test_marker_axes_need_no_asset_server_and_respect_scene_units(self) -> None:
        """Targets and RGB arrows work with unreachable assets in meter and centimeter scenes."""
        stage = stage_utils.get_current_stage()
        self._manager.set_controller_meshes_visible(False)
        with (
            patch("isaacsim.storage.native.get_assets_root_path", side_effect=RuntimeError("Asset server unavailable")),
            patch.object(stage_utils, "add_reference_to_stage", side_effect=AssertionError("External asset requested")),
        ):
            for meters_per_unit in (1.0, 0.01):
                UsdGeom.SetStageMetersPerUnit(stage, meters_per_unit)
                for side in ("left", "right", "head"):
                    self.assertTrue(self._manager.ensure_marker(side)[0])
                for target_path in self._manager.MARKER_PATHS.values():
                    frame = stage.GetPrimAtPath(f"{target_path}/{self._manager.FRAME_CHILD_NAME}")
                    self.assertEqual(len(frame.GetChildren()), 6)
                    self.assertFalse(frame.HasAuthoredReferences())
                    self.assertFalse(frame.HasAuthoredPayloads())
                    self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(target_path))
                    for index, axis in enumerate(("X", "Y", "Z")):
                        tip = UsdGeom.Cone(frame.GetChild(f"{axis}Tip"))
                        self.assertTrue(tip)
                        color = Gf.Vec3f(0.0)
                        color[index] = 1.0
                        self.assertEqual(tip.GetDisplayColorAttr().Get()[0], color)
                        self.assertEqual(tip.GetAxisAttr().Get(), axis)
                        center = tip.GetLocalTransformation().ExtractTranslation()[index]
                        endpoint = center + tip.GetHeightAttr().Get() / 2.0
                        physical_length = endpoint * meters_per_unit * self._manager.frame_scale
                        self.assertAlmostEqual(physical_length, self._manager.DEFAULT_FRAME_SCALE)
                self._manager.set_frames_visible(False)
                self._manager.set_frame_scale(0.1)
                frame = stage.GetPrimAtPath(f"{self._manager.ORIGIN_PATH}/{self._manager.FRAME_CHILD_NAME}")
                self.assertEqual(UsdGeom.Imageable(frame).ComputeVisibility(), UsdGeom.Tokens.invisible)
                self.assertTrue(
                    Gf.IsClose(
                        UsdGeom.Xformable(frame).GetLocalTransformation().ExtractRotationMatrix().GetRow(0),
                        Gf.Vec3d(0.1, 0.0, 0.0),
                        1e-6,
                    )
                )
                self._manager.remove_all_markers()
                self._manager.set_frame_scale(self._manager.DEFAULT_FRAME_SCALE)
                self._manager.set_frames_visible(True)

    def test_remove_marker_without_anonymous_layer(self) -> None:
        """Fallback cleanup deletes one child or the complete origin hierarchy."""
        stage = stage_utils.get_current_stage()
        origin_path = MarkersManager.MARKER_PATHS["origin"]
        left_path = MarkersManager.MARKER_PATHS["left"]
        right_path = MarkersManager.MARKER_PATHS["right"]
        head_path = MarkersManager.MARKER_PATHS["head"]
        for path in (origin_path, left_path, right_path, head_path):
            stage_utils.define_prim(path, "Xform")

        self.assertIsNone(self._manager.layer)
        self.assertTrue(self._manager.remove_marker("left"))
        self.assertFalse(stage.GetPrimAtPath(left_path).IsValid())
        self.assertTrue(stage.GetPrimAtPath(origin_path).IsValid())
        self.assertTrue(stage.GetPrimAtPath(right_path).IsValid())
        self.assertTrue(self._manager.remove_marker("left"))

        self.assertTrue(self._manager.remove_marker("origin"))
        self.assertFalse(stage.GetPrimAtPath(origin_path).IsValid())
        self.assertFalse(stage.GetPrimAtPath(right_path).IsValid())
        self.assertFalse(stage.GetPrimAtPath(head_path).IsValid())

    def test_ensure_marker_authors_only_to_anonymous_layer(self) -> None:
        """Marker and frame Xforms are isolated from the root layer."""
        stage = stage_utils.get_current_stage()
        origin_path = MarkersManager.MARKER_PATHS["origin"]
        frame_path = f"{origin_path}/{MarkersManager.FRAME_CHILD_NAME}"

        ok, _message = self._manager.ensure_marker("origin")

        self.assertTrue(ok)
        self.assertTrue(stage.GetPrimAtPath(origin_path).IsValid())
        self.assertTrue(stage.GetPrimAtPath(frame_path).IsValid())
        self.assertIsNotNone(self._manager.layer)
        self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(MarkersManager.MARKERS_SCOPE))

    def test_axis_visibility_preserves_targets_and_applies_to_new_markers(self) -> None:
        """Hidden axis geometry leaves target transforms and the root layer untouched."""
        stage = stage_utils.get_current_stage()

        self.assertTrue(self._manager.ensure_marker("left")[0])
        self._manager.update_marker_world_transforms(left_position=(1.0, 2.0, 3.0))
        pose = self._manager.get_marker_world_pose("left")
        self._manager.set_frames_visible(False)
        self.assertTrue(self._manager.ensure_marker("right")[0])

        for side in ("left", "right"):
            target = stage.GetPrimAtPath(MarkersManager.MARKER_PATHS[side])
            frame = target.GetChild(MarkersManager.FRAME_CHILD_NAME)
            self.assertEqual(UsdGeom.Imageable(frame).ComputeVisibility(), UsdGeom.Tokens.invisible)
            self.assertEqual(UsdGeom.Imageable(target).ComputeVisibility(), UsdGeom.Tokens.inherited)
        self.assertEqual(self._manager.get_marker_world_pose("left"), pose)
        self.assertIsNone(stage.GetRootLayer().GetPrimAtPath(MarkersManager.MARKERS_SCOPE))
        self._manager.set_frames_visible(True)
        self.assertEqual(UsdGeom.Imageable(frame).ComputeVisibility(), UsdGeom.Tokens.inherited)

    def test_live_marker_world_pose_is_independent_of_origin_proxy_pose(self) -> None:
        """Finalized controller markers stay registered with the canonical XR transform."""
        stage = stage_utils.get_current_stage()

        self.assertTrue(self._manager.ensure_marker("left")[0])

        self.assertTrue(
            self._manager.set_origin_world_pose(
                (5.0, 6.0, 0.0),
                (0.0, 0.0, 0.70710678, 0.70710678),
            )
        )
        self._manager.update_marker_world_transforms(
            left_position=(10.0, 20.0, 1.0),
            left_orientation=(0.0, 0.0, 0.0, 1.0),
        )

        position, orientation = self._manager.get_marker_world_pose("left")
        self.assertAlmostEqual(position[0], 10.0, places=5)
        self.assertAlmostEqual(position[1], 20.0, places=5)
        self.assertAlmostEqual(position[2], 1.0, places=5)
        self.assertAlmostEqual(orientation[3], 1.0, places=5)
