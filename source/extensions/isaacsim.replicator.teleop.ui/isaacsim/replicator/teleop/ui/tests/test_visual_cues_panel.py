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

"""Tests for inline visual cues, default markers, and profile resolution."""

from __future__ import annotations

from unittest import mock

import carb.settings
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
import omni.ui as ui
from isaacsim.replicator.teleop import MarkersManager, VisualCueSideProfile, VisualCuesManager, VisualCuesProfile
from isaacsim.replicator.teleop.ui.visual_cues_panel import VisualCuesPanel
from pxr import UsdGeom


class TestVisualCuesPanel(omni.kit.test.AsyncTestCase):
    """Exercise cue defaults and availability on a real USD stage."""

    async def setUp(self) -> None:
        """Create a stage and isolate persistent visual-cue preferences."""
        await stage_utils.create_new_stage_async()
        self._stage = stage_utils.get_current_stage()
        self._settings = carb.settings.get_settings()
        prefix = "/persistent/exts/isaacsim.replicator.teleop/visual_cues"
        keys = [f"{prefix}/{key}" for key in ("reference_z", "opacity", "size")]
        keys += [f"{prefix}/{side}/{key}" for side in ("left", "right") for key in ("prim_path", "enabled")]
        self._saved = {key: self._settings.get(key) for key in keys}
        for side in ("left", "right"):
            self._settings.set_string(f"{prefix}/{side}/prim_path", MarkersManager.MARKER_PATHS[side])
            self._settings.set_bool(f"{prefix}/{side}/enabled", False)
        self._manager = VisualCuesManager()
        self._panel = VisualCuesPanel(self._manager, mock.Mock(), {})
        self._window = ui.Window("Visual cue test", visible=False)
        with self._window.frame, ui.VStack():
            self._panel.build()

    async def tearDown(self) -> None:
        """Release UI observers, restore settings, and close the stage."""
        self._panel.destroy()
        self.assertIsNone(self._panel._usd_notice_listener)
        self.assertIsNone(self._panel._deferred_refresh_subscription)
        self.assertIsNone(self._panel._stage_opened_subscription)
        self.assertIsNone(self._panel._stage_closing_subscription)
        self._window.destroy()
        for key, value in self._saved.items():
            if value is None:
                self._settings.destroy_item(key)
            else:
                self._settings.set(key, value)
        stage_utils.close_stage()

    def _add_target(self, path: str, z: float = 1.0) -> None:
        UsdGeom.Xform.Define(self._stage, path).AddTranslateOp().Set((0.0, 0.0, z))

    async def test_checkbox_requires_valid_source_and_accepts_one_side(self) -> None:
        """Enable cues only when at least one valid side can render."""
        self.assertFalse(self._panel._visibility_cb.enabled)
        self._panel._visibility_cb.model.set_value(True)
        self.assertFalse(self._panel._visibility_cb.model.get_value_as_bool())
        self.assertFalse(self._manager.is_side_active("left"))
        self._panel._widgets["left"]["path"].model.set_value("/World/Missing")
        self.assertFalse(self._panel._visibility_cb.enabled)
        self._add_target("/World/Missing")
        self._panel.refresh()
        self.assertTrue(self._panel._visibility_cb.enabled)
        self._panel._visibility_cb.model.set_value(True)
        self.assertTrue(self._manager.is_side_active("left"))
        self.assertFalse(self._manager.is_side_active("right"))
        self._panel._visibility_cb.model.set_value(False)
        self.assertFalse(self._manager.is_side_active("left"))

    async def test_default_paths_remain_visible_before_markers_exist(self) -> None:
        """Keep editable hand-marker defaults populated without creating stage geometry."""
        for side in ("left", "right"):
            path = MarkersManager.MARKER_PATHS[side]
            self.assertEqual(self._panel._widgets[side]["path"].model.get_value_as_string(), path)
            self.assertEqual(getattr(self._panel.collect_profile(), side).prim_path, path)
            self.assertFalse(self._stage.GetPrimAtPath(path))
        self.assertFalse(self._panel._visibility_cb.enabled)

    async def test_profile_override_can_be_cleared_and_reset_to_marker(self) -> None:
        """Clear one cue side completely and reset it independently to its hand marker."""
        marker = MarkersManager.MARKER_PATHS["left"]
        for path in (marker, "/World/Explicit"):
            self._add_target(path)
        self._panel.apply_profile(
            VisualCuesProfile(left=VisualCueSideProfile(enabled=True, prim_path="/World/Explicit"))
        )
        self.assertEqual(self._manager.get_override_prim_path("left"), "/World/Explicit")
        self.assertTrue(self._manager.is_side_active("left"))

        self._panel._widgets["left"]["delete"].call_clicked_fn()
        self.assertEqual(self._manager.get_override_prim_path("left"), "")
        self.assertEqual(self._panel._widgets["left"]["path"].model.get_value_as_string(), "")
        self.assertEqual(self._panel.collect_profile().left.prim_path, "")
        self.assertFalse(self._manager.is_side_active("left"))

        self._panel._widgets["left"]["reset"].call_clicked_fn()
        self.assertEqual(self._manager.get_override_prim_path("left"), marker)
        self.assertEqual(self._panel._widgets["left"]["path"].model.get_value_as_string(), marker)
        self.assertEqual(self._panel.collect_profile().left.prim_path, marker)
        self.assertTrue(self._manager.is_side_active("left"))

    async def test_legacy_enabled_empty_sources_restore_hand_markers(self) -> None:
        """Older profiles retain drop lines once the default markers are available."""
        profile = VisualCuesProfile(
            left=VisualCueSideProfile(enabled=True, prim_path=""),
            right=VisualCueSideProfile(enabled=True, prim_path="  "),
        )
        self._panel.apply_profile(profile, resolve_stage=False)
        for side in ("left", "right"):
            path = MarkersManager.MARKER_PATHS[side]
            collected = getattr(self._panel.collect_profile(), side)
            self.assertEqual(collected.prim_path, path)
            self.assertTrue(collected.enabled)
            self.assertFalse(self._manager.is_side_active(side))
            self._add_target(path)
        await app_utils.update_app_async()
        for side in ("left", "right"):
            self.assertTrue(self._manager.is_side_active(side))
            self.assertEqual(self._manager.get_override_prim_path(side), MarkersManager.MARKER_PATHS[side])
        self.assertEqual(profile.left.prim_path, "")

    async def test_cleared_source_stays_disabled_after_profile_round_trip(self) -> None:
        """Saving a deleted source must not restore it as a legacy implicit source."""
        marker = MarkersManager.MARKER_PATHS["left"]
        self._add_target(marker)
        self._panel.apply_profile(VisualCuesProfile(left=VisualCueSideProfile(enabled=True, prim_path=marker)))
        self.assertTrue(self._manager.is_side_active("left"))
        self._panel._widgets["left"]["delete"].call_clicked_fn()
        saved = self._panel.collect_profile()
        self.assertEqual(saved.left.prim_path, "")
        self.assertFalse(saved.left.enabled)
        self._panel.apply_profile(saved)
        self.assertEqual(self._panel.collect_profile().left.prim_path, "")
        self.assertFalse(self._manager.is_side_active("left"))

    async def test_invalid_explicit_path_never_falls_back_to_another_target(self) -> None:
        """An invalid explicit source stays pending instead of showing an unrelated target."""
        self._add_target("/World/Tool")
        self._panel._widgets["left"]["path"].model.set_value("/World/Tool")
        self._panel.apply_profile(
            VisualCuesProfile(left=VisualCueSideProfile(enabled=True, prim_path="/World/Missing"))
        )
        self.assertFalse(self._panel._visibility_cb.enabled)
        self.assertFalse(self._manager.is_side_active("left"))
        self.assertEqual(self._panel.collect_profile().left.prim_path, "/World/Missing")

    async def test_deferred_profile_resolves_when_source_appears(self) -> None:
        """Restore saved visibility when a deferred profile path becomes available."""
        profile = VisualCuesProfile(left=VisualCueSideProfile(enabled=True, prim_path="/World/Later"))
        self._panel.apply_profile(profile, resolve_stage=False)
        self.assertFalse(self._panel._visibility_cb.enabled)
        self.assertTrue(self._panel.collect_profile().left.enabled)
        self._add_target("/World/Later")
        await app_utils.update_app_async()
        self.assertTrue(self._panel._visibility_cb.model.get_value_as_bool())
        self.assertTrue(self._manager.is_side_active("left"))

    async def test_source_resync_queues_one_availability_refresh(self) -> None:
        """Refresh once after a configured source is structurally resynced."""
        self._panel._widgets["left"]["path"].model.set_value("/World/Later")
        with mock.patch.object(self._panel, "refresh", wraps=self._panel.refresh) as refresh:
            self._add_target("/World/Later")
            self.assertIsNotNone(self._panel._deferred_refresh_subscription)
            await app_utils.update_app_async()
            self.assertEqual(refresh.call_count, 1)
            self.assertIsNone(self._panel._deferred_refresh_subscription)
            await app_utils.update_app_async()
            self.assertEqual(refresh.call_count, 1)

    async def test_stage_transition_skips_availability_refresh(self) -> None:
        """Avoid reading or authoring USD while a stage is opening or closing."""
        self._panel._schedule_refresh()
        self._panel._on_stage_closing(None)

        self.assertFalse(self._panel._resolve_stage)
        self.assertIsNone(self._panel._usd_notice_listener)
        self.assertIsNone(self._panel._deferred_refresh_subscription)

    async def test_deleted_source_disables_checkbox_and_removes_geometry(self) -> None:
        """Remove stale cues and disable their checkbox after deleting the last source."""
        self._add_target("/World/Tool")
        self._panel._widgets["left"]["path"].model.set_value("/World/Tool")
        self._panel.refresh()
        self._panel._visibility_cb.model.set_value(True)
        self.assertTrue(self._manager.is_side_active("left"))
        self._stage.RemovePrim("/World/Tool")
        await app_utils.update_app_async()
        self.assertFalse(self._panel._visibility_cb.enabled)
        self.assertFalse(self._panel._visibility_cb.model.get_value_as_bool())
        self.assertFalse(self._manager.is_side_active("left"))

    async def test_stage_replacement_retains_profile_paths_without_old_geometry(self) -> None:
        """Retain cue intent without authoring into a replacement stage until reapplied."""
        self._add_target("/World/Tool")
        profile = VisualCuesProfile(left=VisualCueSideProfile(enabled=True, prim_path="/World/Tool"))
        self._panel.apply_profile(profile)
        self._panel.on_stage_closed()
        await stage_utils.create_new_stage_async()
        self._stage = stage_utils.get_current_stage()
        await app_utils.update_app_async()
        self.assertFalse(self._panel._visibility_cb.enabled)
        self.assertEqual(self._panel.collect_profile().left, profile.left)
        self.assertEqual(self._panel.collect_profile().right.prim_path, "")
        self._add_target("/World/Tool")
        await app_utils.update_app_async()
        self.assertTrue(self._panel._visibility_cb.enabled)
        self.assertFalse(self._panel._visibility_cb.model.get_value_as_bool())
        self.assertFalse(self._manager.is_side_active("left"))
        self.assertFalse(self._stage.GetPrimAtPath(VisualCuesManager.CUES_SCOPE))

        self._panel.apply_profile(profile)
        self.assertTrue(self._manager.is_side_active("left"))

    async def test_floor_opacity_and_scale_apply_without_changing_target_pose(self) -> None:
        """Appearance controls alter drop-line geometry without moving the tracked prim."""
        self._add_target("/World/Tool", z=2.0)
        self._panel._widgets["left"]["path"].model.set_value("/World/Tool")
        self._panel.refresh()
        self._panel._visibility_cb.model.set_value(True)
        self._panel._reference_z_field.model.set_value(0.5)
        self._panel._opacity_slider.model.set_value(0.25)
        self._panel._size_field.model.set_value(0.1)
        self._manager._on_update(None)
        cylinder = UsdGeom.Cylinder(self._stage.GetPrimAtPath(f"{VisualCuesManager.SIDE_PATHS['left']}/Cylinder"))
        self.assertAlmostEqual(cylinder.GetHeightAttr().Get(), 1.5)
        self.assertAlmostEqual(cylinder.GetRadiusAttr().Get(), 0.012)
        self.assertAlmostEqual(self._manager.opacity, 0.25)
        self.assertEqual(
            UsdGeom.Xformable(self._stage.GetPrimAtPath("/World/Tool"))
            .GetLocalTransformation()
            .ExtractTranslation()[2],
            2.0,
        )
