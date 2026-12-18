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

"""Tests for the Teleop UI window."""

import os
import tempfile
from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.ui as ui
from isaacsim.replicator.teleop.ui.teleop_ui_extension import TeleopUIExtension
from isaacsim.test.utils import MenuUITestCase

WINDOW_TITLE = TeleopUIExtension.WINDOW_NAME
MENU_PATH = f"{TeleopUIExtension.MENU_GROUP}/{TeleopUIExtension.WINDOW_NAME}"


class TestTeleopUIWindow(MenuUITestCase):
    """Test the Teleop UI window lifecycle."""

    async def test_controller_mesh_preference_does_not_activate_input(self) -> None:
        """Display preferences remain usable across installations without starting a session."""
        app_utils.stop()
        await stage_utils.create_new_stage_async()
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_meshes_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                panel = window._session_panel
                markers = panel._mm
                axes_visible = markers.frames_visible
                panel._controller_meshes_cb.model.set_value(True)
                self.assertTrue(window.collect_teleop_profile().session.controller_meshes_visible)
                self.assertFalse(markers.has_active_markers)
                self.assertEqual(markers.frames_visible, axes_visible)
                self.assertFalse(window._teleop_manager.is_connected)
                self.assertFalse(window._teleop_manager.debug_tracking_enabled)

                panel._controller_meshes_cb.model.set_value(False)
                profile = window.collect_teleop_profile()
                with patch.object(
                    markers, "get_controller_mesh_availability", return_value=(False, "Models unavailable")
                ):
                    self.assertTrue(window.apply_teleop_profile(profile)[0])
                    self.assertFalse(panel._controller_meshes_cb.model.get_value_as_bool())
                    self.assertFalse(panel._controller_meshes_cb.enabled)
                    self.assertEqual(panel._controller_meshes_cb.tooltip, "Models unavailable")
                    self.assertFalse(panel.collect_profile().controller_meshes_visible)
                panel._controller_meshes_cb.model.set_value(True)
                # The mesh preference is persistent display state; loading a profile never overrides it.
                profile.session.controller_meshes_visible = False
                self.assertTrue(window.apply_teleop_profile(profile)[0])
                self.assertTrue(panel._controller_meshes_cb.model.get_value_as_bool())
                self.assertFalse(markers.has_active_markers)
                self.assertFalse(window._teleop_manager.is_connected)
                self.assertFalse(window._teleop_manager.debug_tracking_enabled)
            finally:
                if window is not None:
                    window.destroy()
                stage_utils.close_stage()
                await self.wait_n_frames(2)

    async def test_navigation_preserves_configuration_and_live_status(self) -> None:
        """Page changes retain settings while controllers remain vertical collapsed panels."""
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_navigation_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                path_field = window._ik_panel._widgets["right"]["path"]
                path_field.model.set_value("/World/Robot")
                window._ik_panel._desired_enabled["right"] = True
                profile = window.collect_teleop_profile()
                connect_button = window._session_panel._connect_btn

                for view in ("session", "controllers"):
                    window._select_view(view)
                    await self.wait_n_frames(2)
                    self.assertTrue(window._view_frames[view].visible)
                    self.assertEqual(window.collect_teleop_profile(), profile)

                self.assertIs(window._ik_panel._widgets["right"]["path"], path_field)
                self.assertIs(window._session_panel._connect_btn, connect_button)
                self.assertEqual(set(window._view_frames), {"session", "controllers"})
                self.assertEqual(set(window._view_buttons), {"session", "controllers"})
                for controller_panel in (
                    "Floating Controller",
                    "IK Controller",
                    "Grasp Controller",
                    "Locomotion",
                ):
                    self.assertTrue(window._collapsed_states[controller_panel])
                self.assertTrue(window._session_panel._manual_control_frame.collapsed)
                self.assertFalse(window._session_panel._manual_inputs_frame.visible)
                window._session_panel._on_session_status_changed("Waiting for controller input")
                self.assertEqual(window._session_panel._status_label.text, "Waiting for controller input")
            finally:
                if window is not None:
                    window.destroy()

    async def test_leaving_session_releases_movement_and_retains_hand_inputs(self) -> None:
        """Hidden movement controls cannot leave robot commands latched."""
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_inputs_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                panel = window._session_panel
                manager = window._teleop_manager
                panel._set_hand_input("left", "trigger", 0.4)
                panel._set_hand_input("right", "trigger", 0.8)
                panel._thumbstick_models[("right", "x")].set_value(0.5)
                manager.set_debug_button("right", "secondary_click", True)
                panel._thumbstick_models[("right", "y")].set_value(-0.6)
                window._select_view("controllers")
                self.assertEqual(manager._get_debug_snapshot("left").inputs.trigger_value, 0.4)
                snapshot = manager._get_debug_snapshot("right")
                self.assertEqual(snapshot.inputs.trigger_value, 0.8)
                self.assertEqual(snapshot.inputs.thumbstick_x, 0.0)
                self.assertFalse(snapshot.inputs.secondary_click)
                self.assertEqual(snapshot.inputs.thumbstick_y, 0.0)
                self.assertEqual(panel._thumbstick_models[("right", "y")].get_value_as_float(), 0.0)
                self.assertEqual(panel._thumbstick_models[("right", "x")].get_value_as_float(), 0.0)
            finally:
                if window is not None:
                    window.destroy()

    async def test_window_open_close(self) -> None:
        """Window can be opened via the menu and closed without errors."""
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_window_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                await self.wait_n_frames(5)

                window = ui.Workspace.get_window(WINDOW_TITLE)
                self.assertIsNotNone(window, "Teleop window should exist after opening via the menu")
                if hasattr(window, "_last_profile_path"):
                    window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")

                widget = await self.find_widget_with_retry(WINDOW_TITLE)
                self.assertIsNotNone(widget, "Teleop window widget should be findable after opening")

                await self.menu_click_with_retry(MENU_PATH)
                window = None
                await self.wait_n_frames(5)
            finally:
                if window is not None and hasattr(window, "_last_profile_path"):
                    window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                    window.destroy()

    async def test_default_indicators_restore_inputs_and_tuning_defaults(self) -> None:
        """Show modified values and reset one input without affecting its peers."""
        app_utils.stop()
        await stage_utils.create_new_stage_async()
        window = None
        with tempfile.TemporaryDirectory(prefix="teleop_ui_resets_") as tmp_dir:
            try:
                await self.menu_click_with_retry(MENU_PATH, window_name=WINDOW_TITLE)
                window = ui.Workspace.get_window(WINDOW_TITLE)
                window._last_profile_path = os.path.join(tmp_dir, "last_profile.yaml")
                panel = window._session_panel
                manager = window._teleop_manager
                panel._on_manual_control_toggled(True)
                self.assertTrue(manager.debug_tracking_enabled)
                widgets = {}
                pending = [window.frame]
                while pending:
                    widget = pending.pop()
                    if widget.identifier:
                        widgets[widget.identifier] = widget
                    pending.extend(ui.Inspector.get_children(widget))
                panel._hand_models[("left", "trigger")].set_value(0.4)
                panel._hand_models[("right", "trigger")].set_value(0.8)
                panel._hand_models[("left", "squeeze")].set_value(0.6)
                self.assertEqual(widgets["teleop_manual_left_trigger_reset"].name, "modified_value")
                widgets["teleop_manual_left_trigger_reset"].call_clicked_fn()
                self.assertEqual(manager._get_debug_snapshot("left").inputs.trigger_value, 0.0)
                self.assertAlmostEqual(manager._get_debug_snapshot("right").inputs.trigger_value, 0.8)
                self.assertAlmostEqual(manager._get_debug_snapshot("left").inputs.squeeze_value, 0.6)
                self.assertEqual(widgets["teleop_manual_left_trigger_reset"].name, "default_value")
                self.assertTrue(widgets["teleop_manual_left_trigger_reset"].enabled)
                panel._thumbstick_models[("left", "x")].set_value(-0.3)
                panel._thumbstick_models[("right", "x")].set_value(0.4)
                panel._thumbstick_models[("right", "y")].set_value(0.7)
                self.assertTrue(widgets["teleop_manual_right_thumbstick_x_reset"].enabled)
                self.assertAlmostEqual(manager._get_debug_snapshot("right").inputs.thumbstick_x, 0.4)
                app_utils.play()
                await self.wait_n_frames(2)
                self.assertAlmostEqual(manager._get_debug_snapshot("right").inputs.thumbstick_x, 0.4)
                self.assertEqual(widgets["teleop_manual_right_thumbstick_x_reset"].name, "modified_value")
                widgets["teleop_manual_right_thumbstick_x_reset"].call_clicked_fn()
                self.assertEqual(manager._get_debug_snapshot("right").inputs.thumbstick_x, 0.0)
                self.assertAlmostEqual(manager._get_debug_snapshot("right").inputs.thumbstick_y, 0.7)
                self.assertAlmostEqual(manager._get_debug_snapshot("left").inputs.thumbstick_x, -0.3)
                self.assertEqual(widgets["teleop_manual_right_thumbstick_x_reset"].name, "default_value")
                for axis in ("x", "y", "z"):
                    self.assertFalse(widgets[f"teleop_tracking_offset_{axis}_reset"].enabled)
                app_utils.stop()
                await self.wait_n_frames(2)
                self.assertTrue(widgets["teleop_manual_right_thumbstick_x_reset"].enabled)
                for axis in ("x", "y", "z"):
                    self.assertTrue(widgets[f"teleop_tracking_offset_{axis}_reset"].enabled)
                panel._marker_scale_field.model.set_value(0.2)
                self.assertEqual(widgets["teleop_axis_scale_reset"].name, "modified_value")
                widgets["teleop_axis_scale_reset"].call_clicked_fn()
                self.assertAlmostEqual(panel._mm.frame_scale, panel._mm.DEFAULT_FRAME_SCALE)
                self.assertEqual(widgets["teleop_axis_scale_reset"].name, "default_value")
                for field, identifier, value, expected in (
                    (window._visual_cues_panel._reference_z_field, "teleop_cue_ground_z_reset", 2.0, 0.0),
                    (window._visual_cues_panel._opacity_slider, "teleop_cue_opacity_reset", 0.8, 0.5),
                    (window._visual_cues_panel._size_field, "teleop_cue_scale_reset", 0.2, 0.025),
                    (panel._anchor_smoothing_slider, "teleop_tracking_smoothing_reset", 2.5, 1.0),
                ):
                    field.model.set_value(value)
                    self.assertEqual(widgets[identifier].name, "modified_value")
                    widgets[identifier].call_clicked_fn()
                    self.assertAlmostEqual(field.model.get_value_as_float(), expected)
                    self.assertEqual(widgets[identifier].name, "default_value")
                for field in (panel._anchor_x_field, panel._anchor_y_field, panel._anchor_z_field):
                    field.model.set_value(2.0)
                for axis in ("x", "y", "z"):
                    self.assertEqual(widgets[f"teleop_tracking_offset_{axis}_reset"].name, "modified_value")
                widgets["teleop_tracking_offset_y_reset"].call_clicked_fn()
                profile = panel.collect_profile()
                self.assertEqual((profile.anchor_x, profile.anchor_y, profile.anchor_z), (2.0, 0.0, 2.0))
                self.assertEqual(widgets["teleop_tracking_offset_x_reset"].name, "modified_value")
                self.assertEqual(widgets["teleop_tracking_offset_y_reset"].name, "default_value")
                self.assertEqual(widgets["teleop_tracking_offset_z_reset"].name, "modified_value")
                panel._on_manual_control_toggled(False)
                self.assertFalse(widgets["teleop_manual_left_trigger_reset"].enabled)
            finally:
                app_utils.stop()
                if window is not None:
                    window.destroy()
                stage_utils.close_stage()
                await self.wait_n_frames(2)
