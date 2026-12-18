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

"""Tests for the desktop teleop session lifecycle."""

from types import SimpleNamespace
from unittest.mock import MagicMock, call, patch

import omni.kit.test
from isaacsim.replicator.teleop import TeleopCapabilities, TeleopCommand
from isaacsim.replicator.teleop.ui.session_panel import SessionPanel


def _live_capabilities() -> TeleopCapabilities:
    """Return capabilities for a platform with live teleop input."""
    return TeleopCapabilities(
        debug_input=True,
        scripted_motion=True,
        live_input=True,
        mcap_replay=True,
        pink_ik=True,
        native_input_unavailable_reason="",
        pink_ik_unavailable_reason="",
    )


class TestSessionPanelLifecycle(omni.kit.test.AsyncTestCase):
    """Keep desktop buttons on the complete TeleopManager command lifecycle."""

    def _make_panel(self) -> tuple[SessionPanel, MagicMock, MagicMock]:
        """Create a panel with mocked managers and live-input capabilities."""
        manager = MagicMock()
        manager.is_connected = False
        manager.is_live_tracking = False
        manager.debug_tracking_enabled = False
        manager.carry_tracking_space_available = False
        manager.carry_tracking_space_enabled = False
        manager.execute_command.return_value = (True, "Disconnected")
        markers = MagicMock()
        markers.has_active_markers = False
        with patch(
            "isaacsim.replicator.teleop.ui.session_panel.get_teleop_capabilities",
            return_value=_live_capabilities(),
        ):
            panel = SessionPanel(manager, markers, {})
        self.addCleanup(panel.destroy)
        panel._status_label = SimpleNamespace(text="", style={})
        return panel, manager, markers

    async def test_generated_anchor_is_rejected_without_changing_tracking_source(self) -> None:
        """Reject a generated XR output path before any fallback or custom activation."""
        panel, manager, _markers = self._make_panel()
        for path in ("/World/XRAnchor", "/World/XRAnchor/Child"):
            ok, deferred, message = panel._activate_tracking_space(path)
            self.assertFalse(ok)
            self.assertFalse(deferred)
            self.assertIn("generated XR anchor", message)
        manager.set_tracking_space_prim_path.assert_not_called()
        manager.set_builtin_tracking_space.assert_not_called()

    async def test_use_default_preserves_custom_anchor_path(self) -> None:
        """Keep the reusable custom path while activating the built-in origin."""
        panel, manager, markers = self._make_panel()
        model = MagicMock()
        model.get_value_as_string.return_value = "/World/Anchor"
        panel._tracking_space_field = SimpleNamespace(model=model)
        panel._tracking_space_status = SimpleNamespace(text="", style={})
        panel._tracking_space_toggle_btn = SimpleNamespace(text="", tooltip="")
        panel._tracking_space_intended_active = True
        markers.has_active_markers = True
        manager.set_builtin_tracking_space.return_value = (True, "Tracking Space: /Teleop/Markers/TrackingOrigin")

        panel._sync_tracking_space_controls()
        self.assertEqual(panel._tracking_space_toggle_btn.text, "Use Default")
        panel._on_tracking_space_toggle()

        model.set_value.assert_not_called()
        manager.set_builtin_tracking_space.assert_called_once_with()
        self.assertFalse(panel._tracking_space_intended_active)
        self.assertEqual(panel._tracking_space_toggle_btn.text, "Set")

    async def test_deleting_custom_anchor_immediately_uses_default(self) -> None:
        """Clear the saved path and activate the built-in origin in one action."""
        panel, manager, markers = self._make_panel()
        model = MagicMock()
        model.get_value_as_string.return_value = ""
        panel._tracking_space_field = SimpleNamespace(model=model)
        panel._tracking_space_status = SimpleNamespace(text="", style={})
        panel._tracking_space_intended_active = True
        markers.has_active_markers = True
        manager.set_builtin_tracking_space.return_value = (True, "Tracking Space: /Teleop/Markers/TrackingOrigin")

        panel._on_tracking_space_deleted()

        model.set_value.assert_called_once_with("")
        manager.set_builtin_tracking_space.assert_called_once_with()
        self.assertFalse(panel._tracking_space_intended_active)

    async def test_connect_uses_complete_command_lifecycle(self) -> None:
        """Route desktop Connect through TeleopManager.execute_command."""
        panel, manager, markers = self._make_panel()
        manager.execute_command.return_value = (True, "Connected")

        with (
            patch("isaacsim.replicator.teleop.ui.session_panel.stage_utils.is_stage_set", return_value=True),
            patch("isaacsim.replicator.teleop.ui.session_panel.stage_utils.is_stage_loading", return_value=False),
        ):
            panel._on_connect()

        manager.execute_command.assert_called_once_with(TeleopCommand.CONNECT)
        manager.connect.assert_not_called()
        markers.ensure_marker.assert_not_called()

    async def test_panel_registers_for_live_status_updates(self) -> None:
        """Keep detailed connection and data-status reporting on the command path."""
        panel, manager, _markers = self._make_panel()

        manager.subscribe.assert_called_once_with("status", panel._on_session_status_changed)
        status_callback = manager.subscribe.call_args.args[1]
        status_callback("Connected (no data)")

        self.assertEqual(panel._status_label.text, "Connected (no data)")

    async def test_connect_surfaces_command_failure(self) -> None:
        """Display a command-level connection failure without duplicating lifecycle work."""
        panel, manager, _markers = self._make_panel()
        manager.execute_command.return_value = (False, "Connection failed")

        with (
            patch("isaacsim.replicator.teleop.ui.session_panel.stage_utils.is_stage_set", return_value=True),
            patch("isaacsim.replicator.teleop.ui.session_panel.stage_utils.is_stage_loading", return_value=False),
        ):
            panel._on_connect()

        self.assertEqual(panel._status_label.text, "Connection failed")

    async def test_disconnect_uses_complete_command_lifecycle(self) -> None:
        """Route desktop Disconnect through TeleopManager.execute_command."""
        panel, manager, markers = self._make_panel()
        manager.execute_command.return_value = (True, "Disconnected")

        panel._on_disconnect()

        manager.execute_command.assert_called_once_with(TeleopCommand.DISCONNECT)
        manager.disconnect.assert_not_called()
        manager.disable_tracking_space.assert_not_called()
        markers.remove_all_markers.assert_not_called()

    async def test_disabling_ui_input_retains_its_markers(self) -> None:
        """End UI input through the command lifecycle while retaining its marker prims."""
        panel, manager, markers = self._make_panel()
        manager.debug_tracking_enabled = True

        panel._on_manual_control_toggled(False)

        manager.execute_command.assert_called_once_with(TeleopCommand.DISCONNECT)
        manager.disable_tracking_space.assert_not_called()
        markers.remove_all_markers.assert_not_called()

    async def test_rejected_debug_enable_keeps_existing_markers(self) -> None:
        """An inactive UI input action leaves separately shown markers intact."""
        panel, manager, markers = self._make_panel()
        markers.has_active_markers = True

        panel._on_manual_control_toggled(False)

        markers.remove_all_markers.assert_not_called()

    async def test_debug_mode_cannot_start_after_timeline_play(self) -> None:
        """Reject late debug input while preserving the ability to switch an active input off."""
        panel, manager, markers = self._make_panel()
        panel._manual_enable_btn = SimpleNamespace(enabled=True)
        panel._connect_btn = SimpleNamespace(enabled=False)

        with patch("isaacsim.replicator.teleop.ui.session_panel.app_utils.is_stopped", return_value=False):
            panel._sync_ui()
            self.assertFalse(panel._manual_enable_btn.enabled)
            panel._on_manual_control_toggled(True)

            manager.set_debug_tracking.assert_not_called()
            markers.ensure_marker.assert_not_called()

            manager.debug_tracking_enabled = True
            panel._sync_ui()
            self.assertFalse(panel._connect_btn.enabled)
            self.assertEqual(panel._connect_btn.text, "Connect")
            self.assertTrue(panel._manual_enable_btn.enabled)
            self.assertEqual(panel._manual_enable_btn.text, "Disable")
            panel._on_manual_control_toggled(False)

        manager.execute_command.assert_called_once_with(TeleopCommand.DISCONNECT)
        markers.remove_all_markers.assert_not_called()

    async def test_connection_action_does_not_disable_manual_control(self) -> None:
        """Leave manual control active when the disabled Connect action is invoked."""
        panel, manager, _markers = self._make_panel()
        manager.debug_tracking_enabled = True
        panel._on_input_action()
        manager.execute_command.assert_not_called()
        manager.set_debug_tracking.assert_not_called()

    async def test_manual_control_cannot_enable_during_live_connection(self) -> None:
        """Keep live input and manual control mutually exclusive."""
        panel, manager, markers = self._make_panel()
        manager.is_connected = True
        panel._manual_enable_btn = SimpleNamespace(enabled=True)
        panel._connect_btn = SimpleNamespace(enabled=False)
        panel._sync_ui()
        self.assertFalse(panel._manual_enable_btn.enabled)
        self.assertEqual(panel._connect_btn.text, "Disconnect")
        self.assertTrue(panel._connect_btn.enabled)
        panel._on_manual_control_toggled(True)
        manager.set_debug_tracking.assert_not_called()
        markers.ensure_marker.assert_not_called()

    async def test_thumbstick_axes_are_independent(self) -> None:
        """Forward left/right X/Y input components without overwriting other axes."""
        panel, manager, _markers = self._make_panel()
        panel._set_thumbstick_value("left", "x", 0.25)
        panel._set_thumbstick_value("left", "y", -0.75)
        panel._set_thumbstick_value("right", "x", -0.5)
        panel._set_thumbstick_value("right", "y", 0.6)
        self.assertEqual(
            manager.set_debug_thumbstick.call_args_list,
            [call("left", x=0.25), call("left", y=-0.75), call("right", x=-0.5), call("right", y=0.6)],
        )

    async def test_controller_buttons_work_while_stopped_and_release_when_hidden(self) -> None:
        """Stage held buttons before Play and clear held buttons and axes when hiding controls."""
        panel, manager, _markers = self._make_panel()
        manager.debug_tracking_enabled = True
        with patch("isaacsim.replicator.teleop.ui.session_panel.app_utils.is_playing", return_value=False):
            panel._on_controller_button_held("right", "primary_click", True)
        manager.set_debug_button.assert_called_once_with("right", "primary_click", True)
        manager.set_debug_button.reset_mock()
        with patch("isaacsim.replicator.teleop.ui.session_panel.app_utils.is_playing", return_value=True):
            panel._on_controller_button_held("left", "primary_click", True)
            panel._on_controller_button_held("right", "secondary_click", True)
            panel._on_controller_button_held("right", "secondary_click", False)
        self.assertEqual(
            manager.set_debug_button.call_args_list,
            [
                call("left", "primary_click", True),
                call("right", "secondary_click", True),
                call("right", "secondary_click", False),
            ],
        )
        manager.clear_debug_movement.reset_mock()
        panel._on_manual_control_collapsed(True)
        manager.clear_debug_movement.assert_called_once_with()

    async def test_pause_clears_movement_inputs(self) -> None:
        """Release held movement controls when the timeline pauses."""
        panel, _manager, _markers = self._make_panel()
        with patch.object(panel, "clear_movement_inputs") as clear_movement, patch.object(panel, "_sync_ui") as sync_ui:
            panel._on_timeline_paused(None)
        clear_movement.assert_called_once_with()
        sync_ui.assert_called_once_with()
