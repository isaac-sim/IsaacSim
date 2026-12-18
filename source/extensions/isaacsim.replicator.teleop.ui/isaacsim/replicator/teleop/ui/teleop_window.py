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

"""Main Teleop window - composes independent panel modules."""

from __future__ import annotations

from pathlib import Path

import carb.eventdispatcher
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.teleop import (
    TeleopCommand,
    TeleopProfile,
    activate_pre_session_anchor,
    get_last_teleop_profile_path,
    load_teleop_profile_report,
    restore_pre_session_anchor,
    save_teleop_profile,
)
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime, acquire_interactive_runtime

from .floating_panel import FloatingPanel
from .grasp_panel import GraspPanel
from .ik_panel import IKPanel
from .locomotion_panel import LocomotionPanel
from .session_panel import SessionPanel
from .teleop_profile_panel import TeleopProfilePanel
from .ui_helpers import NAV_BUTTON_STYLE
from .visual_cues_panel import VisualCuesPanel

_VIEW_DETAILS = {
    "session": ("Session", "Load a profile, connect VR, and configure display and input space."),
    "controllers": ("Controllers", "Configure independent pose, joint, grasp, and base controllers."),
}


class TeleopWindow(ui.Window):
    """Main window for the Teleop UI extension.

    Composes seven panels: Profiles, Session, Floating, IK, Grasp, Locomotion, Visual Cues.
    The Profiles panel manages unified teleop profile save/load/validate; all
    other panels are independent — only the :class:`TeleopManager` is shared.

    Recording and replay live in the standalone
    ``isaacsim.replicator.episode_recorder.ui`` extension
    (*Tools > Replicator > Episode Recorder*). While :class:`TeleopManager` is
    alive, teleop controller / head-pose channels are attached to any session
    opened from that window via the session-injector hook registered by
    :func:`install_teleop_session_injector
    <isaacsim.replicator.teleop.install_teleop_session_injector>`.

    Args:
        title: Window title.
    """

    def __init__(self, title: str) -> None:
        super().__init__(title, width=760, height=820, dockPreference=ui.DockPreference.MAIN)
        self.deferred_dock_in("Property", ui.DockPolicy.DO_NOTHING)

        self._runtime = acquire_interactive_runtime()
        self._pre_session_anchor_active = activate_pre_session_anchor()
        self._teleop_manager = self._runtime.manager
        self._markers_manager = self._runtime.markers
        self._visual_cues_manager = self._runtime.visual_cues
        self._floating_controller = self._runtime.floating
        self._ik_controller = self._runtime.ik
        self._grasp_controller = self._runtime.grasp
        self._locomotion_controller = self._runtime.locomotion
        self._destroyed = False

        self._collapsed_states: dict[str, bool] = {
            "Profiles": False,
            "Session": False,
            "Floating Controller": True,
            "IK Controller": True,
            "Grasp Controller": True,
            "Locomotion": True,
            "Visual Cues": True,
            "Floating Controller:left": False,
            "Floating Controller:right": False,
            "IK Controller:left": False,
            "IK Controller:right": False,
            "Grasp Controller:left": False,
            "Grasp Controller:right": False,
        }
        self._active_view = "session"
        self._view_frames: dict[str, ui.Frame] = {}
        self._view_buttons: dict[str, ui.Button] = {}
        self._last_profile_path = get_last_teleop_profile_path()
        self._sub_shutdown = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_POST_QUIT,
            on_event=self._on_editor_quit_event,
            observer_name="isaacsim.replicator.teleop.ui._on_editor_quit_event",
            order=0,
        )
        self._teleop_profile_panel = TeleopProfilePanel(
            collect_profile=self.collect_teleop_profile,
            apply_profile=self.apply_teleop_profile,
            collapsed_states=self._collapsed_states,
        )
        # Panels are built with edits suppressed so widget creation never reaches the controllers;
        # they publish to the shared runtime once enable_profile_edits() runs below.
        shared = {"runtime": self._runtime, "rendering_profile": True}
        self._session_panel = SessionPanel(
            self._teleop_manager, self._markers_manager, self._collapsed_states, profile_section="session", **shared
        )
        self._floating_panel = FloatingPanel(
            self._floating_controller,
            self._teleop_manager,
            self._collapsed_states,
            profile_section="floating",
            **shared,
        )
        # The solver's own reachability flag is a tracking-error threshold on
        # three of the four backends, so it is not routed into the panel as a
        # verdict. The IK panel classifies the arm itself and keeps the flag as
        # labelled evidence beside the verdict it did reach.
        self._ik_panel = IKPanel(
            self._ik_controller, self._teleop_manager, self._collapsed_states, profile_section="ik", **shared
        )
        self._grasp_panel = GraspPanel(
            self._grasp_controller, self._teleop_manager, self._collapsed_states, profile_section="grasp", **shared
        )
        self._locomotion_panel = LocomotionPanel(
            self._locomotion_controller,
            self._teleop_manager,
            self._collapsed_states,
            profile_section="locomotion",
            **shared,
        )
        self._visual_cues_panel = VisualCuesPanel(
            self._visual_cues_manager,
            self._teleop_manager,
            self._collapsed_states,
            profile_section="visual_cues",
            **shared,
        )

        self._detach_stage = self._teleop_manager.subscribe("stage_cleanup", self._on_stage_cleanup_completed)
        self._detach_command = self._teleop_manager.subscribe("command", self._on_command_executed)
        self._profile_panels = {
            "session": self._session_panel,
            "floating": self._floating_panel,
            "ik": self._ik_panel,
            "grasp": self._grasp_panel,
            "locomotion": self._locomotion_panel,
            "visual_cues": self._visual_cues_panel,
        }
        self._build_window_ui()
        for panel in self._profile_panels.values():
            panel.enable_profile_edits()
        self._detach_profile = self._runtime.subscribe(self._render_profile)
        self._render_profile()

    @property
    def runtime(self) -> InteractiveTeleopRuntime:
        """Core service shared with other views and setup callers."""
        return self._runtime

    def _render_profile(self) -> None:
        if self._destroyed:
            return
        profile = self._runtime.capture_profile()
        for name, panel in self._profile_panels.items():
            if not panel._profile_edit_depth:
                panel.render_profile(getattr(profile, name))

    def _on_stage_cleanup_completed(self) -> None:
        """Reset panel state after TeleopManager releases stage-bound resources.

        Preserve the user's configured profile state, but clear stage-bound runtime state.
        """
        self._save_last_profile(refresh_profile_list=False)
        self._teleop_profile_panel.on_stage_closed()
        self._session_panel.on_stage_closed()
        self._floating_panel.on_stage_closed()
        self._ik_panel.on_stage_closed()
        self._locomotion_panel.on_stage_closed()
        self._grasp_panel.on_stage_closed()
        self._visual_cues_panel.on_stage_closed()

    def _on_editor_quit_event(self, _event: object) -> None:
        """Save the current teleop profile on app quit.

        Args:
            _event: App quit event payload.
        """
        self._save_last_profile()

    def _on_command_executed(self, command: TeleopCommand, success: bool, message: str) -> None:
        """Sync panel UIs after a teleop command execution.

        Keeps the desktop UI consistent for both its own buttons and commands
        from external sources such as the VR headset overlay.

        Args:
            command: Command that was executed.
            success: Whether the command succeeded.
            message: Result message from the command bus.
        """
        self._session_panel.sync_from_command(command, success, message)

    def collect_teleop_profile(self) -> TeleopProfile:
        """Capture the core profile independently of widget state."""
        return self._runtime.capture_profile()

    def apply_teleop_profile(self, profile: TeleopProfile) -> tuple[bool, str]:
        """Apply configuration through the core service and refresh its views."""
        return self._runtime.apply_profile(profile)

    def destroy(self) -> None:
        """Full teardown - session, controllers, markers, and subscriptions.

        Controllers and connection belong to the core extension and outlive views.
        """
        if self._destroyed:
            return
        self._save_last_profile()
        self._destroyed = True
        self._detach_profile()
        self._detach_stage()
        self._detach_command()
        self._sub_shutdown = None
        self._visual_cues_panel.destroy()
        self._teleop_profile_panel.destroy()
        self._session_panel.destroy()
        self._floating_panel.destroy()
        self._ik_panel.destroy()
        self._grasp_panel.destroy()
        self._locomotion_panel.destroy()
        self._teleop_manager = None
        self._markers_manager = None
        self._visual_cues_manager = None
        self._floating_controller = None
        self._ik_controller = None
        self._grasp_controller = None
        self._locomotion_controller = None
        if self._pre_session_anchor_active:
            self._pre_session_anchor_active = False
            restore_pre_session_anchor()
        super().destroy()

    def _save_last_profile(self, *, refresh_profile_list: bool = True) -> None:
        """Persist the current window state to the extension-managed last profile file.

        Args:
            refresh_profile_list: Refresh profile selection after a successful save.
        """
        if not self._last_profile_path:
            return
        if Path(self._last_profile_path).exists():
            report = load_teleop_profile_report(self._last_profile_path)
            if report.profile is None:
                carb.log_warn(
                    f"Preserving incompatible Teleop autosave '{self._last_profile_path}'. "
                    "Update it manually to schema 2 before loading or replacing it. "
                    + "; ".join(str(issue) for issue in report.issues)
                )
                return
        ok, _message = save_teleop_profile(self._last_profile_path, self.collect_teleop_profile())
        if ok and refresh_profile_list:
            self._teleop_profile_panel.remember_last_profile(self._last_profile_path)

    def _build_window_ui(self) -> None:
        """Build the Session page and vertically expandable controller panels."""
        with self.frame, ui.VStack(spacing=8, style=get_style()):
            with ui.HStack(spacing=4, height=30):
                for view, (title, detail) in _VIEW_DETAILS.items():
                    self._view_buttons[view] = ui.Button(
                        title,
                        style=NAV_BUTTON_STYLE,
                        tooltip=detail,
                        clicked_fn=lambda selected=view: self._select_view(selected),
                    )
            with (
                ui.ScrollingFrame(
                    vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED,
                    horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                ),
                ui.VStack(spacing=8, height=0),
            ):
                frame = ui.Frame(height=0, visible=False)
                self._view_frames["session"] = frame
                with frame, ui.VStack(spacing=8, height=0):
                    self._session_panel.build_connection_controls()
                    self._teleop_profile_panel.build()
                    self._session_panel.build(
                        include_connection_controls=False,
                        build_visual_cues=self._visual_cues_panel.build,
                    )
                frame = ui.Frame(height=0, visible=False)
                self._view_frames["controllers"] = frame
                with frame, ui.VStack(spacing=8, height=0):
                    for panel in (
                        self._floating_panel,
                        self._ik_panel,
                        self._grasp_panel,
                        self._locomotion_panel,
                    ):
                        panel.build()
        self._refresh_navigation()

    def _select_view(self, view: str) -> None:
        """Show a panel page without changing the session or controller state.

        Args:
            view: Page identifier from the window's navigation.

        Raises:
            ValueError: If the page is unknown.
        """
        if view not in _VIEW_DETAILS:
            raise ValueError(f"Unknown teleop page: {view}")
        if view != "session":
            self._session_panel.clear_movement_inputs()
        self._active_view = view
        self._refresh_navigation()

    def _refresh_navigation(self) -> None:
        """Update top-level page visibility and selected buttons."""
        self._ik_panel.set_diagnostics_visible(self._active_view == "controllers")
        for view, frame in self._view_frames.items():
            frame.visible = view == self._active_view
        for view, button in self._view_buttons.items():
            button.selected = view == self._active_view
