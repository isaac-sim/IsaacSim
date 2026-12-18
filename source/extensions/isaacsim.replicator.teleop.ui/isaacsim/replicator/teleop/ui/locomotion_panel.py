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

"""Locomotion panel - kinematic base movement via VR thumbstick input.

Controls:
- Base prim path for the kinematic base/root prim to move
- Slide step for left-thumbstick translation and right-button vertical motion
- Turn step for right-thumbstick yaw
- Enable / Disable toggle (becomes active on Play)
"""

from __future__ import annotations

import carb.eventdispatcher
import carb.settings
import omni.timeline
import omni.ui as ui
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.teleop import LocomotionProfile, TeleopManager
from isaacsim.replicator.teleop.controllers import LocomotionController, LocomotionDriveMode
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime
from omni.kit.window.property.templates import LABEL_WIDTH

from .controller_guide import build_controller_guide
from .profile_binding import ProfilePanelMixin, profile_edit
from .ui_helpers import (
    CLR_DIM,
    CLR_GREEN,
    CLR_RED,
    CLR_YELLOW,
    INDENT,
    ROW_HEIGHT,
    ROW_SPACING,
    SECTION_SPACING,
    STATUS_HEIGHT,
    build_prim_path_row,
)
from .ui_helpers import set_status as _set_status_base

_PANEL_NAME = "Locomotion"


def set_status(label: ui.Label | None, text: str, color: int = CLR_DIM, emit_terminal: bool = False) -> None:
    """Set the status label text and color for this panel.

    Args:
        label: Label widget to update.
        text: Status text to display.
        color: Label text color.
        emit_terminal: Whether to print the status change to the terminal.
    """
    _set_status_base(label, text, color, source=_PANEL_NAME, emit_terminal=emit_terminal)


_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.teleop/locomotion"

_DRIVE_MODES = (LocomotionDriveMode.AUTO, LocomotionDriveMode.TELEPORT, LocomotionDriveMode.VELOCITY)
_DRIVE_MODE_LABELS = ("Auto", "Teleport (kinematic)", "Velocity (physics)")


class LocomotionPanel(ProfilePanelMixin):
    """Panel for kinematic slide locomotion via VR controller input.

    Args:
        locomotion_controller: Controller backing locomotion tracking.
        teleop_manager: Shared teleop manager for locomotion state.
        collapsed_states: Mutable panel collapsed-state cache.
        runtime: Shared runtime whose profile edits are published, or None for a standalone panel.
        profile_section: Name of this panel's section in the teleop profile.
        rendering_profile: Suppress widget edits until :meth:`enable_profile_edits`.
    """

    def __init__(
        self,
        locomotion_controller: LocomotionController,
        teleop_manager: TeleopManager,
        collapsed_states: dict,
        *,
        runtime: InteractiveTeleopRuntime | None = None,
        profile_section: str = "",
        rendering_profile: bool = False,
    ) -> None:
        self._init_profile_panel(runtime, profile_section, rendering_profile)
        self._loco = locomotion_controller
        self._tm = teleop_manager
        self._collapsed = collapsed_states
        self._settings = carb.settings.get_settings()

        self._path_field: ui.StringField | None = None
        self._plus_btn: ui.Button | None = None
        self._del_btn: ui.Button | None = None
        self._configure_btn: ui.Button | None = None
        self._enable_btn: ui.Button | None = None
        self._clear_btn: ui.Button | None = None
        self._status_label: ui.Label | None = None
        self._drive_mode_combo: ui.ComboBox | None = None
        self._linear_speed_slider: ui.FloatDrag | None = None
        self._angular_speed_slider: ui.FloatDrag | None = None
        self._configured: bool = False
        self._desired_enabled: bool = False
        self._is_playing: bool = False
        event_dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._timeline_play_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_PLAY,
            on_event=self._on_timeline_play,
            observer_name="LocomotionPanel._on_timeline_play",
        )
        self._timeline_stop_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_STOP,
            on_event=self._on_timeline_stop,
            observer_name="LocomotionPanel._on_timeline_stop",
        )

        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/path", "")

    def _save(self, key: str, value: object) -> None:
        path = f"{_SETTINGS_PREFIX}/{key}"
        if isinstance(value, str):
            self._settings.set_string(path, value)

    def _load_str(self, key: str) -> str:
        return self._settings.get_as_string(f"{_SETTINGS_PREFIX}/{key}") or ""

    def build(self) -> None:
        """Build the locomotion panel UI."""
        base_path_tooltip = (
            "Base or tracking-origin prim moved by Locomotion. Use a transformable prim for Teleport, "
            "or an enabled dynamic body or free articulation root for Velocity."
        )
        drive_mode_tooltip = (
            "How the base is moved. Auto picks Velocity for an eligible dynamic body or free articulation root and "
            "Teleport otherwise. Teleport writes the world pose kinematically and carries parented children even "
            "when they are not physically jointed. Velocity commands a physics velocity on the base rigid body, "
            "producing real contacts; only physically jointed payloads follow, and a plain Xform or kinematic body "
            "cannot be velocity-driven. An explicit incompatible Velocity request is refused; choose Teleport "
            "or configure a dynamic base or free articulation root. Neither mode simulates wheel actuation."
        )
        linear_speed_tooltip = (
            "Maximum base linear speed (m/s) at full input in either drive mode. Applies to forward/backward and "
            "left/right slide, plus vertical motion from the right face buttons."
        )
        angular_speed_tooltip = "Maximum base yaw rate (rad/s) at full right-thumbstick yaw input in either drive mode."
        enable_tooltip = (
            "Enable or disable slide locomotion for the next Play session. During Play, enabled locomotion reads "
            "the left thumbstick for slide motion, the right thumbstick for turn, and the right face buttons for "
            "vertical movement. Press the left primary face button (`X` on Meta-style controllers) to toggle "
            "Carry Tracking Space. When enabled, locomotion also moves the Session panel's Tracking Space prim "
            "with the base, including turn rotation around the base pivot. Custom anchors must already have a "
            "writable translate/orient/scale xform stack; Teleop never rewrites one automatically. The current "
            "toggle state is printed to the terminal."
        )
        clear_tooltip = "Clear the configured locomotion state and keep the saved base path."

        frame = ui.CollapsableFrame(
            _PANEL_NAME,
            height=0,
            collapsed=self._collapsed.get(_PANEL_NAME, True),
            style=get_style(),
        )
        with frame:
            frame.set_collapsed_changed_fn(lambda c, k=_PANEL_NAME: self._collapsed.__setitem__(k, c))
            with ui.VStack(spacing=SECTION_SPACING):
                build_controller_guide("base")
                path_btns = {}
                self._path_field = build_prim_path_row(
                    "Prim Path:",
                    tooltip=base_path_tooltip,
                    on_apply_clicked=self._on_configure,
                    apply_tooltip="Validate and apply the locomotion base prim path",
                    buttons_out=path_btns,
                )
                self._path_field.tooltip = base_path_tooltip
                self._configure_btn = path_btns.get("apply")
                self._plus_btn = path_btns.get("plus")
                self._del_btn = path_btns.get("delete")

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Drive Mode:", width=LABEL_WIDTH, tooltip=drive_mode_tooltip)
                    self._drive_mode_combo = ui.ComboBox(
                        _DRIVE_MODES.index(self._loco.drive_mode),
                        *_DRIVE_MODE_LABELS,
                        width=ui.Fraction(1),
                        tooltip=drive_mode_tooltip,
                    )
                    self._drive_mode_combo.model.add_item_changed_fn(
                        lambda m, _i: self._on_drive_mode_changed(m.get_item_value_model().as_int)
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Lin Speed:", width=LABEL_WIDTH, tooltip=linear_speed_tooltip)
                    self._linear_speed_slider = ui.FloatDrag(
                        min=0.0,
                        max=5.0,
                        step=0.05,
                        width=ui.Fraction(1),
                        tooltip=linear_speed_tooltip,
                    )
                    self._linear_speed_slider.model.set_value(self._loco.linear_speed)
                    self._linear_speed_slider.model.add_value_changed_fn(
                        lambda m: self._on_numeric_changed("linear_speed", m.get_value_as_float())
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Ang Speed:", width=LABEL_WIDTH, tooltip=angular_speed_tooltip)
                    self._angular_speed_slider = ui.FloatDrag(
                        min=0.0,
                        max=5.0,
                        step=0.05,
                        width=ui.Fraction(1),
                        tooltip=angular_speed_tooltip,
                    )
                    self._angular_speed_slider.model.set_value(self._loco.angular_speed)
                    self._angular_speed_slider.model.add_value_changed_fn(
                        lambda m: self._on_numeric_changed("angular_speed", m.get_value_as_float())
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._enable_btn = ui.Button(
                        "Enable",
                        width=55,
                        clicked_fn=self._on_toggle,
                        tooltip=enable_tooltip,
                        enabled=False,
                    )
                    self._clear_btn = ui.Button(
                        "Clear",
                        width=45,
                        clicked_fn=self._on_clear,
                        tooltip=clear_tooltip,
                        enabled=False,
                    )
                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._status_label = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

    # ------------------------------------------------------------------
    # Timeline-driven UI locking
    # ------------------------------------------------------------------

    def _on_timeline_play(self, _event: object) -> None:
        self._is_playing = True
        self._sync_controls()
        if self._loco.is_running:
            self._tm.set_locomotion_tracking(True)
            set_status(self._status_label, "Active", CLR_GREEN, emit_terminal=True)

    def _on_timeline_stop(self, _event: object) -> None:
        self._is_playing = False
        self._sync_controls()
        if self._configured:
            set_status(self._status_label, "Standby", CLR_YELLOW, emit_terminal=True)
        else:
            set_status(self._status_label, "", CLR_DIM)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_drive_mode_changed(self, index: int) -> None:
        """Apply the selected drive mode to the controller.

        Args:
            index: Selected combo item index into ``_DRIVE_MODES``.
        """
        index = max(0, min(index, len(_DRIVE_MODES) - 1))
        self._loco.set_drive_mode(_DRIVE_MODES[index])

    @profile_edit
    def _on_configure(self) -> None:
        """Validate the base path and transitions to configured state."""
        if self._is_playing:
            return
        path = self._path_field.model.get_value_as_string() if self._path_field else ""
        self._save("path", path)

        if self._configured:
            set_status(self._status_label, "Configured - press Clear to reconfigure", CLR_YELLOW)
            self._sync_controls()
            return

        if not path:
            self._configured = False
            set_status(self._status_label, "Set path first", CLR_DIM)
            self._sync_controls()
            return

        self._loco.set_prim_path(path)
        ok, msg = self._loco.validate()
        if ok:
            self._configured = True
            set_status(self._status_label, f"Configured - {msg}", CLR_YELLOW, emit_terminal=True)
        else:
            self._configured = False
            set_status(self._status_label, msg, CLR_RED, emit_terminal=True)
        self._sync_controls()

    @profile_edit
    def _on_toggle(self) -> None:
        """Enable or disables locomotion for the next Play session."""
        if self._is_playing:
            return
        if self._desired_enabled:
            self._desired_enabled = False
            self._loco.disable()
            self._tm.set_locomotion_tracking(False)
            set_status(self._status_label, "Disabled", CLR_YELLOW, emit_terminal=True)
        else:
            if not self._configured:
                set_status(self._status_label, "Apply first", CLR_YELLOW)
                self._sync_controls()
                return
            path = self._path_field.model.get_value_as_string() if self._path_field else ""
            self._loco.set_prim_path(path)
            ok, msg = self._loco.enable()
            if ok:
                self._desired_enabled = True
                set_status(self._status_label, "Standby", CLR_YELLOW, emit_terminal=True)
            else:
                self._desired_enabled = False
                self._configured = False
                set_status(self._status_label, msg, CLR_RED, emit_terminal=True)

        self._sync_controls()

    @profile_edit
    def _on_clear(self) -> None:
        """Clear the configured locomotion state (path is preserved)."""
        if self._is_playing:
            return
        self._loco.disable()
        self._tm.set_locomotion_tracking(False)
        self._configured = False
        self._desired_enabled = False
        self._sync_controls()
        set_status(self._status_label, "Cleared", CLR_DIM, emit_terminal=True)

    def _sync_controls(self) -> None:
        path_editable = (not self._is_playing) and (not self._configured)
        for widget in (self._path_field, self._plus_btn, self._del_btn, self._configure_btn, self._drive_mode_combo):
            if widget:
                widget.enabled = path_editable
        if self._enable_btn:
            self._enable_btn.enabled = (not self._is_playing) and (self._configured or self._desired_enabled)
            self._enable_btn.text = "Disable" if self._desired_enabled else "Enable"
        if self._clear_btn:
            self._clear_btn.enabled = (not self._is_playing) and self._configured

    @profile_edit
    def _on_numeric_changed(self, name: str, value: float) -> None:
        getattr(self._loco, f"set_{name}")(value)

    def collect_profile(self) -> LocomotionProfile:
        """Collect the current locomotion-controller state into a teleop profile section.

        Returns:
            Locomotion profile section.
        """
        path = self._path_field.model.get_value_as_string() if self._path_field else ""
        settings = {
            "prim_path": path,
            "drive_mode": self._loco.drive_mode.value,
            "linear_speed": self._loco.linear_speed,
            "angular_speed": self._loco.angular_speed,
        }
        return LocomotionProfile(
            enabled=self._desired_enabled,
            settings=settings,
        )

    def render_profile(self, profile: LocomotionProfile) -> None:
        """Refresh this view from the shared core profile."""
        with self._rendering():
            self._desired_enabled = profile.enabled
            self._configured = self._runtime.locomotion_configured
            self._path_field.model.set_value(profile.settings.get("prim_path", ""))
            self._drive_mode_combo.model.get_item_value_model().set_value(_DRIVE_MODES.index(self._loco.drive_mode))
            for key in ("linear_speed", "angular_speed"):
                getattr(self, f"_{key}_slider").model.set_value(getattr(self._loco, key))
            self._sync_controls()

    def reset_ui(self) -> None:
        """Reset all UI widgets to idle state (e.g. after stage close)."""
        self._is_playing = False
        self._configured = False
        self._desired_enabled = False
        self._sync_controls()
        if self._status_label:
            set_status(self._status_label, "", CLR_DIM)

    def on_stage_closed(self) -> None:
        """Clear stage-bound runtime state while preserving the configured profile in the UI."""
        self._is_playing = False
        self._configured = False
        self._sync_controls()
        if self._status_label:
            path = self._path_field.model.get_value_as_string().strip() if self._path_field else ""
            if path or self._desired_enabled:
                set_status(self._status_label, "Configuration retained - apply after opening a stage.", CLR_YELLOW)
            else:
                set_status(self._status_label, "", CLR_DIM)

    def destroy(self) -> None:
        """Release the timeline subscriptions."""
        self._timeline_play_sub = None
        self._timeline_stop_sub = None
