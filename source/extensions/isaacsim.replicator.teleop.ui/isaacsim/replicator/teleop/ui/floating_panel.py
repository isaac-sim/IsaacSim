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

"""Floating controller panel for rigid-body velocity teleop.

Provides per-side (left/right) controls:
- Prim path (auto-validates on change)
- Target local rotation offsets
- PD gain tuning (editable during Play for live tuning)
- Enable / Disable button

During Play the prim-path controls are locked, while target rotation offsets and PD gains stay live-editable. The controller
activates automatically on Play and deactivates on Stop.
"""

from __future__ import annotations

import carb.eventdispatcher
import carb.settings
import omni.timeline
import omni.ui as ui
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.teleop import (
    BimanualControllerProfile,
    ControllerSideProfile,
    FloatingRigidBodyController,
    TeleopManager,
)
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime

from .controller_guide import build_controller_guide
from .profile_binding import profile_edit, profile_values
from .side_controller_panel import SideControllerPanel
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

_PANEL_NAME = "Floating Controller"
_LOG_NAMESPACE = "Floating"


def set_status(
    label: ui.Label | None,
    text: str,
    color: int = CLR_DIM,
    emit_terminal: bool = False,
    side: str | None = None,
) -> None:
    """Set the status label text and color for this panel.

    Args:
        label: Label widget to update.
        text: Status text to display.
        color: Label text color.
        emit_terminal: Whether to print the status change to the terminal.
        side: Optional controller side for terminal log tagging.
    """
    _set_status_base(label, text, color, source=_LOG_NAMESPACE, emit_terminal=emit_terminal, side=side)


_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.teleop/floating"


class FloatingPanel(SideControllerPanel):
    """Floating controller panel with per-side path, gains, and enable/disable.

    Args:
        floating_controller: Controller backing floating rigid-body tracking.
        teleop_manager: Shared teleop manager for controller assignment state.
        collapsed_states: Mutable panel collapsed-state cache.
        runtime: Shared runtime whose profile edits are published, or None for a standalone panel.
        profile_section: Name of this panel's section in the teleop profile.
        rendering_profile: Suppress widget edits until :meth:`enable_profile_edits`.
    """

    _SETTINGS_PREFIX = _SETTINGS_PREFIX
    _ROTATION_PREFIX = "target_rot"

    def __init__(
        self,
        floating_controller: FloatingRigidBodyController,
        teleop_manager: TeleopManager,
        collapsed_states: dict,
        *,
        runtime: InteractiveTeleopRuntime | None = None,
        profile_section: str = "",
        rendering_profile: bool = False,
    ) -> None:
        self._init_profile_panel(runtime, profile_section, rendering_profile)
        self._fc = floating_controller
        self._tm = teleop_manager
        self._collapsed = collapsed_states
        self._settings = carb.settings.get_settings()

        self._widgets: dict[str, dict] = {"left": {}, "right": {}}
        self._configured: dict[str, bool] = {"left": False, "right": False}
        self._absolute_rotation = dict.fromkeys(("left", "right"), False)
        self._desired_enabled: dict[str, bool] = {"left": False, "right": False}
        self._is_playing: bool = False
        event_dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._timeline_play_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_PLAY,
            on_event=self._on_timeline_play,
            observer_name="FloatingPanel._on_timeline_play",
        )
        self._timeline_stop_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_STOP,
            on_event=self._on_timeline_stop,
            observer_name="FloatingPanel._on_timeline_stop",
        )

        # Register persistent setting defaults
        for side in ("left", "right"):
            self._register_setting_defaults(side)

    @property
    def _controller(self) -> FloatingRigidBodyController:
        return self._fc

    def _set_rotation_offsets(self, side: str, x_deg: float, y_deg: float, z_deg: float) -> None:
        self._fc.set_target_rotation_offsets(side, x_deg, y_deg, z_deg)

    # ------------------------------------------------------------------
    # Build
    # ------------------------------------------------------------------

    def build(self) -> None:
        """Build the floating controller panel UI."""
        frame = ui.CollapsableFrame(
            _PANEL_NAME, height=0, collapsed=self._collapsed.get(_PANEL_NAME, True), style=get_style()
        )
        with frame:
            frame.set_collapsed_changed_fn(lambda c, k=_PANEL_NAME: self._collapsed.__setitem__(k, c))
            with ui.VStack(spacing=0):
                build_controller_guide("floating")
                self._build_side("left")
                self._build_side("right")

    def _build_side(self, side: str) -> None:
        w = self._widgets[side]
        side_key = f"{_PANEL_NAME}:{side}"
        with ui.CollapsableFrame(
            f"{side.capitalize()}",
            height=0,
            collapsed=self._collapsed.get(side_key, True),
            style=get_style(),
        ) as side_frame:
            side_frame.set_collapsed_changed_fn(lambda c, k=side_key: self._collapsed.__setitem__(k, c))
            with ui.VStack(spacing=SECTION_SPACING):
                path_btns = {}
                w["path"] = build_prim_path_row(
                    "Prim Path:",
                    on_apply_clicked=lambda s=side: self._on_path_changed(s),
                    apply_tooltip="Validate and apply this floating rigid-body prim path",
                    buttons_out=path_btns,
                )
                w["configure_btn"] = path_btns.get("apply")
                w["plus_btn"] = path_btns.get("plus")
                w["del_btn"] = path_btns.get("delete")

                self._build_offset_rows(
                    side,
                    "Target Rot:",
                    "Additional local rotation offset for the selected rigid body target.\n"
                    "Offsets are composed in local X -> Y -> Z order.\n"
                    "Live-editable during Play.",
                )

                # PD gains
                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Pos:", width=30, tooltip="Position PD gains")
                    ui.Label("Kp:", width=20)
                    w["kp"] = ui.FloatDrag(width=65, min=0.1, max=10000.0, step=1.0)
                    w["kp"].model.set_value(15.0)
                    w["kp"].model.add_value_changed_fn(lambda _m, s=side: self._push_gains(s))
                    ui.Label("Kd:", width=20)
                    w["kd"] = ui.FloatDrag(width=65, min=0.0, max=1000.0, step=1.0)
                    w["kd"].model.set_value(0.5)
                    w["kd"].model.add_value_changed_fn(lambda _m, s=side: self._push_gains(s))

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Rot:", width=30, tooltip="Orientation PD gains")
                    ui.Label("Kp:", width=20)
                    w["rkp"] = ui.FloatDrag(width=65, min=0.1, max=10000.0, step=1.0)
                    w["rkp"].model.set_value(15.0)
                    w["rkp"].model.add_value_changed_fn(lambda _m, s=side: self._push_gains(s))
                    ui.Label("Kd:", width=20)
                    w["rkd"] = ui.FloatDrag(width=65, min=0.0, max=1000.0, step=1.0)
                    w["rkd"].model.set_value(0.2)
                    w["rkd"].model.add_value_changed_fn(lambda _m, s=side: self._push_gains(s))

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    w["enable_btn"] = ui.Button(
                        "Enable",
                        width=55,
                        clicked_fn=lambda s=side: self._on_toggle(s),
                        tooltip="Enable or disable floating rigid-body velocity tracking for this side",
                        enabled=False,
                    )
                    w["clear_btn"] = ui.Button(
                        "Clear",
                        width=45,
                        clicked_fn=lambda s=side: self._on_clear(s),
                        tooltip="Destroy controller resources (prim path is preserved)",
                        enabled=False,
                    )
                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    w["status"] = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

    @profile_values
    def _apply_config_to_side(self, side: str, cfg: dict) -> None:
        w = self._widgets[side]

        prim_path = str(cfg.get("prim_path", ""))
        path_field = w.get("path")
        if path_field:
            path_field.model.set_value(prim_path)
            self._save(side, "path", prim_path)
            if not self._rendering_profile:
                self._fc.set_prim_path(side, prim_path)

        for key, widget_key in (
            ("pos_kp", "kp"),
            ("pos_kd", "kd"),
            ("orient_kp", "rkp"),
            ("orient_kd", "rkd"),
        ):
            if key in cfg:
                widget = w.get(widget_key)
                if widget:
                    widget.model.set_value(float(cfg[key]))

        self._hydrate_offsets(side, cfg)
        self._absolute_rotation[side] = bool(cfg.get("absolute_target_rotation", False))
        if not self._rendering_profile:
            self._fc.set_absolute_target_rotation(side, self._absolute_rotation[side])
        self._apply_position_offsets(side)
        self._apply_rotation_offsets(side)
        self._push_gains(side)
        self._sync_side_controls(side)

    def _collect_side_settings(self, side: str) -> dict:
        w = self._widgets[side]
        settings: dict = {}
        path_field = w.get("path")
        if path_field:
            settings["prim_path"] = path_field.model.get_value_as_string()
        kp, kd, rkp, rkd = self._read_gains(side)
        settings["pos_kp"] = kp
        settings["pos_kd"] = kd
        settings["orient_kp"] = rkp
        settings["orient_kd"] = rkd
        settings.update(self._collect_offset_settings(side))
        settings["absolute_target_rotation"] = self._absolute_rotation[side]
        return settings

    def collect_profile(self) -> BimanualControllerProfile:
        """Collect the current floating-controller state into a teleop profile section.

        Returns:
            Floating-controller profile section.
        """
        return BimanualControllerProfile(
            left=ControllerSideProfile(
                enabled=self._desired_enabled["left"],
                settings=self._collect_side_settings("left"),
            ),
            right=ControllerSideProfile(
                enabled=self._desired_enabled["right"],
                settings=self._collect_side_settings("right"),
            ),
        )

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _read_gains(self, side: str) -> tuple[float, float, float, float]:
        w = self._widgets[side]
        kp = w["kp"].model.get_value_as_float() if w.get("kp") else 15.0
        kd = w["kd"].model.get_value_as_float() if w.get("kd") else 0.5
        rkp = w["rkp"].model.get_value_as_float() if w.get("rkp") else 15.0
        rkd = w["rkd"].model.get_value_as_float() if w.get("rkd") else 0.2
        return kp, kd, rkp, rkd

    @profile_edit
    def _push_gains(self, side: str) -> None:
        kp, kd, rkp, rkd = self._read_gains(side)
        self._fc.set_gains(kp, kd, rkp, rkd, side=side)

    # ------------------------------------------------------------------
    # Timeline-driven UI locking
    # ------------------------------------------------------------------

    def _on_timeline_play(self, _event: object) -> None:
        self._is_playing = True
        for side in ("left", "right"):
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if self._fc.is_running(side):
                set_status(status, "Active", CLR_GREEN, emit_terminal=True, side=side)
            elif self._desired_enabled[side] and self._fc.is_configured(side):
                set_status(
                    status,
                    "Standby: stop, enable input in Session, then Play",
                    CLR_YELLOW,
                    emit_terminal=True,
                    side=side,
                )

    def _on_timeline_stop(self, _event: object) -> None:
        self._is_playing = False
        for side in ("left", "right"):
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if self._fc.is_configured(side):
                set_status(status, "Standby", CLR_YELLOW, emit_terminal=True, side=side)
            else:
                set_status(status, "", CLR_DIM)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_path_changed(self, side: str) -> None:
        """Auto-validate when the prim path field changes and destroy stale controller state.

        Args:
            side: Controller side whose path changed.
        """
        if self._is_playing:
            return
        path = self._get_path(side)
        status = self._get_field(side, "status")
        self._save(side, "path", path)

        if self._configured[side]:
            set_status(status, "Configured - press Clear to reconfigure", CLR_YELLOW)
            self._sync_side_controls(side)
            return

        if not path:
            self._fc.destroy(side)
            self._configured[side] = False
            set_status(status, "Set path first", CLR_DIM)
            self._sync_side_controls(side)
            return

        self._fc.set_prim_path(side, path)
        valid, msg = self._fc.validate(side)
        if valid:
            self._configured[side] = True
            set_status(status, f"Configured - {msg}", CLR_YELLOW, emit_terminal=True, side=side)
        else:
            self._configured[side] = False
            set_status(status, f"Apply failed - {msg}", CLR_RED, emit_terminal=True, side=side)
        self._sync_side_controls(side)

    @profile_edit
    def _on_clear(self, side: str) -> None:
        """Destroy controller resources for a side.

        Args:
            side: Controller side to clear.
        """
        if self._is_playing:
            return
        self._fc.destroy(side)
        self._configured[side] = False
        self._desired_enabled[side] = False
        self._tm.clear_floating_side(side)
        self._sync_side_controls(side)
        status = self._get_field(side, "status")
        set_status(status, "Cleared", CLR_DIM, emit_terminal=True, side=side)

    @profile_edit
    def _on_toggle(self, side: str) -> None:
        if self._is_playing:
            return
        status = self._get_field(side, "status")

        if self._desired_enabled[side]:
            self._desired_enabled[side] = False
            self._fc.disable(side)
            self._tm.clear_floating_side(side)
            set_status(status, "Disabled", CLR_YELLOW, emit_terminal=True, side=side)
        else:
            if not self._configured[side]:
                set_status(status, "Apply first", CLR_YELLOW)
                self._sync_side_controls(side)
                return
            path = self._get_path(side)
            self._fc.set_prim_path(side, path)
            self._apply_rotation_offsets(side)
            self._push_gains(side)
            if self._fc.configure(side):
                self._desired_enabled[side] = True
                self._tm.set_floating_side_assigned(side, True)
                set_status(status, "Standby", CLR_YELLOW, emit_terminal=True, side=side)
            else:
                self._desired_enabled[side] = False
                self._configured[side] = False
                _, msg = self._fc.validate(side)
                set_status(
                    status,
                    f"Apply failed - {msg}" if msg else "Apply failed",
                    CLR_RED,
                    emit_terminal=True,
                    side=side,
                )

        self._sync_side_controls(side)

    def _sync_side_controls(self, side: str) -> None:
        configured = self._configured[side]
        path_editable = (not self._is_playing) and (not configured)
        for key in ("path", "plus_btn", "del_btn", "configure_btn"):
            widget = self._get_field(side, key)
            if widget:
                widget.enabled = path_editable
        enable_btn = self._get_field(side, "enable_btn")
        clear_btn = self._get_field(side, "clear_btn")
        if enable_btn:
            enable_btn.enabled = (not self._is_playing) and (configured or self._desired_enabled[side])
            enable_btn.text = "Disable" if self._desired_enabled[side] else "Enable"
        if clear_btn:
            clear_btn.enabled = (not self._is_playing) and configured

    def reset_ui(self) -> None:
        """Reset all UI widgets to idle state (e.g. after stage close)."""
        self._is_playing = False
        self._configured = {"left": False, "right": False}
        self._desired_enabled = {"left": False, "right": False}
        for side in ("left", "right"):
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if status:
                set_status(status, "", CLR_DIM)

    def on_stage_closed(self) -> None:
        """Clear stage-bound runtime state while preserving the configured profile in the UI."""
        self._is_playing = False
        self._configured = {"left": False, "right": False}
        for side in ("left", "right"):
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if status:
                path = self._get_path(side).strip()
                if path or self._desired_enabled[side]:
                    set_status(status, "Configuration retained - apply after opening a stage.", CLR_YELLOW)
                else:
                    set_status(status, "", CLR_DIM)

    def destroy(self) -> None:
        """Release the timeline subscriptions."""
        self._timeline_play_sub = None
        self._timeline_stop_sub = None
