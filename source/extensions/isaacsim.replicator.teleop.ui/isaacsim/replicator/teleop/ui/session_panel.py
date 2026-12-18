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

"""Session panel for profiles, input activation, display, and shared tracking space."""

from __future__ import annotations

from collections.abc import Callable

import carb.eventdispatcher
import carb.settings
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.timeline
import omni.ui as ui
import omni.usd
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.teleop import (
    AnchorRotationMode,
    CoordinateSystem,
    MarkersManager,
    TeleopCapabilities,
    TeleopCommand,
    TeleopInputMode,
    TeleopManager,
    TeleopSettingsProfile,
    XrAnchorManager,
    get_teleop_backend,
    get_teleop_capabilities,
    set_teleop_backend,
)
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime
from omni.kit.window.property.templates import LABEL_WIDTH
from pxr import Sdf, UsdGeom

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
    build_manual_slider,
    build_prim_path_row,
    build_reset_button,
)
from .ui_helpers import set_status as _set_status_base

_PANEL_NAME = "Session"


def set_status(label: ui.Label | None, text: str, color: int = CLR_DIM, emit_terminal: bool = False) -> None:
    """Set the status label text and color for this panel.

    Args:
        label: Label widget to update.
        text: Status text to display.
        color: Label text color.
        emit_terminal: Whether to print the status change to the terminal.
    """
    _set_status_base(label, text, color, source=_PANEL_NAME, emit_terminal=emit_terminal)


_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.teleop/session"

# Dropdown options: display name -> enum value
_COORD_SYSTEMS = [
    ("Isaac Sim (Z-up)", CoordinateSystem.ISAAC_SIM),
    ("Raw (no conversion)", CoordinateSystem.RAW),
]

_ROTATION_MODES = [
    ("Fixed", AnchorRotationMode.FIXED),
    ("Follow prim", AnchorRotationMode.FOLLOW_PRIM),
    ("Follow (smoothed)", AnchorRotationMode.FOLLOW_PRIM_SMOOTHED),
]

_MARKER_BACKENDS = [
    ("USD", "usd"),
    ("USD-RT", "usdrt"),
    ("Fabric", "fabric"),
]


class SessionPanel(ProfilePanelMixin):
    """Manage input activation, display, and shared tracking-space settings.

    Args:
        teleop_manager: Shared teleop manager for session state.
        markers_manager: Manager for session marker prims.
        collapsed_states: Mutable panel collapsed-state cache.
        runtime: Shared runtime whose profile edits are published, or None for a standalone panel.
        profile_section: Name of this panel's section in the teleop profile.
        rendering_profile: Suppress widget edits until :meth:`enable_profile_edits`.
    """

    def __init__(
        self,
        teleop_manager: TeleopManager,
        markers_manager: MarkersManager,
        collapsed_states: dict,
        *,
        runtime: InteractiveTeleopRuntime | None = None,
        profile_section: str = "",
        rendering_profile: bool = False,
    ) -> None:
        self._init_profile_panel(runtime, profile_section, rendering_profile)
        self._tm = teleop_manager
        self._mm = markers_manager
        self._collapsed = collapsed_states
        self._settings = carb.settings.get_settings()
        self._capabilities: TeleopCapabilities = get_teleop_capabilities()
        self._status_detach = self._tm.subscribe("status", self._on_session_status_changed)
        event_dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._timeline_play_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_PLAY,
            on_event=self._on_timeline_changed,
            observer_name="SessionPanel._on_timeline_play",
        )
        self._timeline_pause_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_PAUSE,
            on_event=self._on_timeline_paused,
            observer_name="SessionPanel._on_timeline_pause",
        )
        self._timeline_stop_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_STOP,
            on_event=self._on_timeline_changed,
            observer_name="SessionPanel._on_timeline_stop",
        )

        self._settings.set_default_bool(f"{_SETTINGS_PREFIX}/controller_meshes_visible", True)
        self._settings.set_default_string(f"{_SETTINGS_PREFIX}/tracking_space_path", "")
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/anchor_x", 0.0)
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/anchor_y", 0.0)
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/anchor_z", 0.0)
        self._settings.set_default_int(f"{_SETTINGS_PREFIX}/anchor_rot_mode", 0)
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/anchor_smoothing", 1.0)
        self._settings.set_default_bool(f"{_SETTINGS_PREFIX}/anchor_fixed_height", True)

        self._status_label: ui.Label | None = None
        self._connect_btn: ui.Button | None = None
        self._marker_scale_field: ui.FloatDrag | None = None
        self._coord_system_combo: ui.ComboBox | None = None
        self._tracking_space_field: ui.StringField | None = None
        self._tracking_space_status: ui.Label | None = None
        self._tracking_space_toggle_btn: ui.Button | None = None
        self._tracking_space_select_btn: ui.Button | None = None
        self._tracking_space_delete_btn: ui.Button | None = None
        self._anchor_x_field: ui.FloatDrag | None = None
        self._anchor_y_field: ui.FloatDrag | None = None
        self._anchor_z_field: ui.FloatDrag | None = None
        self._anchor_rotation_combo: ui.ComboBox | None = None
        self._anchor_smoothing_slider: ui.FloatDrag | None = None
        self._anchor_fixed_height_cb: ui.CheckBox | None = None
        self._transform_backend_combo: ui.ComboBox | None = None
        self._manual_carry_cb: ui.CheckBox | None = None
        self._manual_input_widgets: list = []
        self._axes_cb: ui.CheckBox | None = None
        self._controller_meshes_cb: ui.CheckBox | None = None
        self._manual_control_frame: ui.CollapsableFrame | None = None
        self._manual_enable_btn: ui.Button | None = None
        self._manual_status_label: ui.Label | None = None
        self._manual_inputs_frame: ui.Frame | None = None
        self._hand_models: dict[tuple[str, str], ui.AbstractValueModel] = {}
        self._thumbstick_models: dict[tuple[str, str], ui.AbstractValueModel] = {}
        self._controller_buttons: dict[tuple[str, str], ui.Button] = {}
        self._movement_widgets: list[ui.Widget] = []
        self._clearing_movement = False
        self._tracking_reset_buttons: list[ui.Button] = []

        # User intent for the custom XR anchor. Decoupled from runtime so Use Default
        # records ``enabled=False`` even though the built-in marker is active,
        # and so Connect skips auto-apply on a profile loaded as
        # disabled with a non-empty path.
        self._tracking_space_intended_active: bool = False

    def build_connection_controls(self) -> None:
        """Build the active input's connection action and status."""
        with ui.HStack(spacing=8, height=32):
            self._connect_btn = ui.Button(
                "Connect",
                width=150,
                clicked_fn=self._on_input_action,
                identifier="teleop_connection_action",
                tooltip="Connect VR after starting CloudXR",
            )
            self._status_label = ui.Label(self._idle_status_text(), word_wrap=True, style={"color": CLR_DIM})
        self._sync_ui()

    def build(
        self, *, include_connection_controls: bool = True, build_visual_cues: Callable[[], None] | None = None
    ) -> None:
        """Build visuals, tracking-space settings, and optional manual controls.

        Args:
            include_connection_controls: Include the connection action in this layout.
            build_visual_cues: Build visual-cue settings inside Display.
        """
        with ui.VStack(spacing=SECTION_SPACING, height=0):
            if include_connection_controls:
                self.build_connection_controls()
            with ui.CollapsableFrame("Visuals", height=0, collapsed=False, style=get_style()):
                with ui.VStack(spacing=SECTION_SPACING, height=0):
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        self._controller_meshes_cb = ui.CheckBox(width=20, identifier="teleop_controller_meshes")
                        self._controller_meshes_cb.model.set_value(self._mm.controller_meshes_visible)
                        self._controller_meshes_cb.model.add_value_changed_fn(
                            lambda model: self._on_controller_mesh_visibility_changed(model.get_value_as_bool())
                        )
                        ui.Label("Controller meshes")
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        self._axes_cb = ui.CheckBox(width=20)
                        self._axes_cb.model.set_value(self._mm.frames_visible)
                        self._axes_cb.model.add_value_changed_fn(
                            lambda model: self._on_axes_visibility_changed(model.get_value_as_bool())
                        )
                        ui.Label("Target axes", width=110)
                        ui.Label("Scale", width=45)
                        self._marker_scale_field = ui.FloatDrag(min=0.001, max=1.0, step=0.005, width=65)
                        self._marker_scale_field.model.set_value(self._mm.frame_scale)
                        self._marker_scale_field.model.add_value_changed_fn(
                            lambda model: self._on_marker_scale_changed(model.get_value_as_float())
                        )
                        build_reset_button(
                            clicked_fn=lambda: self._marker_scale_field.model.set_value(
                                MarkersManager.DEFAULT_FRAME_SCALE
                            ),
                            tooltip=f"Reset axis scale to {MarkersManager.DEFAULT_FRAME_SCALE:g}",
                            tracked_values=((self._marker_scale_field.model, MarkersManager.DEFAULT_FRAME_SCALE),),
                            identifier="teleop_axis_scale_reset",
                        )
                        ui.Spacer()
                    if build_visual_cues is not None:
                        build_visual_cues()
            self._build_input_space()
            self._manual_control_frame = ui.CollapsableFrame(
                "Manual Control", height=0, collapsed=True, style=get_style(), identifier="teleop_manual_control"
            )
            with self._manual_control_frame:
                self._manual_control_frame.set_collapsed_changed_fn(self._on_manual_control_collapsed)
                with ui.VStack(spacing=SECTION_SPACING, height=0):
                    with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                        ui.Spacer(width=INDENT)
                        self._manual_enable_btn = ui.Button(
                            "Enable",
                            width=110,
                            clicked_fn=lambda: self._on_manual_control_toggled(not self._tm.debug_tracking_enabled),
                            tooltip="Control target poses and hand inputs without VR hardware",
                            identifier="teleop_manual_control_toggle",
                        )
                        self._manual_status_label = ui.Label("Disabled", style={"color": CLR_DIM})
                    self._manual_inputs_frame = ui.Frame(height=0, visible=False)
                    with self._manual_inputs_frame:
                        self._build_manual_inputs()
        self._sync_ui()

    def _build_input_space(self) -> None:
        """Build the coordinate system and anchor shared by both hands."""
        anchor_key = f"{_PANEL_NAME}:XR Anchor"
        with ui.CollapsableFrame(
            "Tracking Space",
            height=0,
            collapsed=self._collapsed.get(anchor_key, True),
            style=get_style(),
        ) as anchor_frame:
            anchor_frame.set_collapsed_changed_fn(lambda c, k=anchor_key: self._collapsed.__setitem__(k, c))
            with ui.VStack(spacing=SECTION_SPACING):
                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(
                        "Transforms live VR and replay headset/controller poses. "
                        "Manual targets are already in world space.",
                        style={"color": CLR_DIM},
                        word_wrap=True,
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    coordinate_tooltip = (
                        "Convert raw live VR and replay poses to the selected axes.\n"
                        "Manual Control targets are already in world space and are unaffected."
                    )
                    ui.Label("Source coordinates:", width=LABEL_WIDTH, tooltip=coordinate_tooltip)
                    self._coord_system_combo = ui.ComboBox(
                        0,
                        *[name for name, _ in _COORD_SYSTEMS],
                        width=ui.Fraction(1),
                        tooltip=coordinate_tooltip,
                    )
                    self._coord_system_combo.model.add_item_changed_fn(
                        lambda model, _item: self._on_coord_system_changed(model.get_item_value_model().as_int)
                    )

                path_btns: dict = {}
                self._tracking_space_field = build_prim_path_row(
                    "Custom anchor:",
                    tooltip=(
                        "Reference for live VR and replay headset/controller poses.\n"
                        "Manual Control targets are already in world space; the path only remains relevant there "
                        "for locomotion Carry Tracking Space.\n"
                        "Use Default keeps this path for later; trash clears it and restores the built-in origin."
                    ),
                    on_apply_clicked=self._on_tracking_space_toggle,
                    apply_label="Set",
                    apply_tooltip="Validate and activate this reference for live VR and replay poses",
                    buttons_out=path_btns,
                )
                self._tracking_space_field.tooltip = (
                    "Persistent scene Xform used to place live VR and replay headset/controller poses.\n"
                    "Manual Control targets bypass this transform because their markers are already world-space.\n"
                    "Empty uses /Teleop/Markers/TrackingOrigin; do not select the generated /World/XRAnchor."
                )
                self._tracking_space_select_btn = path_btns["plus"]
                self._tracking_space_select_btn.tooltip = "Copy the selected persistent scene Xform into the field"
                self._tracking_space_delete_btn = path_btns["delete"]
                self._tracking_space_delete_btn.set_clicked_fn(self._on_tracking_space_deleted)
                self._tracking_space_delete_btn.tooltip = (
                    "Clear the path and immediately use the built-in tracking origin"
                )
                self._tracking_space_toggle_btn = path_btns.get("apply")
                self._tracking_space_field.model.add_value_changed_fn(lambda _m: self._sync_tracking_space_controls())
                self._tracking_space_field.model.add_end_edit_fn(lambda _m: self._on_tracking_space_field_edited())

                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._tracking_space_status = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(
                        "Offset:",
                        width=90,
                        tooltip=(
                            "Position offset (metres) for live VR and replay poses.\n"
                            "Manual Control target markers are unaffected.\n"
                            "No Custom Anchor: this is an absolute world position.\n"
                            "With a Custom Anchor: offset in the resolved anchor's local axes."
                        ),
                    )
                    ui.Label("X", width=10)
                    self._anchor_x_field = ui.FloatDrag(
                        min=-1000.0,
                        max=1000.0,
                        step=0.01,
                        width=55,
                        tooltip="X offset - forward in Isaac Sim (Z-up)",
                    )
                    self._anchor_x_field.model.set_value(0.0)
                    self._tracking_reset_buttons.append(
                        build_reset_button(
                            clicked_fn=lambda: self._anchor_x_field.model.set_value(0.0),
                            tooltip="Reset tracking X offset to 0 m",
                            tracked_values=((self._anchor_x_field.model, 0.0),),
                            identifier="teleop_tracking_offset_x_reset",
                        )
                    )
                    ui.Label("Y", width=10)
                    self._anchor_y_field = ui.FloatDrag(
                        min=-1000.0,
                        max=1000.0,
                        step=0.01,
                        width=55,
                        tooltip="Y offset - left in Isaac Sim (Z-up)",
                    )
                    self._anchor_y_field.model.set_value(0.0)
                    self._tracking_reset_buttons.append(
                        build_reset_button(
                            clicked_fn=lambda: self._anchor_y_field.model.set_value(0.0),
                            tooltip="Reset tracking Y offset to 0 m",
                            tracked_values=((self._anchor_y_field.model, 0.0),),
                            identifier="teleop_tracking_offset_y_reset",
                        )
                    )
                    ui.Label("Z", width=10)
                    self._anchor_z_field = ui.FloatDrag(
                        min=-1000.0,
                        max=1000.0,
                        step=0.01,
                        width=55,
                        tooltip="Z offset - up in Isaac Sim (Z-up)",
                    )
                    self._anchor_z_field.model.set_value(0.0)
                    self._tracking_reset_buttons.append(
                        build_reset_button(
                            clicked_fn=lambda: self._anchor_z_field.model.set_value(0.0),
                            tooltip="Reset tracking Z offset to 0 m",
                            tracked_values=((self._anchor_z_field.model, 0.0),),
                            identifier="teleop_tracking_offset_z_reset",
                        )
                    )
                    self._anchor_x_field.model.add_value_changed_fn(
                        lambda _m: self._on_anchor_offset_changed(
                            self._anchor_x_field, self._anchor_y_field, self._anchor_z_field
                        )
                    )
                    self._anchor_y_field.model.add_value_changed_fn(
                        lambda _m: self._on_anchor_offset_changed(
                            self._anchor_x_field, self._anchor_y_field, self._anchor_z_field
                        )
                    )
                    self._anchor_z_field.model.add_value_changed_fn(
                        lambda _m: self._on_anchor_offset_changed(
                            self._anchor_x_field, self._anchor_y_field, self._anchor_z_field
                        )
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(
                        "Rotation:",
                        width=90,
                        tooltip=(
                            "How live VR and replay yaw uses the Custom Anchor prim.\n"
                            "Manual Control target markers are unaffected.\n"
                            "Only relevant when a Custom Anchor prim is set above.\n"
                            "- Fixed: hold the prim's initial absolute yaw.\n"
                            "- Follow Prim: follow absolute yaw (roll/pitch stripped).\n"
                            "- Smoothed: follow absolute yaw with slerp damping."
                        ),
                    )
                    self._anchor_rotation_combo = ui.ComboBox(
                        0,
                        *[name for name, _ in _ROTATION_MODES],
                        width=140,
                        tooltip=(
                            "Fixed: preserve the prim's initial authored yaw.\n"
                            "Follow Prim: yaw follows the anchor prim.\n"
                            "Smoothed: yaw follows with slerp damping."
                        ),
                    )
                    self._anchor_rotation_combo.model.add_item_changed_fn(
                        lambda model, _item: self._on_anchor_rotation_mode_changed(model.get_item_value_model().as_int)
                    )
                    ui.Label("Smooth:", width=48, tooltip="Slerp time constant in seconds (only for Smoothed mode)")
                    self._anchor_smoothing_slider = ui.FloatDrag(
                        min=0.05,
                        max=3.0,
                        step=0.05,
                        width=ui.Fraction(1),
                        tooltip="Lower = snappier tracking, Higher = smoother (only used in Smoothed mode)",
                    )
                    self._anchor_smoothing_slider.model.set_value(1.0)
                    self._anchor_smoothing_slider.model.add_value_changed_fn(
                        lambda m: self._on_anchor_smoothing_changed(m.get_value_as_float())
                    )
                    self._tracking_reset_buttons.append(
                        build_reset_button(
                            clicked_fn=lambda: self._anchor_smoothing_slider.model.set_value(1.0),
                            tooltip="Reset tracking smoothing to 1 s",
                            tracked_values=((self._anchor_smoothing_slider.model, 1.0),),
                            identifier="teleop_tracking_smoothing_reset",
                        )
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    self._anchor_fixed_height_cb = ui.CheckBox(
                        width=20,
                        tooltip=(
                            "Lock live VR and replay height (Z) to its first-frame value.\n"
                            "Prevents vertical bobbing without separating rendered controllers\n"
                            "from teleop targets. Manual Control markers are unaffected."
                        ),
                    )
                    self._anchor_fixed_height_cb.model.set_value(True)
                    self._anchor_fixed_height_cb.model.add_value_changed_fn(
                        lambda m: self._on_anchor_fixed_height_changed(m.get_value_as_bool())
                    )
                    ui.Label(
                        "Fixed height",
                        width=80,
                        tooltip="Lock the shared XR/teleop anchor Z during dynamic anchoring",
                    )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Transform backend", width=LABEL_WIDTH)
                    initial = next(
                        (i for i, (_, value) in enumerate(_MARKER_BACKENDS) if value == get_teleop_backend()), 0
                    )
                    self._transform_backend_combo = ui.ComboBox(
                        initial, *[name for name, _ in _MARKER_BACKENDS], width=120
                    )
                    self._transform_backend_combo.model.add_item_changed_fn(
                        lambda model, _item: self._on_transform_backend_changed(model.get_item_value_model().as_int)
                    )

    def _build_manual_inputs(self) -> None:
        """Build generic VR inputs in aligned Left and Right columns."""
        with ui.VStack(spacing=SECTION_SPACING, height=0):
            with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                ui.Spacer(width=INDENT)
                ui.Label("Targets", width=LABEL_WIDTH)
                for side in ("left", "right"):
                    button = ui.Button(
                        f"Select {side.capitalize()}",
                        width=110,
                        clicked_fn=lambda selected=side: self._select_input_target(selected),
                    )
                    self._manual_input_widgets.append(button)
            with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                ui.Spacer(width=INDENT)
                ui.Label("Controller inputs", width=LABEL_WIDTH)
                ui.Label("Left", width=ui.Fraction(1))
                ui.Label("Right", width=ui.Fraction(1))
            for kind, title in (("trigger", "Trigger (Grasp)"), ("squeeze", "Grip (Squeeze)")):
                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(title, width=LABEL_WIDTH)
                    for side in ("left", "right"):
                        snapshot = self._tm._get_debug_snapshot(side)
                        value = getattr(snapshot.inputs, f"{kind}_value") if snapshot is not None else 0.0
                        with ui.HStack(width=ui.Fraction(1), spacing=ROW_SPACING):
                            slider = build_manual_slider(
                                minimum=0.0,
                                maximum=1.0,
                                initial=value,
                                snap_threshold=0.0,
                                tooltip=f"{side.capitalize()} {kind}: analog value from 0 to 1",
                                identifier=f"teleop_manual_{side}_{kind}",
                                on_value_changed=lambda value, selected=side, input_kind=kind: self._set_hand_input(
                                    selected, input_kind, value
                                ),
                                widgets_out=self._manual_input_widgets,
                            )
                        self._hand_models[(side, kind)] = slider.model
            mappings = {
                ("left", "x"): "Sideways movement",
                ("left", "y"): "Forward/backward movement",
                ("right", "x"): "Turn left/right",
                ("right", "y"): "No default teleop action",
            }
            for axis in ("x", "y"):
                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(f"Thumbstick {axis.upper()}", width=LABEL_WIDTH)
                    for side in ("left", "right"):
                        with ui.HStack(width=ui.Fraction(1), spacing=ROW_SPACING):
                            slider = build_manual_slider(
                                minimum=-1.0,
                                maximum=1.0,
                                snap_threshold=0.0,
                                tooltip=f"{side.capitalize()} thumbstick {axis.upper()}: {mappings[(side, axis)]}. "
                                "Range -1 to 1; center at 0.",
                                identifier=f"teleop_manual_{side}_thumbstick_{axis}",
                                on_value_changed=lambda value, selected=side, component=axis: self._set_thumbstick_value(
                                    selected, component, value
                                ),
                                widgets_out=self._movement_widgets,
                            )
                        self._thumbstick_models[(side, axis)] = slider.model
            for name, title, left_label, right_label in (
                ("primary_click", "Primary Button", "X (Carry Origin)", "A (Down)"),
                ("secondary_click", "Secondary Button", "Y", "B (Up)"),
                ("thumbstick_click", "Thumbstick Press", "Press", "Press"),
            ):
                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label(title, width=LABEL_WIDTH)
                    for side, text in (("left", left_label), ("right", right_label)):
                        button = ui.Button(
                            text,
                            width=ui.Fraction(1),
                            tooltip=f"Hold to press the {side} {title.lower()}; Play reads the current held state."
                            + (" No default teleop action." if text in ("Y", "Press") else ""),
                            identifier=f"teleop_manual_{side}_{name}",
                        )
                        button.set_mouse_pressed_fn(
                            lambda x, y, b, m, selected=side, key=name: (
                                self._on_controller_button_held(selected, key, True) if b == 0 else None
                            )
                        )
                        button.set_mouse_released_fn(
                            lambda x, y, b, m, selected=side, key=name: self._on_controller_button_held(
                                selected, key, False
                            )
                        )
                        button.set_mouse_hovered_fn(
                            lambda hovered, selected=side, key=name: (
                                self._on_controller_button_held(selected, key, False) if not hovered else None
                            )
                        )
                        self._controller_buttons[(side, name)] = button
                        self._movement_widgets.append(button)
            with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                ui.Spacer(width=INDENT)
                self._movement_widgets.append(
                    ui.Button("Center Thumbsticks", width=165, clicked_fn=self.clear_movement_inputs)
                )
                ui.Label("Center to stop movement; hold buttons to press", style={"color": CLR_DIM}, word_wrap=True)
            with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                ui.Spacer(width=INDENT)
                self._manual_carry_cb = ui.CheckBox(width=20)
                self._manual_carry_cb.model.add_value_changed_fn(
                    lambda model: self._on_manual_carry_toggled(model.get_value_as_bool())
                )
                self._manual_input_widgets.append(self._manual_carry_cb)
                ui.Label("Carry Origin", tooltip="Move the shared tracking origin with the robot base")

    # ------------------------------------------------------------------
    # Marker backend callback
    # ------------------------------------------------------------------

    @profile_edit
    def _on_transform_backend_changed(self, index: int) -> None:
        if 0 <= index < len(_MARKER_BACKENDS):
            _, backend = _MARKER_BACKENDS[index]
            set_teleop_backend(backend)

    @profile_edit
    def _on_input_action(self) -> None:
        """Connect or disconnect VR without changing manual control."""
        if self._tm.debug_tracking_enabled:
            return
        if self._tm.is_connected:
            self._on_disconnect()
        else:
            self._on_connect()

    @profile_edit
    def _on_axes_visibility_changed(self, visible: bool) -> None:
        """Show or hide target axes without changing the input source."""
        self._mm.set_frames_visible(visible)

    @profile_edit
    def _on_controller_mesh_visibility_changed(self, visible: bool) -> None:
        """Show controller geometry on existing and future targets without activating input.

        Args:
            visible: Whether available controller meshes should be shown.
        """
        self._settings.set_bool(f"{_SETTINGS_PREFIX}/controller_meshes_visible", visible)
        self._mm.set_controller_meshes_visible(visible)
        self._sync_controller_mesh_controls()

    def _sync_controller_mesh_controls(self) -> None:
        """Explain optional asset availability without changing the saved display preference."""
        if self._controller_meshes_cb is None:
            return
        available, reason = self._mm.get_controller_mesh_availability()
        self._controller_meshes_cb.enabled = available
        self._controller_meshes_cb.tooltip = (
            "Show Kit's generic hand-controller models on the targets at physical size. "
            "Models appear when input creates the targets; visibility does not activate input."
            if available
            else reason
        )

    def _set_hand_input(self, side: str, kind: str, value: float) -> None:
        """Apply one hand's trigger or squeeze value."""
        if kind == "trigger":
            self._tm.set_debug_trigger(side, value)
        else:
            self._tm.set_debug_squeeze(side, value)

    def _select_input_target(self, side: str) -> None:
        """Select the editable target prim for one hand."""
        omni.usd.get_context().get_selection().set_selected_prim_paths([MarkersManager.MARKER_PATHS[side]], True)

    def _set_thumbstick_value(self, side: str, axis: str, value: float) -> None:
        """Set one hand's thumbstick axis without modifying its other axis."""
        if self._clearing_movement:
            return
        self._tm.set_debug_thumbstick(side, **{axis: max(-1.0, min(1.0, value))})

    @profile_edit
    def _on_controller_button_held(self, side: str, button: str, pressed: bool) -> None:
        """Forward a held VR button and release it when pointer capture ends.

        Releases are forwarded after input is disabled so held buttons cannot remain pressed.
        """
        if pressed and not self._tm.debug_tracking_enabled:
            return
        self._tm.set_debug_button(side, button, pressed)
        if widget := self._controller_buttons.get((side, button)):
            widget.checked = pressed
        if side == "left" and button == "primary_click" and not pressed:
            self._sync_ui()

    def clear_movement_inputs(self) -> None:
        """Center all thumbsticks and release buttons while retaining trigger and grip values."""
        self._clearing_movement = True
        try:
            self._tm.clear_debug_movement()
            for model in self._thumbstick_models.values():
                model.set_value(0.0)
            for button in self._controller_buttons.values():
                button.checked = False
        finally:
            self._clearing_movement = False

    @profile_edit
    def _on_manual_control_collapsed(self, collapsed: bool) -> None:
        """Release movement when its controls become hidden."""
        if collapsed:
            self.clear_movement_inputs()

    # ------------------------------------------------------------------
    # Manual control callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_manual_control_toggled(self, enabled: bool) -> None:
        """Activate or end manual control while retaining the target configuration.

        Args:
            enabled: Whether manual control should be enabled.
        """
        if not enabled:
            if self._tm.debug_tracking_enabled:
                self.clear_movement_inputs()
                success, message = self._tm.execute_command(TeleopCommand.DISCONNECT)
                self._set_status(self._idle_status_text() if success else message)
            self._sync_ui()
            return

        if not self._tm.debug_tracking_enabled and not app_utils.is_stopped():
            self._set_status("Stop the simulation before enabling manual control")
            self._sync_ui()
            return

        if not self._capabilities.debug_input or stage_utils.is_stage_loading():
            self._set_status("Manual control unavailable while the stage is loading")
            return
        if self._tm.is_connected:
            return
        if not stage_utils.is_stage_set() and omni.usd.get_context().get_stage() is None:
            self._set_status("No stage", emit_terminal=True)
            return
        for name in ("origin", "left", "right", "head"):
            ok, msg = self._mm.ensure_marker(name)
            if not ok:
                self._set_status(msg, emit_terminal=True)
                return
        self._tm.set_debug_tracking(True)
        if self._tracking_space_intended_active:
            self._set_tracking_space()
        else:
            self._tm.set_builtin_tracking_space()
        self._set_status("Manual control enabled")
        self._sync_ui()

    @profile_edit
    def _on_manual_carry_toggled(self, enabled: bool) -> None:
        """Apply Carry Tracking Space from the manual checkbox.

        Args:
            enabled: Desired carry state from the checkbox.
        """
        if not self._tm.set_carry_tracking_space(enabled):
            if self._manual_carry_cb:
                self._manual_carry_cb.model.set_value(self._tm.carry_tracking_space_enabled)

    # ------------------------------------------------------------------
    # Tracking-space callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_tracking_space_field_edited(self) -> None:
        """Persist a finalized field edit to settings and surface a hint.

        Wired to ``add_end_edit_fn`` so settings are written and status is
        emitted only on commit (Enter / focus loss). The cheaper
        ``_sync_tracking_space_controls`` runs separately on every keystroke
        to keep the Set / Use Default label live without per-character settings
        writes. Activation still requires a Set click.
        """
        path = self._tracking_space_field.model.get_value_as_string() if self._tracking_space_field else ""
        self._settings.set_string(f"{_SETTINGS_PREFIX}/tracking_space_path", path)
        active = self._tm.tracking_space_prim_path
        stripped = path.strip()
        if stripped and active and stripped != active:
            set_status(self._tracking_space_status, "Field changed - click Set to apply", CLR_DIM)
        self._sync_tracking_space_controls()

    @profile_edit
    def _on_tracking_space_toggle(self) -> None:
        """Apply the field as the tracking space, or return to the built-in origin."""
        if self._is_tracking_space_clearable():
            self._use_default_tracking_space()
        else:
            self._set_tracking_space()

    def _set_tracking_space(self) -> None:
        """Validate the field and activate the tracking space, following the prim live.

        Empty path or invalid input falls back to the built-in origin marker
        when session markers are active; otherwise activation is deferred
        until markers are shown.
        """
        path = self._tracking_space_field.model.get_value_as_string().strip() if self._tracking_space_field else ""
        self._settings.set_string(f"{_SETTINGS_PREFIX}/tracking_space_path", path)

        ok, deferred, msg = self._activate_tracking_space(path)
        if not ok:
            set_status(self._tracking_space_status, f"Failed — {msg}", CLR_RED, emit_terminal=True)
            self._sync_tracking_space_controls()
            return

        self._tracking_space_intended_active = bool(path)

        set_status(
            self._tracking_space_status,
            msg if deferred else f"Set - {msg}",
            CLR_YELLOW if deferred else CLR_GREEN,
            emit_terminal=True,
        )
        self._sync_tracking_space_controls()

    def _use_default_tracking_space(self) -> None:
        """Use the built-in origin marker while retaining the custom path.

        Reset the origin marker so live and replay poses return to the configured
        absolute offset. When markers are inactive, arm the built-in origin for
        the next input activation.
        """
        self._tracking_space_intended_active = False
        if self._mm.has_active_markers:
            self._mm.reset_marker_transform("origin")
            ok, msg = self._tm.set_builtin_tracking_space()
            color = CLR_GREEN if ok else CLR_RED
            if ok:
                text = f"Using default - {msg}" if msg else "Using default"
            else:
                text = f"Failed — {msg}" if msg else "Failed"
            set_status(self._tracking_space_status, text, color, emit_terminal=True)
        else:
            self._tm.disable_tracking_space()
            set_status(
                self._tracking_space_status,
                "Using default - built-in origin will activate with live, replay, or manual input.",
                CLR_YELLOW,
                emit_terminal=True,
            )
        self._sync_tracking_space_controls()

    @profile_edit
    def _on_tracking_space_deleted(self) -> None:
        """Clear the custom path and immediately activate the built-in origin."""
        if self._tracking_space_field is not None:
            self._tracking_space_field.model.set_value("")
        self._settings.set_string(f"{_SETTINGS_PREFIX}/tracking_space_path", "")
        self._use_default_tracking_space()

    def _activate_tracking_space(self, path: str) -> tuple[bool, bool, str]:
        """Activate the given path or fall back to the built-in anchor.

        Args:
            path: Tracking-space prim path to activate.

        Returns:
            Tuple containing whether the operation succeeded, whether activation
            was deferred, and the message to surface in the UI or log.
        """
        runtime_anchor_path = XrAnchorManager.DEFAULT_ANCHOR_PATH
        if path == runtime_anchor_path or path.startswith(f"{runtime_anchor_path}/"):
            return (
                False,
                False,
                f"'{path}' belongs to the generated XR anchor. Choose a persistent scene Xform as Custom Anchor.",
            )
        if not path or path == MarkersManager.MARKERS_SCOPE or path.startswith(f"{MarkersManager.MARKERS_SCOPE}/"):
            if not self._mm.has_active_markers:
                return True, True, "Built-in anchor will activate when session markers are active."
            ok, msg = self._tm.set_builtin_tracking_space()
            return ok, False, msg

        if self._is_valid_xformable(path):
            ok, msg = self._tm.set_tracking_space_prim_path(path)
            return ok, False, msg

        if not self._mm.has_active_markers:
            return True, True, "Built-in anchor will activate when session markers are active."
        ok, msg = self._tm.set_builtin_tracking_space()
        return ok, False, msg

    def _is_valid_xformable(self, path: str) -> bool:
        """Return True when ``path`` resolves to a valid Xformable prim on the active stage.

        Args:
            path: Prim path to validate.

        Returns:
            True if the path resolves to a valid Xformable prim, False otherwise.
        """
        if (
            not stage_utils.is_stage_set() and omni.usd.get_context().get_stage() is None
        ) or not Sdf.Path.IsValidPathString(path):
            return False
        stage = stage_utils.get_current_stage()
        prim = stage.GetPrimAtPath(path)
        return bool(prim and prim.IsValid() and UsdGeom.Xformable(prim))

    def _is_tracking_space_clearable(self) -> bool:
        """True when the user has opted in to the typed path as the custom anchor.

        Track the in-memory ``intended_active`` flag rather than runtime state
        so Use Default remains available while activation is deferred.

        Returns:
            True if the tracking-space field can be cleared, False otherwise.
        """
        if self._tracking_space_field is None:
            return False
        field_path = self._tracking_space_field.model.get_value_as_string().strip()
        if not field_path:
            return False
        return self._tracking_space_intended_active

    def _sync_tracking_space_controls(self) -> None:
        """Toggle the row button between Set and Clear based on field-vs-active state."""
        if self._tracking_space_toggle_btn is None:
            return
        if self._is_tracking_space_clearable():
            self._tracking_space_toggle_btn.text = "Use Default"
            self._tracking_space_toggle_btn.tooltip = (
                "Use the built-in origin at the configured Offset while preserving this custom path for later"
            )
        else:
            self._tracking_space_toggle_btn.text = "Set"
            self._tracking_space_toggle_btn.tooltip = (
                "Validate and activate this reference for live VR and replay poses"
            )

    # ------------------------------------------------------------------
    # Anchor callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_anchor_offset_changed(self, ax: ui.FloatDrag, ay: ui.FloatDrag, az: ui.FloatDrag) -> None:
        x = ax.model.get_value_as_float()
        y = ay.model.get_value_as_float()
        z = az.model.get_value_as_float()
        self._settings.set_float(f"{_SETTINGS_PREFIX}/anchor_x", x)
        self._settings.set_float(f"{_SETTINGS_PREFIX}/anchor_y", y)
        self._settings.set_float(f"{_SETTINGS_PREFIX}/anchor_z", z)
        self._tm.set_xr_anchor_pos((x, y, z))

    @profile_edit
    def _on_anchor_rotation_mode_changed(self, index: int) -> None:
        self._settings.set_int(f"{_SETTINGS_PREFIX}/anchor_rot_mode", index)
        if 0 <= index < len(_ROTATION_MODES):
            _, mode = _ROTATION_MODES[index]
            self._tm.set_xr_anchor_rotation_mode(mode)

    @profile_edit
    def _on_anchor_smoothing_changed(self, value: float) -> None:
        self._settings.set_float(f"{_SETTINGS_PREFIX}/anchor_smoothing", value)
        self._tm.set_xr_anchor_smoothing_time(value)

    @profile_edit
    def _on_anchor_fixed_height_changed(self, fixed: bool) -> None:
        self._settings.set_bool(f"{_SETTINGS_PREFIX}/anchor_fixed_height", fixed)
        self._tm.set_xr_anchor_fixed_height(fixed)

    @profile_edit
    def _on_marker_scale_changed(self, value: float) -> None:
        self._mm.set_frame_scale(value)

    def collect_profile(self) -> TeleopSettingsProfile:
        """Collect the current session panel values into a teleop settings profile.

        Returns:
            Teleop settings profile section.
        """
        coordinate_system = CoordinateSystem.ISAAC_SIM.value
        if self._coord_system_combo is not None:
            index = self._coord_system_combo.model.get_item_value_model().get_value_as_int()
            if 0 <= index < len(_COORD_SYSTEMS):
                coordinate_system = _COORD_SYSTEMS[index][1].value

        anchor_rotation_mode = AnchorRotationMode.FIXED.value
        if self._anchor_rotation_combo is not None:
            index = self._anchor_rotation_combo.model.get_item_value_model().get_value_as_int()
            if 0 <= index < len(_ROTATION_MODES):
                anchor_rotation_mode = _ROTATION_MODES[index][1].value

        tracking_space_path = (
            self._tracking_space_field.model.get_value_as_string() if self._tracking_space_field else ""
        )
        anchor_x = self._anchor_x_field.model.get_value_as_float() if self._anchor_x_field else 0.0
        anchor_y = self._anchor_y_field.model.get_value_as_float() if self._anchor_y_field else 0.0
        anchor_z = self._anchor_z_field.model.get_value_as_float() if self._anchor_z_field else 0.0
        anchor_smoothing = (
            self._anchor_smoothing_slider.model.get_value_as_float() if self._anchor_smoothing_slider else 1.0
        )
        anchor_fixed_height = (
            self._anchor_fixed_height_cb.model.get_value_as_bool() if self._anchor_fixed_height_cb else True
        )

        return TeleopSettingsProfile(
            coordinate_system=coordinate_system,
            tracking_space_enabled=self._tracking_space_intended_active,
            tracking_space_path=tracking_space_path,
            marker_scale=self._mm.frame_scale,
            marker_axes_visible=self._mm.frames_visible,
            controller_meshes_visible=self._mm.controller_meshes_visible,
            anchor_x=anchor_x,
            anchor_y=anchor_y,
            anchor_z=anchor_z,
            anchor_rotation_mode=anchor_rotation_mode,
            anchor_smoothing=anchor_smoothing,
            anchor_fixed_height=anchor_fixed_height,
        )

    def render_profile(self, profile: TeleopSettingsProfile) -> None:
        """Refresh this view from the shared core profile."""
        with self._rendering():
            for name, choices, value in (
                ("_coord_system_combo", _COORD_SYSTEMS, profile.coordinate_system),
                ("_anchor_rotation_combo", _ROTATION_MODES, profile.anchor_rotation_mode),
            ):
                index = next((i for i, (_, item) in enumerate(choices) if item.value == value), 0)
                getattr(self, name).model.get_item_value_model().set_value(index)
            for name, value in (
                ("_axes_cb", profile.marker_axes_visible),
                ("_controller_meshes_cb", profile.controller_meshes_visible),
                ("_marker_scale_field", profile.marker_scale),
                ("_tracking_space_field", profile.tracking_space_path),
                ("_anchor_x_field", profile.anchor_x),
                ("_anchor_y_field", profile.anchor_y),
                ("_anchor_z_field", profile.anchor_z),
                ("_anchor_smoothing_slider", profile.anchor_smoothing),
                ("_anchor_fixed_height_cb", profile.anchor_fixed_height),
            ):
                field = getattr(self, name)
                if field is not None:
                    field.model.set_value(value)
            self._tracking_space_intended_active = profile.tracking_space_enabled
            self._sync_tracking_space_controls()
            self._sync_controller_mesh_controls()

    def sync_from_command(self, command: TeleopCommand, success: bool, message: str) -> None:
        """Update session UI after a teleop command execution.

        Only reacts to connection-related commands.  Timeline commands
        (START / STOP / RESET) are handled by the controller panels.

        Args:
            command: The :class:`TeleopCommand` that was executed.
            success: Whether the command succeeded.
            message: Human-readable result.
        """
        self._sync_ui()
        if command == TeleopCommand.DISCONNECT and success:
            self.clear_movement_inputs()
            self._set_status(self._idle_status_text())

        if command == TeleopCommand.CONNECT:
            if success and self._tm.is_live_tracking:
                if (
                    self._tracking_space_intended_active
                    and self._tracking_space_field
                    and self._tracking_space_field.model.get_value_as_string().strip()
                ):
                    self._set_tracking_space()
                self._set_status("Connected", emit_terminal=True)

    def _on_session_status_changed(self, message: str) -> None:
        """Display a live input connection or data-status change."""
        self._sync_ui()
        self._set_status(message, emit_terminal=True)

    # ------------------------------------------------------------------
    # Connection callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_connect(self) -> None:
        if self._tm.debug_tracking_enabled or self._tm.is_connected:
            return
        if not app_utils.is_stopped():
            self._set_status("Stop the simulation before connecting VR")
            return
        if not self._capabilities.live_input:
            self._set_status(self._capabilities.native_input_unavailable_reason, emit_terminal=True)
            return
        if not stage_utils.is_stage_set() and omni.usd.get_context().get_stage() is None:
            self._set_status("No stage", emit_terminal=True)
            return
        if stage_utils.is_stage_loading():
            self._set_status("Stage loading", emit_terminal=True)
            return

        success, message = self._tm.execute_command(TeleopCommand.CONNECT)
        if not success:
            self._set_status(message, emit_terminal=True)

    @profile_edit
    def _on_disconnect(self) -> None:
        success, message = self._tm.execute_command(TeleopCommand.DISCONNECT)
        if not success:
            self._set_status(message, emit_terminal=True)

    def reset_ui(self) -> None:
        """Reset all UI widgets to the disconnected/idle state."""
        self._set_status(self._idle_status_text(), emit_terminal=True)
        self._sync_ui()
        self._tm.disable_tracking_space()
        set_status(self._tracking_space_status, "", CLR_DIM)
        self._sync_tracking_space_controls()

    def on_stage_closed(self) -> None:
        """Clear stage-bound runtime state while preserving the configured profile in the UI."""
        self.clear_movement_inputs()
        for model in self._hand_models.values():
            model.set_value(0.0)
        self._set_status(self._idle_status_text())
        self._sync_ui()
        if self._tracking_space_field and self._tracking_space_field.model.get_value_as_string().strip():
            set_status(
                self._tracking_space_status,
                "Anchor retained",
                CLR_YELLOW,
            )
        else:
            set_status(self._tracking_space_status, "", CLR_DIM)
        self._sync_tracking_space_controls()

    @profile_edit
    def _on_coord_system_changed(self, index: int) -> None:
        if 0 <= index < len(_COORD_SYSTEMS):
            _, system = _COORD_SYSTEMS[index]
            self._tm.set_coordinate_system(system)

    def _set_status(self, text: str, emit_terminal: bool = False) -> None:
        if self._status_label:
            if self._status_label.text == text:
                return
            self._status_label.text = text
            if "no data" in text.lower() or "unavailable" in text.lower():
                self._status_label.style = {"color": CLR_YELLOW}
            elif self._tm.is_connected or self._tm.debug_tracking_enabled:
                self._status_label.style = {"color": CLR_GREEN}
            else:
                self._status_label.style = {"color": CLR_RED}
        if text and emit_terminal:
            print(f"[Teleop][{_PANEL_NAME}] {text}")

    def _on_timeline_changed(self, _event: object) -> None:
        self._sync_ui()

    def _on_timeline_paused(self, _event: object) -> None:
        self.clear_movement_inputs()
        self._sync_ui()

    def _sync_ui(self) -> None:
        self._sync_controller_mesh_controls()
        connected = self._tm.is_connected
        manual = self._tm.debug_tracking_enabled
        stopped = app_utils.is_stopped()
        if self._connect_btn:
            self._connect_btn.text = (
                "Disconnect replay"
                if connected and self._tm.input_mode == TeleopInputMode.MCAP_REPLAY
                else "Disconnect" if connected else "Connect"
            )
            self._connect_btn.enabled = not manual and (connected or (self._capabilities.live_input and stopped))
            self._connect_btn.tooltip = (
                "Disable Manual Control before connecting VR"
                if manual
                else (
                    "End the active input and stop the simulation"
                    if connected
                    else (
                        "Connect VR after starting CloudXR"
                        if self._capabilities.live_input
                        else self._capabilities.native_input_unavailable_reason
                    )
                )
            )
        if manual:
            self._set_status("Manual control enabled")
        if self._transform_backend_combo:
            self._transform_backend_combo.enabled = not connected and stopped
        if self._manual_enable_btn:
            self._manual_enable_btn.text = "Disable" if manual else "Enable"
            self._manual_enable_btn.enabled = manual or (self._capabilities.debug_input and not connected and stopped)
            self._manual_enable_btn.tooltip = (
                "Disable manual control and stop motion"
                if manual
                else (
                    "Disconnect the active input before enabling manual control"
                    if connected
                    else (
                        "Stop the simulation before enabling manual control"
                        if not stopped
                        else "Control target poses and hand inputs without VR hardware"
                    )
                )
            )
        if self._manual_status_label:
            self._manual_status_label.text = "Manual control enabled" if manual else "Disabled"
            self._manual_status_label.style = {"color": CLR_GREEN if manual else CLR_DIM}
        if self._manual_inputs_frame:
            self._manual_inputs_frame.visible = manual
        for widget in self._movement_widgets:
            widget.enabled = manual
        if self._coord_system_combo:
            self._coord_system_combo.enabled = stopped
        if self._tracking_space_field:
            self._tracking_space_field.enabled = stopped
        for button in (
            self._tracking_space_select_btn,
            self._tracking_space_delete_btn,
            self._tracking_space_toggle_btn,
        ):
            if button:
                button.enabled = stopped
        for widget in (
            self._anchor_x_field,
            self._anchor_y_field,
            self._anchor_z_field,
            self._anchor_rotation_combo,
            self._anchor_smoothing_slider,
            self._anchor_fixed_height_cb,
        ):
            if widget:
                widget.enabled = stopped
        for button in self._tracking_reset_buttons:
            button.enabled = stopped
        manual_inputs_enabled = manual
        for widget in self._manual_input_widgets:
            widget.enabled = manual_inputs_enabled
        if self._manual_carry_cb:
            carry_available = self._tm.carry_tracking_space_available
            self._manual_carry_cb.enabled = manual_inputs_enabled and carry_available
            carry_enabled = self._tm.carry_tracking_space_enabled
            if self._manual_carry_cb.model.get_value_as_bool() != carry_enabled:
                self._manual_carry_cb.model.set_value(carry_enabled)

    def destroy(self) -> None:
        """Release timeline subscriptions when the Teleop window closes."""
        self._status_detach()
        self.clear_movement_inputs()
        self._timeline_play_sub = None
        self._timeline_stop_sub = None
        self._timeline_pause_sub = None

    def _idle_status_text(self) -> str:
        """Return the disconnected status appropriate for available inputs."""
        if self._capabilities.live_input:
            return "VR disconnected"
        return "VR unavailable; manual control available"
