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

"""Display controls for drop-line depth cues."""

from __future__ import annotations

import carb.eventdispatcher
import carb.settings
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.replicator.teleop import (
    MarkersManager,
    TeleopManager,
    VisualCueSideProfile,
    VisualCuesManager,
    VisualCuesProfile,
)
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime
from pxr import Sdf, Tf, Usd, UsdGeom

from .profile_binding import ProfilePanelMixin, profile_edit
from .ui_helpers import INDENT, ROW_HEIGHT, ROW_SPACING, build_prim_path_row, build_reset_button

_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.teleop/visual_cues"


class VisualCuesPanel(ProfilePanelMixin):
    """Inline visual controls with explicit paths and default hand-marker sources.

    Args:
        visual_cues_manager: Manager owning the cue geometry.
        teleop_manager: Unused; accepted for symmetry with the other panels.
        collapsed_states: Unused; accepted for symmetry with the other panels.
        runtime: Shared runtime whose profile edits are published, or None for a standalone panel.
        profile_section: Name of this panel's section in the teleop profile.
        rendering_profile: Suppress widget edits until :meth:`enable_profile_edits`.
    """

    def __init__(
        self,
        visual_cues_manager: VisualCuesManager,
        teleop_manager: TeleopManager,
        collapsed_states: dict,
        *,
        runtime: InteractiveTeleopRuntime | None = None,
        profile_section: str = "",
        rendering_profile: bool = False,
    ) -> None:
        del teleop_manager, collapsed_states
        self._init_profile_panel(runtime, profile_section, rendering_profile)
        self._vcm = visual_cues_manager
        self._settings = carb.settings.get_settings()
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/reference_z", VisualCuesManager.DEFAULT_REFERENCE_Z)
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/opacity", VisualCuesManager.DEFAULT_OPACITY)
        self._settings.set_default_float(f"{_SETTINGS_PREFIX}/size", VisualCuesManager.DEFAULT_SIZE)
        for side in ("left", "right"):
            self._settings.set_default_string(f"{_SETTINGS_PREFIX}/{side}/prim_path", MarkersManager.MARKER_PATHS[side])
            self._settings.set_default_bool(f"{_SETTINGS_PREFIX}/{side}/enabled", False)
        self._custom_paths = {
            side: self._settings.get_as_string(f"{_SETTINGS_PREFIX}/{side}/prim_path") for side in ("left", "right")
        }
        self._desired_enabled = {
            side: self._settings.get_as_bool(f"{_SETTINGS_PREFIX}/{side}/enabled") for side in ("left", "right")
        }
        self._activation_allowed = True
        self._resolved_paths = {"left": "", "right": ""}
        self._widgets: dict[str, dict] = {"left": {}, "right": {}}
        self._visibility_cb: ui.CheckBox | None = None
        self._reference_z_field: ui.FloatDrag | None = None
        self._opacity_slider: ui.FloatDrag | None = None
        self._size_field: ui.FloatDrag | None = None
        self._updating_controls = False
        self._resolve_stage = False
        self._observed_stage: Usd.Stage | None = None
        self._usd_notice_listener = None
        self._deferred_refresh_subscription = None
        self._stage_opened_subscription = None
        self._stage_closing_subscription = None

    def build(self) -> None:
        """Build the checkbox, compact appearance controls, and per-side paths."""
        with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
            ui.Spacer(width=INDENT)
            self._visibility_cb = ui.CheckBox(width=20, identifier="teleop_visual_cues")
            self._visibility_cb.model.add_value_changed_fn(
                lambda model: self._on_visibility_changed(model.get_value_as_bool())
            )
            ui.Label("Visual cues", width=110)
            ui.Label("Ground Z", width=65, tooltip="World Z plane where drop lines end; targets below it have no line.")
            self._reference_z_field = ui.FloatDrag(min=-1000.0, max=1000.0, step=0.01, width=60)
            self._reference_z_field.model.set_value(self._load_float("reference_z"))
            self._reference_z_field.model.add_value_changed_fn(
                lambda model: self._on_reference_z_changed(model.get_value_as_float())
            )
            build_reset_button(
                clicked_fn=lambda: self._reference_z_field.model.set_value(VisualCuesManager.DEFAULT_REFERENCE_Z),
                tooltip=f"Reset ground Z to {VisualCuesManager.DEFAULT_REFERENCE_Z:g}",
                tracked_values=((self._reference_z_field.model, VisualCuesManager.DEFAULT_REFERENCE_Z),),
                identifier="teleop_cue_ground_z_reset",
            )
            ui.Label("Opacity", width=55)
            self._opacity_slider = ui.FloatDrag(min=0.05, max=1.0, step=0.01, width=55)
            self._opacity_slider.model.set_value(self._load_float("opacity"))
            self._opacity_slider.model.add_value_changed_fn(
                lambda model: self._on_opacity_changed(model.get_value_as_float())
            )
            build_reset_button(
                clicked_fn=lambda: self._opacity_slider.model.set_value(VisualCuesManager.DEFAULT_OPACITY),
                tooltip=f"Reset opacity to {VisualCuesManager.DEFAULT_OPACITY:g}",
                tracked_values=((self._opacity_slider.model, VisualCuesManager.DEFAULT_OPACITY),),
                identifier="teleop_cue_opacity_reset",
            )
            ui.Label("Scale", width=40, tooltip="Visual scale controlling drop-line thickness.")
            self._size_field = ui.FloatDrag(min=VisualCuesManager.MIN_SIZE, max=1.0, step=0.005, width=60)
            self._size_field.model.set_value(self._load_float("size"))
            self._size_field.model.add_value_changed_fn(lambda model: self._on_size_changed(model.get_value_as_float()))
            build_reset_button(
                clicked_fn=lambda: self._size_field.model.set_value(VisualCuesManager.DEFAULT_SIZE),
                tooltip=f"Reset cue scale to {VisualCuesManager.DEFAULT_SIZE:g}",
                tracked_values=((self._size_field.model, VisualCuesManager.DEFAULT_SIZE),),
                identifier="teleop_cue_scale_reset",
            )
            ui.Spacer()
        for side in ("left", "right"):
            path_buttons = {}
            field = build_prim_path_row(
                side.capitalize(),
                label_width=50,
                tooltip="Track a valid Xform prim. Reset restores the hand marker; delete disables this side.",
                reset_value=MarkersManager.MARKER_PATHS[side],
                reset_tooltip=f"Reset {side} cue to {MarkersManager.MARKER_PATHS[side]}",
                reset_identifier=f"teleop_cue_{side}_path_reset",
                buttons_out=path_buttons,
            )
            field.model.set_value(self._custom_paths[side])
            field.model.add_value_changed_fn(
                lambda model, selected=side: self._on_path_changed(selected, model.get_value_as_string())
            )
            self._widgets[side]["path"] = field
            self._widgets[side]["reset"] = path_buttons["reset"]
            self._widgets[side]["delete"] = path_buttons["delete"]
        self._apply_global_settings_from_ui()
        event_dispatcher = carb.eventdispatcher.get_eventdispatcher()
        context = omni.usd.get_context()
        self._stage_opened_subscription = event_dispatcher.observe_event(
            event_name=context.stage_event_name(omni.usd.StageEventType.OPENED),
            on_event=self._on_stage_opened,
            observer_name="isaacsim.replicator.teleop.ui.VisualCuesPanel.stage_opened",
        )
        self._stage_closing_subscription = event_dispatcher.observe_event(
            event_name=context.stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=self._on_stage_closing,
            observer_name="isaacsim.replicator.teleop.ui.VisualCuesPanel.stage_closing",
        )
        self._connect_stage()

    def _load_float(self, key: str) -> float:
        return self._settings.get_as_float(f"{_SETTINGS_PREFIX}/{key}")

    def _apply_global_settings_from_ui(self) -> None:
        if self._rendering_profile:
            return
        if self._reference_z_field is not None:
            self._vcm.set_reference_z(self._reference_z_field.model.get_value_as_float())
        if self._opacity_slider is not None:
            self._vcm.set_opacity(self._opacity_slider.model.get_value_as_float())
        if self._size_field is not None:
            self._vcm.set_size(self._size_field.model.get_value_as_float())

    @profile_edit
    def _on_reference_z_changed(self, value: float) -> None:
        self._settings.set_float(f"{_SETTINGS_PREFIX}/reference_z", value)
        self._vcm.set_reference_z(value)

    @profile_edit
    def _on_opacity_changed(self, value: float) -> None:
        self._settings.set_float(f"{_SETTINGS_PREFIX}/opacity", value)
        self._vcm.set_opacity(value)

    @profile_edit
    def _on_size_changed(self, value: float) -> None:
        self._settings.set_float(f"{_SETTINGS_PREFIX}/size", value)
        self._vcm.set_size(value)

    @profile_edit
    def _on_path_changed(self, side: str, path: str) -> None:
        if self._updating_controls:
            return
        self._custom_paths[side] = path.strip()
        self._settings.set_string(f"{_SETTINGS_PREFIX}/{side}/prim_path", self._custom_paths[side])
        self.refresh()

    @profile_edit
    def _on_visibility_changed(self, visible: bool) -> None:
        if self._updating_controls:
            return
        if visible and not any(self._resolve_path(side) for side in ("left", "right")):
            self.refresh()
            return
        self._activation_allowed = visible
        for side in ("left", "right"):
            self._desired_enabled[side] = visible
            self._settings.set_bool(f"{_SETTINGS_PREFIX}/{side}/enabled", visible)
        self.refresh()

    @staticmethod
    def _validate_override_path(path: str) -> bool:
        if not path or not Sdf.Path.IsValidPathString(path) or not Sdf.Path(path).IsAbsolutePath():
            return False
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return False
        prim = stage.GetPrimAtPath(path)
        return bool(prim and prim.IsValid() and prim.IsA(UsdGeom.Xformable))

    def _resolve_path(self, side: str) -> str:
        if not self._resolve_stage:
            return ""
        path = self._custom_paths[side]
        return path if self._validate_override_path(path) else ""

    def refresh(self) -> None:
        """Resolve cue sources and update availability without creating target frames."""
        if self._visibility_cb is None:
            return
        paths = {side: self._resolve_path(side) for side in ("left", "right")}
        for side, path in paths.items():
            if path != self._resolved_paths[side]:
                self._vcm.hide_side(side)
                self._resolved_paths[side] = path
                self._vcm.set_override_prim_path(side, path)
            if self._activation_allowed and self._desired_enabled[side] and path:
                self._vcm.show_side(side)
            elif self._vcm.is_side_active(side):
                self._vcm.hide_side(side)
        self._updating_controls = True
        try:
            available = any(paths.values())
            self._visibility_cb.enabled = available
            self._visibility_cb.tooltip = (
                "Show drop lines for available left and right targets."
                if available
                else "Assign a valid Xform prim or create target frames to enable visual cues."
            )
            active = any(self._vcm.is_side_active(side) for side in ("left", "right"))
            if self._visibility_cb.model.get_value_as_bool() != active:
                self._visibility_cb.model.set_value(active)
            for side, path in paths.items():
                field = self._widgets[side].get("path")
                if field is not None:
                    display_path = self._custom_paths[side] or path
                    if field.model.get_value_as_string() != display_path:
                        field.model.set_value(display_path)
                    field.tooltip = (
                        "Cue target Xform prim. Reset restores the hand marker; delete clears and disables this side."
                    )
        finally:
            self._updating_controls = False

    def _connect_stage(self) -> None:
        """Observe structural changes on the current stage and resolve cue sources."""
        self._disconnect_stage()
        self._resolve_stage = False
        context = omni.usd.get_context()
        stage = context.get_stage()
        if context.get_stage_state() != omni.usd.StageState.OPENED or stage is None:
            self.refresh()
            return

        self._observed_stage = stage
        self._usd_notice_listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, self._on_usd_objects_changed, stage)
        if stage_utils.is_stage_loading():
            self._schedule_refresh()
            return

        self._resolve_stage = True
        self.refresh()

    def _disconnect_stage(self) -> None:
        """Release the stage notice and any queued availability refresh."""
        if self._usd_notice_listener is not None:
            self._usd_notice_listener.Revoke()
            self._usd_notice_listener = None
        if self._deferred_refresh_subscription is not None:
            self._deferred_refresh_subscription.reset()
            self._deferred_refresh_subscription = None
        self._observed_stage = None

    def _on_stage_opened(self, _event: object) -> None:
        """Connect source availability tracking to the opened stage."""
        self._connect_stage()

    def _on_stage_closing(self, _event: object) -> None:
        """Stop resolving cue sources before the stage becomes unsafe to access."""
        self._activation_allowed = False
        self._resolve_stage = False
        self._disconnect_stage()

    def _on_usd_objects_changed(self, notice: Usd.Notice.ObjectsChanged, sender: Usd.Stage) -> None:
        """Queue a source refresh after a configured prim is structurally resynced."""
        if sender != self._observed_stage:
            return
        source_paths = []
        for path_text in set(self._custom_paths.values()):
            if not Sdf.Path.IsValidPathString(path_text):
                continue
            path = Sdf.Path(path_text)
            if path.IsAbsolutePath():
                source_paths.append(path)
        for changed_path in notice.GetResyncedPaths():
            changed_prim_path = changed_path.GetPrimPath()
            if any(source_path.HasPrefix(changed_prim_path) for source_path in source_paths):
                self._schedule_refresh()
                return

    def _schedule_refresh(self) -> None:
        """Queue one availability refresh on a safe app update."""
        if self._deferred_refresh_subscription is not None:
            return
        self._deferred_refresh_subscription = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
            on_event=self._on_deferred_refresh,
            observer_name="isaacsim.replicator.teleop.ui.VisualCuesPanel.deferred_refresh",
        )

    def _on_deferred_refresh(self, _event: object) -> None:
        """Refresh cue availability after USD has processed a structural change."""
        subscription = self._deferred_refresh_subscription
        self._deferred_refresh_subscription = None
        if subscription is not None:
            subscription.reset()

        context = omni.usd.get_context()
        if context.get_stage_state() != omni.usd.StageState.OPENED or context.get_stage() != self._observed_stage:
            return
        if stage_utils.is_stage_loading():
            self._schedule_refresh()
            return

        self._resolve_stage = True
        self.refresh()

    def collect_profile(self) -> VisualCuesProfile:
        """Collect settings, saving cleared sources as disabled for unambiguous reloads."""
        return VisualCuesProfile(
            reference_z=self._reference_z_field.model.get_value_as_float() if self._reference_z_field else 0.0,
            opacity=(
                self._opacity_slider.model.get_value_as_float()
                if self._opacity_slider
                else VisualCuesManager.DEFAULT_OPACITY
            ),
            size=self._size_field.model.get_value_as_float() if self._size_field else VisualCuesManager.DEFAULT_SIZE,
            left=VisualCueSideProfile(
                enabled=self._desired_enabled["left"] and bool(self._custom_paths["left"]),
                prim_path=self._custom_paths["left"],
            ),
            right=VisualCueSideProfile(
                enabled=self._desired_enabled["right"] and bool(self._custom_paths["right"]),
                prim_path=self._custom_paths["right"],
            ),
        )

    def render_profile(self, profile: VisualCuesProfile) -> None:
        """Refresh this view from the shared core profile."""
        with self._rendering():
            for key in ("reference_z", "size"):
                getattr(self, f"_{key}_field").model.set_value(getattr(profile, key))
            self._opacity_slider.model.set_value(profile.opacity)
            for side in ("left", "right"):
                section = getattr(profile, side)
                self._custom_paths[side] = section.prim_path or (
                    MarkersManager.MARKER_PATHS[side] if section.enabled else ""
                )
                self._desired_enabled[side] = section.enabled
            self.refresh()

    def apply_profile(self, profile: VisualCuesProfile, *, resolve_stage: bool = True) -> None:
        """Apply saved cue settings and defer unresolved paths until the stage is ready."""
        self._activation_allowed = True
        self._resolve_stage = resolve_stage
        for key, field, value in (
            ("reference_z", self._reference_z_field, profile.reference_z),
            ("opacity", self._opacity_slider, profile.opacity),
            ("size", self._size_field, profile.size),
        ):
            if field is not None:
                field.model.set_value(value)
            self._settings.set_float(f"{_SETTINGS_PREFIX}/{key}", value)
        self._apply_global_settings_from_ui()
        for side in ("left", "right"):
            saved = getattr(profile, side)
            path = saved.prim_path.strip()
            # Enabled cues with implicit sources in older profiles followed the
            # controller input. Newly cleared paths are saved as disabled.
            self._custom_paths[side] = path or (MarkersManager.MARKER_PATHS[side] if saved.enabled else "")
            self._desired_enabled[side] = saved.enabled
            self._settings.set_string(f"{_SETTINGS_PREFIX}/{side}/prim_path", self._custom_paths[side])
            self._settings.set_bool(f"{_SETTINGS_PREFIX}/{side}/enabled", saved.enabled)
        self.refresh()

    def on_stage_closed(self) -> None:
        """Release stage geometry while retaining explicit paths and visibility intent."""
        self._activation_allowed = False
        self._resolve_stage = False
        self._disconnect_stage()
        self._vcm.clear_cached_state()
        self._resolved_paths = {"left": "", "right": ""}
        self.refresh()

    def reset_ui(self) -> None:
        """Hide cues and clear the visibility request while keeping target settings."""
        self._on_visibility_changed(False)

    def destroy(self) -> None:
        """Release the source-availability observer and cue geometry."""
        self._disconnect_stage()
        for subscription_name in ("_stage_opened_subscription", "_stage_closing_subscription"):
            subscription = getattr(self, subscription_name)
            if subscription is not None:
                subscription.reset()
                setattr(self, subscription_name, None)
        if self._runtime is None:
            self._vcm.hide_all()
