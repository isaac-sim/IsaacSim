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

"""Behavior shared by the per-side floating and IK controller panels."""

from __future__ import annotations

import omni.ui as ui
from isaacsim.replicator.teleop.controllers._utils import DEFAULT_ROTATION_OFFSET_DEG
from omni.kit.window.property.templates import LABEL_WIDTH

from .profile_binding import ProfilePanelMixin, profile_edit
from .ui_helpers import (
    CLR_YELLOW,
    INDENT,
    OFFSET_AXIS_LABEL_WIDTH,
    OFFSET_FIELD_WIDTH,
    ROW_HEIGHT,
    ROW_SPACING,
    set_status,
)

AXES = ("x", "y", "z")
SIDES = ("left", "right")
_POSITION_OFFSET_TOOLTIP = "Controller-local XYZ translation in stage units; applied before rotation offsets."


class SideControllerPanel(ProfilePanelMixin):
    """Rotation and position offsets, persistent settings, and profile rendering for a left/right panel.

    Subclasses provide ``_SETTINGS_PREFIX``, ``_ROTATION_PREFIX`` (the profile key prefix of the rotation
    offsets), the ``_controller`` property, ``_set_rotation_offsets``, and the per-side widget and
    state dictionaries (``_widgets``, ``_configured``, ``_desired_enabled``) before building widgets.
    """

    _SETTINGS_PREFIX: str
    _ROTATION_PREFIX: str

    # ------------------------------------------------------------------
    # Persistent settings
    # ------------------------------------------------------------------

    def _save(self, side: str, key: str, value: object) -> None:
        path = f"{self._SETTINGS_PREFIX}/{side}/{key}"
        if isinstance(value, str):
            self._settings.set_string(path, value)
        elif isinstance(value, (int, bool)):
            self._settings.set_int(path, int(value))
        elif isinstance(value, float):
            self._settings.set_float(path, value)

    def _load_str(self, side: str, key: str) -> str:
        return self._settings.get_as_string(f"{self._SETTINGS_PREFIX}/{side}/{key}") or ""

    def _register_setting_defaults(self, side: str, **extra: str) -> None:
        """Register persistent defaults for the path and rotation offsets of one side.

        Args:
            side: Controller side.
            **extra: Additional string defaults keyed by setting name.
        """
        self._settings.set_default_string(f"{self._SETTINGS_PREFIX}/{side}/path", "")
        for axis in AXES:
            self._settings.set_default_float(
                f"{self._SETTINGS_PREFIX}/{side}/{self._ROTATION_PREFIX}_{axis}_deg", float(DEFAULT_ROTATION_OFFSET_DEG)
            )
        for key, value in extra.items():
            self._settings.set_default_string(f"{self._SETTINGS_PREFIX}/{side}/{key}", value)

    # ------------------------------------------------------------------
    # Widgets
    # ------------------------------------------------------------------

    def _get_field(self, side: str, key: str) -> object:
        """Return the widget stored under the given key for this side.

        Args:
            side: Controller side containing the widget.
            key: Widget key to read.

        Returns:
            Stored widget, or None if the key is not present.
        """
        return self._widgets[side].get(key)

    def _get_path(self, side: str) -> str:
        field = self._get_field(side, "path")
        return field.model.get_value_as_string() if field else ""

    def _build_offset_rows(self, side: str, rotation_label: str, rotation_tooltip: str) -> None:
        """Build the rotation-offset and position-offset rows of one side.

        Args:
            side: Controller side owning the rows.
            rotation_label: Label of the rotation row.
            rotation_tooltip: Tooltip of the rotation row label.
        """
        widgets = self._widgets[side]
        with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
            ui.Spacer(width=INDENT)
            ui.Label(rotation_label, width=LABEL_WIDTH, tooltip=rotation_tooltip)
            for axis in AXES:
                ui.Label(f"{axis.upper()}:", width=OFFSET_AXIS_LABEL_WIDTH)
                drag = ui.FloatDrag(width=OFFSET_FIELD_WIDTH, step=0.1)
                drag.model.set_value(0.0)
                drag.model.add_value_changed_fn(
                    lambda model, s=side, a=axis: self._on_rotation_offset_changed(s, a, model.as_float)
                )
                widgets[f"rot_{axis}_drag"] = drag
            self._apply_rotation_offsets(side)
        with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
            ui.Spacer(width=INDENT)
            ui.Label("Target offset:", width=LABEL_WIDTH, tooltip=_POSITION_OFFSET_TOOLTIP)
            for axis in AXES:
                ui.Label(axis.upper(), width=OFFSET_AXIS_LABEL_WIDTH)
                drag = ui.FloatDrag(width=OFFSET_FIELD_WIDTH, step=0.001)
                drag.model.add_value_changed_fn(lambda _model, s=side: self._apply_position_offsets(s))
                widgets[f"pos_{axis}"] = drag

    def _get_rotation_offset_value(self, side: str, axis: str) -> float:
        drag = self._get_field(side, f"rot_{axis}_drag")
        return drag.model.as_float if drag else 0.0

    def _set_rotation_offset(self, side: str, axis: str, degrees: float) -> None:
        drag = self._get_field(side, f"rot_{axis}_drag")
        if drag:
            drag.model.set_value(float(degrees))

    def _hydrate_offsets(self, side: str, cfg: dict) -> None:
        """Populate the offset widgets from profile settings.

        Args:
            side: Controller side to populate.
            cfg: Profile settings for the side.
        """
        for axis in AXES:
            key = f"{self._ROTATION_PREFIX}_{axis}_deg"
            degrees = float(cfg.get(key, DEFAULT_ROTATION_OFFSET_DEG))
            self._set_rotation_offset(side, axis, degrees)
            self._save(side, key, degrees)
        for axis in AXES:
            self._get_field(side, f"pos_{axis}").model.set_value(float(cfg.get(f"target_pos_{axis}", 0.0)))

    def _collect_offset_settings(self, side: str) -> dict:
        """Read the offset widgets into profile settings.

        Args:
            side: Controller side to read.

        Returns:
            Rotation and position offset settings for the side.
        """
        settings = {}
        for axis in AXES:
            settings[f"{self._ROTATION_PREFIX}_{axis}_deg"] = self._get_rotation_offset_value(side, axis)
        for axis in AXES:
            settings[f"target_pos_{axis}"] = self._get_field(side, f"pos_{axis}").model.as_float
        return settings

    # ------------------------------------------------------------------
    # Edits
    # ------------------------------------------------------------------

    @property
    def _controller(self) -> object:
        raise NotImplementedError

    def _set_rotation_offsets(self, side: str, x_deg: float, y_deg: float, z_deg: float) -> None:
        raise NotImplementedError

    @profile_edit
    def _apply_rotation_offsets(self, side: str) -> None:
        self._set_rotation_offsets(side, *(self._get_rotation_offset_value(side, axis) for axis in AXES))

    @profile_edit
    def _apply_position_offsets(self, side: str) -> None:
        values = tuple(self._get_field(side, f"pos_{axis}").model.as_float for axis in AXES)
        self._controller.set_target_position_offset(side, values)

    @profile_edit
    def _on_rotation_offset_changed(self, side: str, axis: str, degrees: float) -> None:
        self._save(side, f"{self._ROTATION_PREFIX}_{axis}_deg", degrees)
        self._apply_rotation_offsets(side)

    # ------------------------------------------------------------------
    # Profile rendering
    # ------------------------------------------------------------------

    def _apply_config_to_side(self, side: str, cfg: dict) -> None:
        raise NotImplementedError

    def _sync_side_controls(self, side: str) -> None:
        raise NotImplementedError

    def _render_side_extras(self, side: str, settings: dict) -> None:
        """Hook run after a side's widgets are hydrated and before its state is rendered."""

    def render_profile(self, profile: object) -> None:
        """Refresh widgets from core state without configuring or enabling controllers.

        Args:
            profile: Bimanual controller section of the shared teleop profile.
        """
        with self._rendering():
            for side in SIDES:
                section = getattr(profile, side)
                self._apply_config_to_side(side, section.settings)
                self._render_side_extras(side, section.settings)
                self._desired_enabled[side] = section.enabled
                self._configured[side] = self._runtime.configured[self._profile_section][side]
                issue = self._runtime.issues.get(f"{self._profile_section}.{side}", "")
                if issue:
                    set_status(self._get_field(side, "status"), f"Unresolved: {issue}", CLR_YELLOW)
                self._sync_side_controls(side)
