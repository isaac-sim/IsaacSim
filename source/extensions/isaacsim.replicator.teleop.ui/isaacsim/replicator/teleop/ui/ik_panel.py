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

"""IK controller panel - Jacobian-based differential IK for robot arm VR teleop.

Provides per-side (left/right) controls:
- Articulation prim path (auto-validates on change, populates EE links)
- End-effector link dropdown
- IK method selection (for position-based solver)
- End-effector local rotation offsets
- Enable / Disable button
- Live tracking verdict with the evidence behind it, from the runtime's own
  arm-move taxonomy (see :mod:`~isaacsim.replicator.teleop.arm_tracking`)
"""

from __future__ import annotations

import carb.eventdispatcher
import carb.settings
import omni.kit.app
import omni.timeline
import omni.ui as ui
from isaacsim.gui.components.ui_utils import get_style
from isaacsim.replicator.teleop import (
    BimanualControllerProfile,
    ControllerSideProfile,
    IKMethod,
    IKSolverType,
    IKValidationResult,
    RobotIKController,
    TeleopManager,
)
from isaacsim.replicator.teleop.arm_tracking import (
    ARM_STATUS_UNKNOWN,
    LIVE_ARM_STATUSES,
    LiveArmDiagnostics,
    format_arm_diagnostics,
)
from isaacsim.replicator.teleop.controllers.robot_ik import IK_METHOD_VALUE_MAP
from isaacsim.replicator.teleop.interactive_runtime import InteractiveTeleopRuntime
from omni.kit.window.property.templates import LABEL_WIDTH

from .controller_guide import build_controller_guide
from .profile_binding import profile_edit, profile_values
from .side_controller_panel import AXES, SideControllerPanel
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
    VerdictRow,
    VerdictStyle,
    build_prim_path_row,
)
from .ui_helpers import set_status as _set_status_base

_PANEL_NAME = "IK Controller"
_LOG_NAMESPACE = "IK"

# How each arm-move verdict is worded and coloured. Green is the arm doing what
# was asked; yellow names a problem the user can act on from the evidence beside
# it; red is reserved for the arm having stopped where it will stay. `unreachable`
# is worded as a property of the target rather than of the arm, because it is a
# task-authoring error and the fix is to move the target.
_ARM_VERDICT_STYLES = {
    "tracked": VerdictStyle("Tracking", CLR_GREEN),
    "unreachable": VerdictStyle("Out of reach", CLR_YELLOW),
    "singular": VerdictStyle("Singular", CLR_YELLOW),
    "limited": VerdictStyle("Joint limit", CLR_YELLOW),
    "untracked": VerdictStyle("Not arriving", CLR_RED),
    ARM_STATUS_UNKNOWN: VerdictStyle("Unknown", CLR_DIM),
}

# Tooltip on the verdict row, which says what the row is before any arm is driven.
_ARM_VERDICT_TOOLTIP = (
    "Live tracking verdict, from the same taxonomy a scripted arm move reports.\n"
    "Out of reach is a property of the target, not a fault in the arm - move the target.\n"
    "Unknown means the verdict needs the target held still and cannot be guessed."
)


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


_SETTINGS_PREFIX = "/persistent/exts/isaacsim.replicator.teleop/ik"


def _base_type_caveat(result: IKValidationResult) -> str:
    """Note that an arm was validated without its base type being observable.

    IK requires a fixed base, and the only reliable signal is the simulated
    Jacobian layout, so ``is_fixed_base`` is None while the timeline is stopped -
    which is the only state this panel configures an arm in. A mobile
    manipulator therefore validates cleanly here and is refused on the first
    press of Play, so the check that has not run yet is named rather than
    implied.

    Args:
        result: Validation result for one side.

    Returns:
        Short suffix for the status line, empty when the base type is known.
    """
    return "" if result.is_fixed_base is not None else " (fixed base checked on Play)"


class IKPanel(SideControllerPanel):
    """Panel for robot arm IK: path, EE link dropdown, tuning, enable/disable.

    Args:
        ik_controller: Controller backing robot IK tracking.
        teleop_manager: Shared teleop manager for controller state.
        collapsed_states: Mutable panel collapsed-state cache.
        runtime: Shared runtime whose profile edits are published, or None for a standalone panel.
        profile_section: Name of this panel's section in the teleop profile.
        rendering_profile: Suppress widget edits until :meth:`enable_profile_edits`.
    """

    _SETTINGS_PREFIX = _SETTINGS_PREFIX
    _ROTATION_PREFIX = "ee_rot"

    def __init__(
        self,
        ik_controller: RobotIKController,
        teleop_manager: TeleopManager,
        collapsed_states: dict,
        *,
        runtime: InteractiveTeleopRuntime | None = None,
        profile_section: str = "",
        rendering_profile: bool = False,
    ) -> None:
        self._init_profile_panel(runtime, profile_section, rendering_profile)
        self._ik = ik_controller
        self._tm = teleop_manager
        self._collapsed = collapsed_states
        self._settings = carb.settings.get_settings()

        self._widgets: dict[str, dict] = {"left": {}, "right": {}}
        self._updating_ee_combo: dict[str, bool] = {"left": False, "right": False}
        self._updating_solver_combo: dict[str, bool] = {"left": False, "right": False}
        self._updating_method_combo: dict[str, bool] = {"left": False, "right": False}
        self._updating_pink_qp_solver_combo: dict[str, bool] = {"left": False, "right": False}
        self._link_names: dict[str, list[str]] = {"left": [], "right": []}
        self._configured: dict[str, bool] = {"left": False, "right": False}
        self._desired_enabled: dict[str, bool] = {"left": False, "right": False}
        self._pending_ee_link: dict[str, str] = {"left": "", "right": ""}
        self._is_playing: bool = False
        self._page_visible = True
        self._panel_collapsed = bool(self._collapsed.get(_PANEL_NAME, True))
        self._diagnostics_visible = not self._panel_collapsed
        self._diagnostics: dict[str, LiveArmDiagnostics] = {
            side: LiveArmDiagnostics(ik_controller, side) for side in ("left", "right")
        }
        self._last_diagnostic_revisions = {"left": -1, "right": -1}
        self._update_sub = None
        event_dispatcher = carb.eventdispatcher.get_eventdispatcher()
        self._timeline_play_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_PLAY,
            on_event=self._on_timeline_play,
            observer_name="IKPanel._on_timeline_play",
        )
        self._timeline_stop_sub = event_dispatcher.observe_event(
            event_name=omni.timeline.GLOBAL_EVENT_STOP,
            on_event=self._on_timeline_stop,
            observer_name="IKPanel._on_timeline_stop",
        )

        self._available_solvers: list[IKSolverType] = []
        for s in IKSolverType:
            available, reason = self._ik.get_solver_availability(s)
            if available:
                self._available_solvers.append(s)

        all_pink_qp_solvers = list(self._ik.get_pink_qp_solver_names())
        self._pink_qp_solvers: list[str] = []
        self._pink_qp_unavailable: dict[str, str] = {}
        for solver_name in all_pink_qp_solvers:
            available, reason = self._ik.get_pink_qp_solver_availability(solver_name)
            if available:
                self._pink_qp_solvers.append(solver_name)
            else:
                self._pink_qp_unavailable[solver_name] = reason

        for side in ("left", "right"):
            defaults = {"ik_method": IKMethod.SVD.value}
            if self._pink_qp_solvers:
                defaults["pink_qp_solver"] = self._pink_qp_solvers[0]
            self._register_setting_defaults(side, **defaults)

    @property
    def _controller(self) -> RobotIKController:
        return self._ik

    def _set_rotation_offsets(self, side: str, x_deg: float, y_deg: float, z_deg: float) -> None:
        self._ik.set_ee_rotation_offsets(side, x_deg, y_deg, z_deg)

    # ------------------------------------------------------------------
    # Build
    # ------------------------------------------------------------------

    def build(self) -> None:
        """Build the IK controller panel UI."""
        frame = ui.CollapsableFrame(
            _PANEL_NAME,
            height=0,
            collapsed=self._collapsed.get(_PANEL_NAME, True),
            style=get_style(),
        )
        with frame:
            frame.set_collapsed_changed_fn(self._on_panel_collapsed)
            with ui.VStack(spacing=0):
                build_controller_guide("ik")
                self._build_arm_section("left")
                self._build_arm_section("right")

    @profile_edit
    def _on_panel_collapsed(self, collapsed: bool) -> None:
        """Update diagnostic sampling when the controller panel is collapsed."""
        self._collapsed[_PANEL_NAME] = collapsed
        self._panel_collapsed = collapsed
        self._set_diagnostics_sampling_visible(self._page_visible and not collapsed)

    # ------------------------------------------------------------------
    # Arm section builder
    # ------------------------------------------------------------------

    def _build_arm_section(self, side: str) -> None:
        """Build one arm section with all controls.

        Args:
            side: Controller side for the arm section.
        """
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
                    on_apply_clicked=lambda s=side: self._configure_side(s),
                    apply_tooltip="Validate and apply this articulation prim path",
                    buttons_out=path_btns,
                )
                w["configure_btn"] = path_btns.get("apply")
                w["plus_btn"] = path_btns.get("plus")
                w["del_btn"] = path_btns.get("delete")

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("EE Link:", width=LABEL_WIDTH, tooltip="End-effector link from the articulation")
                    w["ee_combo"] = ui.ComboBox(
                        0,
                        style={"ComboBox": {"font_size": 14}},
                        tooltip="Select the end-effector link for IK target",
                    )
                    w["ee_combo"].model.add_item_changed_fn(lambda m, _i, s=side: self._on_ee_changed(s))

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    ui.Label("Solver:", width=LABEL_WIDTH, tooltip="IK solver backend.")
                    solver_labels = [s.label for s in self._available_solvers]
                    w["solver_combo"] = ui.ComboBox(
                        0,
                        *solver_labels,
                        width=ui.Fraction(1),
                        tooltip="",
                    )
                    w["solver_combo"].model.add_item_changed_fn(
                        lambda m, _i, s=side: self._on_solver_changed(s, m.get_item_value_model().as_int)
                    )

                w["method_row"] = ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT)
                with w["method_row"]:
                    ui.Spacer(width=INDENT)
                    ui.Label(
                        "Method:",
                        width=LABEL_WIDTH,
                        tooltip="Jacobian inversion method (only for solvers that support it).",
                    )
                    w["method_combo"] = ui.ComboBox(
                        0,
                        *self._METHOD_NAMES,
                        width=ui.Fraction(1),
                        tooltip="",
                    )
                    w["method_combo"].model.add_item_changed_fn(
                        lambda m, _i, s=side: self._on_method_changed(s, m.get_item_value_model().as_int)
                    )
                    self._sync_method_combo(side)
                    self._refresh_solver_method_tooltips(side)

                self._build_offset_rows(
                    side,
                    "EE Rot:",
                    "Additional local rotation offset for the end-effector target.\n"
                    "Offsets are composed in local X -> Y -> Z order.\n"
                    "Live-editable during Play.",
                )

                tuning_key = f"{side_key}:Solver tuning"
                with ui.CollapsableFrame(
                    "Solver tuning",
                    height=0,
                    collapsed=self._collapsed.get(tuning_key, True),
                    style=get_style(),
                ) as tuning_frame:
                    tuning_frame.set_collapsed_changed_fn(lambda c, k=tuning_key: self._collapsed.__setitem__(k, c))
                    with ui.VStack(spacing=SECTION_SPACING, height=0):
                        for setting, label, default, maximum, tooltip in (
                            (
                                "scale",
                                "Step scale:",
                                self._ik.get_scale(side),
                                2.0,
                                "Position and LM trial-step multiplier. Zero pauses solver motion; joint-step limits still apply.",
                            ),
                            (
                                "damping",
                                "Damping:",
                                self._ik.get_damping(side),
                                2.0,
                                "DLS/LM regularization strength. Larger values reduce motion near singularities. Inactive for other methods.",
                            ),
                        ):
                            w[f"{setting}_row"] = ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT)
                            with w[f"{setting}_row"]:
                                ui.Spacer(width=INDENT)
                                ui.Label(label, width=LABEL_WIDTH, tooltip=tooltip)
                                w[setting] = ui.FloatDrag(
                                    min=1e-6 if setting == "damping" else 0.0,
                                    max=maximum,
                                    step=0.005,
                                    width=80,
                                    tooltip=tooltip,
                                )
                                w[setting].model.set_value(default)
                                w[setting].model.add_value_changed_fn(
                                    lambda model, name=setting, s=side: self._on_numeric_changed(
                                        s, name, model.as_float
                                    )
                                )
                        w["gain_row"] = ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT, visible=False)
                        with w["gain_row"]:
                            ui.Spacer(width=INDENT)
                            ui.Label(
                                "Gain:",
                                width=30,
                                tooltip=(
                                    "Velocity-based IK gain (only for Velocity solver).\n"
                                    "Controls how aggressively the EE tracks the VR target:\n"
                                    "  1-5: smooth, conservative tracking\n"
                                    "  10-20: fast, aggressive tracking\n"
                                    "  >30: may overshoot or oscillate"
                                ),
                            )
                            w["gain"] = ui.FloatDrag(min=0.1, max=50.0, step=0.5, width=65)
                            w["gain"].model.set_value(self._ik.get_gain(side))
                            w["gain"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(s, "gain", m.get_value_as_float())
                            )

                        with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                            ui.Spacer(width=INDENT)
                            ui.Label(
                                "Smoothing (s):",
                                width=90,
                                tooltip=(
                                    "Target smoothing time constant in seconds.\n"
                                    "Zero disables filtering. Larger values reduce jitter and add delay."
                                ),
                            )
                            w["target_smoothing_time"] = ui.FloatDrag(min=0.0, max=10.0, step=0.01, width=65)
                            w["target_smoothing_time"].model.set_value(0.0)
                            w["target_smoothing_time"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(
                                    s, "target_smoothing_time", m.get_value_as_float()
                                )
                            )
                            ui.Label(
                                "Joint rate:",
                                width=90,
                                tooltip=(
                                    "Maximum commanded joint rate in rad/s for revolute joints, or m/s for prismatic joints.\n"
                                    "Zero disables the cap. Physics dt determines the allowed change each step.\n"
                                    "This limits target changes, not physical motor velocity or effort."
                                ),
                            )
                            w["max_joint_speed"] = ui.FloatDrag(min=0.0, max=100.0, step=0.1, width=65)
                            w["max_joint_speed"].model.set_value(0.0)
                            w["max_joint_speed"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(s, "max_joint_speed", m.get_value_as_float())
                            )

                        w["pink_row1"] = ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT, visible=False)
                        with w["pink_row1"]:
                            ui.Spacer(width=INDENT)
                            ui.Label("PINK:", width=35, tooltip="PINK-specific task tuning.")
                            ui.Label(
                                "Rate (1/s):",
                                width=60,
                                tooltip=(
                                    "PINK task response rate in inverse seconds.\n"
                                    "Higher values make the end-effector track more aggressively.\n"
                                    "Lower values make tracking softer/slower without filtering the target."
                                ),
                            )
                            w["pink_response_rate"] = ui.FloatDrag(min=0.01, max=5000.0, step=1.0, width=65)
                            w["pink_response_rate"].model.set_value(self._ik.get_pink_response_rate(side))
                            w["pink_response_rate"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(
                                    s, "pink_response_rate", m.get_value_as_float()
                                )
                            )
                            ui.Label(
                                "Posture:",
                                width=50,
                                tooltip=(
                                    "PINK posture regularization cost.\n"
                                    "Higher values keep the arm closer to its current posture.\n"
                                    "Lower values give the end-effector task more freedom."
                                ),
                            )
                            w["pink_posture_cost"] = ui.FloatDrag(min=0.0, max=0.1, step=0.001, width=70)
                            w["pink_posture_cost"].model.set_value(self._ik.get_pink_posture_cost(side))
                            w["pink_posture_cost"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(
                                    s, "pink_posture_cost", m.get_value_as_float()
                                )
                            )

                        w["pink_row2"] = ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT, visible=False)
                        with w["pink_row2"]:
                            ui.Spacer(width=INDENT)
                            ui.Spacer(width=35)
                            ui.Label(
                                "QP:",
                                width=25,
                                tooltip=(
                                    "PINK quadratic-program solver backend.\n"
                                    "Use this to compare solve quality and performance across QP solvers."
                                ),
                            )
                            pink_qp_solver_labels = [solver.upper() for solver in self._pink_qp_solvers]
                            qp_combo_tooltip = "Choose the PINK QP solver backend."
                            if self._pink_qp_unavailable:
                                unavailable_summary = ", ".join(sorted(self._pink_qp_unavailable))
                                qp_combo_tooltip += f"\nHidden (not importable): {unavailable_summary}"
                            w["pink_qp_solver"] = ui.ComboBox(
                                0,
                                *pink_qp_solver_labels,
                                width=70,
                                tooltip=qp_combo_tooltip,
                            )
                            w["pink_qp_solver"].model.add_item_changed_fn(
                                lambda m, _i, s=side: self._on_pink_qp_solver_changed(
                                    s, m.get_item_value_model().as_int
                                )
                            )
                            saved_pink_qp_solver = self._load_str(
                                side, "pink_qp_solver"
                            ) or self._ik.get_pink_qp_solver(side)
                            success, _ = self._ik.set_pink_qp_solver(side, saved_pink_qp_solver)
                            if not success:
                                self._ik.set_pink_qp_solver(side, self._ik.get_pink_qp_solver(side))
                            self._set_pink_qp_solver_combo(side, self._ik.get_pink_qp_solver(side))
                            ui.Label(
                                "LM Damp:",
                                width=60,
                                tooltip=(
                                    "PINK FrameTask damping.\n"
                                    "Higher values improve stability near hard configurations but slow response.\n"
                                    "Lower values are more reactive but may twitch more."
                                ),
                            )
                            w["pink_lm_damping"] = ui.FloatDrag(min=0.001, max=10.0, step=0.05, width=70)
                            w["pink_lm_damping"].model.set_value(self._ik.get_pink_lm_damping(side))
                            w["pink_lm_damping"].model.add_value_changed_fn(
                                lambda m, s=side: self._on_numeric_changed(s, "pink_lm_damping", m.get_value_as_float())
                            )

                with ui.HStack(spacing=ROW_SPACING, height=ROW_HEIGHT):
                    ui.Spacer(width=INDENT)
                    w["enable_btn"] = ui.Button(
                        "Enable",
                        width=55,
                        clicked_fn=lambda s=side: self._on_toggle(s),
                        tooltip="Enable/disable IK tracking for this arm",
                        enabled=False,
                    )
                    w["clear_btn"] = ui.Button(
                        "Clear",
                        width=45,
                        clicked_fn=lambda s=side: self._on_clear(s),
                        tooltip="Destroy solver and articulation resources (prim path is preserved)",
                        enabled=False,
                    )
                with ui.HStack(spacing=ROW_SPACING, height=STATUS_HEIGHT):
                    ui.Spacer(width=INDENT)
                    w["status"] = ui.Label("", style={"color": CLR_DIM}, word_wrap=True)

                w["verdict_row"] = VerdictRow(LIVE_ARM_STATUSES, _ARM_VERDICT_STYLES, label="Arm:")
                w["verdict_row"].build()
                w["verdict_row"].clear()

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def _get_ee_link_name(self, side: str) -> str:
        combo = self._get_field(side, "ee_combo")
        if combo is None:
            return ""
        names = self._link_names[side]
        idx = combo.model.get_item_value_model().get_value_as_int()
        if 0 <= idx < len(names):
            return names[idx]
        return ""

    def _set_combo_silent(self, side: str, guard_key: str, combo: object, value: int) -> None:
        """Set a combo box value without triggering its change callback.

        Args:
            side: Controller side owning the combo box.
            guard_key: Guard flag suffix used while updating.
            combo: Combo box widget to update.
            value: Combo box index to set.
        """
        guard = f"_updating_{guard_key}"
        flags = getattr(self, guard, None)
        if flags is None:
            return
        flags[side] = True
        try:
            combo.model.get_item_value_model().set_value(value)
        finally:
            flags[side] = False

    def _get_solver(self, side: str) -> IKSolverType:
        """Return the current solver type from the controller.

        Args:
            side: Controller side to query.

        Returns:
            Current solver type.
        """
        return self._ik.get_solver_type(side)

    def _get_selected_pink_qp_solver(self, side: str) -> str:
        combo = self._get_field(side, "pink_qp_solver")
        if combo is None:
            return self._ik.get_pink_qp_solver(side)
        idx = combo.model.get_item_value_model().get_value_as_int()
        if 0 <= idx < len(self._pink_qp_solvers):
            return self._pink_qp_solvers[idx]
        return self._ik.get_pink_qp_solver(side)

    def _set_pink_qp_solver_combo(self, side: str, solver_name: str) -> None:
        combo = self._get_field(side, "pink_qp_solver")
        if combo is None:
            return
        try:
            idx = self._pink_qp_solvers.index(solver_name)
        except ValueError:
            idx = 0
        self._set_combo_silent(side, "pink_qp_solver_combo", combo, idx)

    def _populate_ee_combo(self, side: str, link_names: list[str]) -> None:
        """Replace ComboBox items with the given link names.

        Args:
            side: Controller side owning the combo box.
            link_names: Link names to display.
        """
        self._link_names[side] = list(link_names)
        combo = self._get_field(side, "ee_combo")
        if combo is None:
            return
        self._updating_ee_combo[side] = True
        try:
            model = combo.model
            for child in model.get_item_children():
                model.remove_item(child)
            for name in link_names:
                model.append_child_item(None, ui.SimpleStringModel(name))
            if link_names:
                model.get_item_value_model().set_value(len(link_names) - 1)
        finally:
            self._updating_ee_combo[side] = False

    @profile_edit
    def _push_side_settings(self, side: str) -> None:
        """Push current widget values to the controller for one side.

        Args:
            side: Controller side to update.
        """
        path = self._get_path(side)
        if path:
            self._ik.set_articulation_path(side, path)
        self._ik.set_ee_link_name(side, self._get_ee_link_name(side))
        solver_combo = self._get_field(side, "solver_combo")
        if solver_combo:
            idx = solver_combo.model.get_item_value_model().get_value_as_int()
            if 0 <= idx < len(self._available_solvers):
                self._ik.set_solver_type(side, self._available_solvers[idx])
        self._ik.set_pink_qp_solver(side, self._get_selected_pink_qp_solver(side))
        method = self._get_selected_method(side)
        if method is not None:
            self._ik.set_ik_method(side, method)

    # ------------------------------------------------------------------
    # Timeline-driven UI locking
    # ------------------------------------------------------------------

    def _on_timeline_play(self, _event: object) -> None:
        self._is_playing = True
        for side in ("left", "right"):
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if not self._ik.is_running(side):
                continue
            # The articulation's base type is only observable once physics runs,
            # so this is the first moment a floating base can be named. A GUI
            # user configured the arm while the timeline was stopped and was
            # told nothing, because there was nothing to tell.
            result = self._ik.validate(side)
            if not result.valid:
                set_status(status, result.message, CLR_RED, emit_terminal=True, side=side)
                continue
            self._attach_diagnostics(side, result)
            set_status(status, "Active", CLR_GREEN, emit_terminal=True, side=side)

    def _on_timeline_stop(self, _event: object) -> None:
        self._is_playing = False
        for side in ("left", "right"):
            self._detach_diagnostics(side, preserve_workspace=True)
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if self._ik.is_configured(side):
                set_status(status, "Standby", CLR_YELLOW, emit_terminal=True, side=side)
            else:
                set_status(status, "", CLR_DIM)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------

    @profile_edit
    def _on_ee_changed(self, side: str) -> None:
        if self._updating_ee_combo.get(side, False):
            return
        self._apply_ee_selection(side, update_status=True)

    def _apply_ee_selection(self, side: str, update_status: bool) -> None:
        """Apply current EE selection to controller and optionally refresh status.

        Args:
            side: Controller side to update.
            update_status: Whether to refresh the status label.
        """
        ee_name = self._get_ee_link_name(side)
        self._ik.set_ee_link_name(side, ee_name)
        if ee_name:
            chain_dofs = self._ik.compute_arm_dofs(side)
            if chain_dofs is not None and chain_dofs > 0:
                self._ik.set_num_arm_dofs(side, chain_dofs)
        if not update_status:
            return
        result = self._ik.validate(side)
        status = self._get_field(side, "status")
        if result.valid:
            set_status(status, f"Configured - {result.message}", CLR_YELLOW)
        elif result.link_names:
            set_status(status, result.message, CLR_YELLOW)

    _METHOD_MAP = [
        IKMethod.DAMPED_LEAST_SQUARES,
        IKMethod.PSEUDOINVERSE,
        IKMethod.TRANSPOSE,
        IKMethod.SVD,
    ]
    _METHOD_NAMES = ["Damped LS", "Pseudoinverse", "Transpose", "SVD"]

    @profile_edit
    def _on_solver_changed(self, side: str, index: int) -> None:
        """Switch IK solver type without USD queries.

        Args:
            side: Controller side to update.
            index: Solver combo index.
        """
        if self._updating_solver_combo.get(side, False):
            return
        solver = self._available_solvers[index] if index < len(self._available_solvers) else IKSolverType.POSITION_BASED
        success, message = self._ik.set_solver_type(side, solver)
        status = self._get_field(side, "status")
        if not success:
            actual_solver = self._get_solver(side)
            solver_combo = self._get_field(side, "solver_combo")
            if solver_combo is not None and actual_solver in self._available_solvers:
                self._set_combo_silent(side, "solver_combo", solver_combo, self._available_solvers.index(actual_solver))
            set_status(status, message, CLR_RED, emit_terminal=True, side=side)
            self._sync_side_controls(side)
            return
        self._save(side, "solver", solver.value)
        if self._ik.is_running(side):
            set_status(status, message, CLR_GREEN, emit_terminal=True, side=side)
        self._sync_side_controls(side)

    @profile_edit
    def _set_method_from_string(self, side: str, method_str: str) -> None:
        method = IK_METHOD_VALUE_MAP.get(method_str)
        self._ik.set_ik_method(side, method if method is not None else IKMethod.SVD)

    def _get_selected_method(self, side: str) -> IKMethod | None:
        if not self._get_solver(side).supports_method:
            return None
        combo = self._get_field(side, "method_combo")
        if combo is None:
            return None
        idx = combo.model.get_item_value_model().get_value_as_int()
        if 0 <= idx < len(self._METHOD_MAP):
            return self._METHOD_MAP[idx]
        return IKMethod.SVD

    def _sync_method_combo(self, side: str) -> None:
        """Sync the method combo index to match the controller's current method.

        Args:
            side: Controller side to sync.
        """
        combo = self._get_field(side, "method_combo")
        if combo is None:
            return
        current = self._ik.get_ik_method(side)
        try:
            idx = self._METHOD_MAP.index(current)
        except ValueError:
            idx = len(self._METHOD_MAP) - 1
        current_idx = combo.model.get_item_value_model().get_value_as_int()
        if current_idx != idx:
            self._set_combo_silent(side, "method_combo", combo, idx)

    @profile_edit
    def _on_method_changed(self, side: str, index: int) -> None:
        if self._updating_method_combo.get(side, False):
            return
        if not self._get_solver(side).supports_method:
            return
        method = self._METHOD_MAP[index] if 0 <= index < len(self._METHOD_MAP) else IKMethod.SVD
        self._ik.set_ik_method(side, method)
        self._save(side, "ik_method", method.value)
        self._sync_side_controls(side)
        status = self._get_field(side, "status")
        if self._ik.is_running(side):
            set_status(status, f"Switched method to {method.value}", CLR_GREEN, emit_terminal=True, side=side)

    @profile_edit
    def _on_pink_qp_solver_changed(self, side: str, index: int) -> None:
        if self._updating_pink_qp_solver_combo.get(side, False):
            return
        if not self._pink_qp_solvers:
            return
        solver_name = (
            self._pink_qp_solvers[index] if 0 <= index < len(self._pink_qp_solvers) else self._pink_qp_solvers[0]
        )
        success, message = self._ik.set_pink_qp_solver(side, solver_name)
        status = self._get_field(side, "status")
        if not success:
            self._set_pink_qp_solver_combo(side, self._ik.get_pink_qp_solver(side))
            set_status(status, message, CLR_RED, emit_terminal=True, side=side)
            return
        actual_solver = self._ik.get_pink_qp_solver(side)
        self._set_pink_qp_solver_combo(side, actual_solver)
        self._save(side, "pink_qp_solver", actual_solver)
        if self._ik.is_running(side) and self._get_solver(side).supports_pink_advanced:
            set_status(status, message, CLR_GREEN, emit_terminal=True, side=side)

    def _refresh_solver_method_tooltips(self, side: str) -> None:
        solver = self._get_solver(side)
        solver_combo = self._get_field(side, "solver_combo")
        method_combo = self._get_field(side, "method_combo")
        if solver_combo:
            solver_combo.tooltip = f"{solver.description}\nHot-swappable during play for configured arms."
        if method_combo:
            if not solver.supports_method:
                method_combo.tooltip = "Not selectable for this solver."
            else:
                method = self._get_selected_method(side) or IKMethod.SVD
                method_combo.tooltip = method.description

    # ------------------------------------------------------------------
    # Config presets
    # ------------------------------------------------------------------

    @profile_values
    def _apply_config_to_side(self, side: str, cfg: dict) -> None:
        """Populate one side's widgets from a config dict without auto-configuring.

        Args:
            side: Controller side to populate.
            cfg: Profile settings for the side.
        """
        w = self._widgets[side]

        robot_path = str(cfg.get("robot_path", ""))
        path_field = w.get("path")
        if path_field:
            path_field.model.set_value(robot_path)
            self._save(side, "path", robot_path)
            if not self._rendering_profile:
                self._ik.set_articulation_path(side, robot_path)

        self._pending_ee_link[side] = str(cfg.get("ee_link", ""))

        if "solver" in cfg:
            try:
                solver = IKSolverType(cfg["solver"])
                solver_combo = w.get("solver_combo")
                if solver_combo and solver in self._available_solvers:
                    idx = self._available_solvers.index(solver)
                    solver_combo.model.get_item_value_model().set_value(idx)
                else:
                    _, reason = self._ik.get_solver_availability(solver)
                    if reason:
                        set_status(self._get_field(side, "status"), reason, CLR_YELLOW)
            except ValueError:
                pass

        if "method" in cfg:
            self._set_method_from_string(side, cfg["method"])
            self._sync_method_combo(side)
            self._save(side, "ik_method", cfg["method"])

        for setting in ("scale", "damping"):
            if setting in cfg and w.get(setting):
                w[setting].model.set_value(float(cfg[setting]))

        if "gain" in cfg:
            gain_widget = w.get("gain")
            if gain_widget:
                gain_widget.model.set_value(float(cfg["gain"]))

        if "target_smoothing_time" in cfg:
            filter_widget = w.get("target_smoothing_time")
            if filter_widget:
                filter_widget.model.set_value(float(cfg["target_smoothing_time"]))

        if "max_joint_speed" in cfg:
            step_widget = w.get("max_joint_speed")
            if step_widget:
                step_widget.model.set_value(float(cfg["max_joint_speed"]))

        if "pink_response_rate" in cfg:
            pink_gain_widget = w.get("pink_response_rate")
            if pink_gain_widget:
                pink_gain_widget.model.set_value(float(cfg["pink_response_rate"]))

        if "pink_qp_solver" in cfg:
            if self._rendering_profile:
                success, reason = True, ""
            else:
                success, reason = self._ik.set_pink_qp_solver(side, str(cfg["pink_qp_solver"]))
            if success:
                self._set_pink_qp_solver_combo(side, self._ik.get_pink_qp_solver(side))
                self._save(side, "pink_qp_solver", self._ik.get_pink_qp_solver(side))
            else:
                set_status(self._get_field(side, "status"), reason, CLR_YELLOW)

        if "pink_posture_cost" in cfg:
            pink_posture_widget = w.get("pink_posture_cost")
            if pink_posture_widget:
                pink_posture_widget.model.set_value(float(cfg["pink_posture_cost"]))

        if "pink_lm_damping" in cfg:
            pink_lm_widget = w.get("pink_lm_damping")
            if pink_lm_widget:
                pink_lm_widget.model.set_value(float(cfg["pink_lm_damping"]))

        self._hydrate_offsets(side, cfg)
        self._apply_position_offsets(side)
        self._apply_rotation_offsets(side)
        self._sync_side_controls(side)

    def _collect_side_settings(self, side: str) -> dict:
        """Read current widget values for a side into a config dict.

        Args:
            side: Controller side to read.

        Returns:
            Profile settings for the side.
        """
        w = self._widgets[side]
        settings: dict = {}
        path_field = w.get("path")
        if path_field:
            settings["robot_path"] = path_field.model.get_value_as_string()

        ee_name = self._get_ee_link_name(side)
        if ee_name:
            settings["ee_link"] = ee_name

        solver = self._get_solver(side)
        settings["solver"] = solver.value

        if solver.supports_method:
            method = self._get_selected_method(side)
            if method is not None:
                settings["method"] = method.value

        for setting in ("scale", "damping"):
            if w.get(setting):
                settings[setting] = float(w[setting].model.as_float)

        gain_widget = w.get("gain")
        if gain_widget:
            settings["gain"] = round(gain_widget.model.get_value_as_float(), 3)

        filter_widget = w.get("target_smoothing_time")
        if filter_widget:
            settings["target_smoothing_time"] = round(filter_widget.model.get_value_as_float(), 3)

        step_widget = w.get("max_joint_speed")
        if step_widget:
            settings["max_joint_speed"] = round(step_widget.model.get_value_as_float(), 3)

        if solver.supports_pink_advanced:
            settings["pink_qp_solver"] = self._ik.get_pink_qp_solver(side)
            pink_gain_widget = w.get("pink_response_rate")
            if pink_gain_widget:
                settings["pink_response_rate"] = round(pink_gain_widget.model.get_value_as_float(), 3)

            pink_posture_widget = w.get("pink_posture_cost")
            if pink_posture_widget:
                settings["pink_posture_cost"] = round(pink_posture_widget.model.get_value_as_float(), 4)

            pink_lm_widget = w.get("pink_lm_damping")
            if pink_lm_widget:
                settings["pink_lm_damping"] = round(pink_lm_widget.model.get_value_as_float(), 4)

        settings.update(self._collect_offset_settings(side))
        return settings

    @profile_edit
    def _on_numeric_changed(self, side: str, name: str, value: float) -> None:
        getattr(self._ik, f"set_{name}")(side, value)

    def collect_profile(self) -> BimanualControllerProfile:
        """Collect the current IK-controller state into a teleop profile section.

        Returns:
            IK-controller profile section.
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

    def _render_side_extras(self, side: str, settings: dict) -> None:
        link = settings.get("ee_link", "")
        names = self._link_names[side]
        combo = self._get_field(side, "ee_combo")
        if link and link in names and combo is not None:
            self._set_combo_silent(side, "ee_combo", combo, names.index(link))
        else:
            self._populate_ee_combo(side, [link] if link else [])

    # ------------------------------------------------------------------
    # Configure / Clear / Toggle
    # ------------------------------------------------------------------

    @profile_edit
    def _configure_side(self, side: str) -> None:
        """Configure one arm side and populate the EE dropdown from the articulation.

        Changing the path destroys any existing solver so stale resources
        are not kept.

        Args:
            side: Controller side to configure.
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
            self._ik.destroy(side)
            self._configured[side] = False
            set_status(status, "Set path first", CLR_DIM)
            self._populate_ee_combo(side, [])
            self._sync_side_controls(side)
            return

        # set_articulation_path calls destroy() internally when path changed
        self._ik.set_articulation_path(side, path)
        self._ik.set_ee_link_name(side, "")
        result = self._ik.validate(side)

        if result.link_names:
            self._populate_ee_combo(side, result.link_names)
            pending = self._pending_ee_link[side]
            if pending and pending in result.link_names:
                idx = result.link_names.index(pending)
                combo = self._get_field(side, "ee_combo")
                if combo:
                    self._updating_ee_combo[side] = True
                    try:
                        combo.model.get_item_value_model().set_value(idx)
                    finally:
                        self._updating_ee_combo[side] = False
            self._pending_ee_link[side] = ""
            self._apply_ee_selection(side, update_status=False)
            result = self._ik.validate(side)

        if result.valid:
            self._configured[side] = True
            set_status(
                status,
                f"Configured - {result.message}{_base_type_caveat(result)}",
                CLR_YELLOW,
                emit_terminal=True,
                side=side,
            )
        else:
            self._configured[side] = False
            color = CLR_YELLOW if result.link_names else CLR_RED
            set_status(status, result.message, color, emit_terminal=True, side=side)

        self._sync_side_controls(side)

    @profile_edit
    def _on_clear(self, side: str) -> None:
        """Disable and destroy solver and articulation resources.

        Args:
            side: Controller side to clear.
        """
        if self._is_playing:
            return
        self._ik.disable(side)
        self._ik.destroy(side)
        self._configured[side] = False
        self._desired_enabled[side] = False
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
            self._ik.disable(side)
            set_status(status, "Disabled", CLR_YELLOW, emit_terminal=True, side=side)
        else:
            if not self._configured[side]:
                set_status(status, "Apply first", CLR_YELLOW)
                self._sync_side_controls(side)
                return
            self._push_side_settings(side)
            result = self._ik.validate(side)
            if not result.valid:
                self._desired_enabled[side] = False
                self._configured[side] = False
                set_status(status, result.message, CLR_RED, emit_terminal=True, side=side)
                self._sync_side_controls(side)
                return
            if self._ik.enable(side):
                self._desired_enabled[side] = True
                set_status(status, "Standby", CLR_YELLOW, emit_terminal=True, side=side)
            else:
                self._desired_enabled[side] = False
                set_status(status, result.message, CLR_RED, emit_terminal=True, side=side)

        self._sync_side_controls(side)

    def _sync_side_controls(self, side: str) -> None:
        """Synchronize all UI widgets from controller state.

        Args:
            side: Controller side to sync.
        """
        configured = self._configured[side]
        solver = self._get_solver(side)
        path_editable = (not self._is_playing) and (not configured)

        for key in ("path", "plus_btn", "del_btn", "configure_btn"):
            widget = self._get_field(side, key)
            if widget:
                widget.enabled = path_editable

        ee_combo = self._get_field(side, "ee_combo")
        if ee_combo:
            ee_combo.enabled = configured and (not self._is_playing)

        for axis in AXES:
            drag = self._get_field(side, f"rot_{axis}_drag")
            if drag:
                drag.enabled = configured

        enable_btn = self._get_field(side, "enable_btn")
        clear_btn = self._get_field(side, "clear_btn")
        if enable_btn:
            enable_btn.enabled = (not self._is_playing) and (configured or self._desired_enabled[side])
            enable_btn.text = "Disable" if self._desired_enabled[side] else "Enable"
        if clear_btn:
            clear_btn.enabled = (not self._is_playing) and configured

        solver_combo = self._get_field(side, "solver_combo")
        if solver_combo:
            solver_combo.enabled = True

        supported = self._ik.get_supported_settings(side)
        for setting in ("scale", "damping"):
            row = self._get_field(side, f"{setting}_row")
            if row is not None:
                row.visible = setting in supported

        method_row = self._get_field(side, "method_row")
        if method_row:
            method_row.visible = solver.supports_method

        gain_row = self._get_field(side, "gain_row")
        if gain_row:
            gain_row.visible = solver.supports_gain

        pink_row1 = self._get_field(side, "pink_row1")
        if pink_row1:
            pink_row1.visible = solver.supports_pink_advanced

        pink_row2 = self._get_field(side, "pink_row2")
        if pink_row2:
            pink_row2.visible = solver.supports_pink_advanced

        self._sync_method_combo(side)
        self._refresh_solver_method_tooltips(side)
        self._sync_update_subscription()

    # ------------------------------------------------------------------
    # Live tracking verdict
    # ------------------------------------------------------------------

    def _attach_diagnostics(self, side: str, result: IKValidationResult) -> None:
        """Bind the live verdict sampler to one validated arm.

        Args:
            side: Controller side to bind.
            result: Validation result for that side.
        """
        diagnostics = self._diagnostics[side]
        attached = diagnostics.attach(
            result,
            self._get_ee_link_name(side),
            tuple(self._get_rotation_offset_value(side, axis) for axis in AXES),
        )
        self._last_diagnostic_revisions[side] = -1
        row = self._get_field(side, "verdict_row")
        if row:
            if attached:
                row.show(ARM_STATUS_UNKNOWN, "waiting for a target", _ARM_VERDICT_TOOLTIP)
            else:
                row.clear()

    def _detach_diagnostics(self, side: str, *, preserve_workspace: bool = False) -> None:
        """Release one side's live verdict sampler and blank its row.

        Args:
            side: Controller side to release.
            preserve_workspace: Retain a compatible workspace measurement for the next Play.
        """
        diagnostics = self._diagnostics[side]
        if preserve_workspace:
            diagnostics.suspend()
        else:
            diagnostics.detach()
        self._last_diagnostic_revisions[side] = -1
        row = self._get_field(side, "verdict_row")
        if row:
            row.clear()

    def set_diagnostics_visible(self, visible: bool) -> None:
        """Sample live diagnostics only while their page and panel are shown."""
        self._page_visible = visible
        self._set_diagnostics_sampling_visible(visible and not self._panel_collapsed)

    def _set_diagnostics_sampling_visible(self, visible: bool) -> None:
        """Apply effective diagnostic visibility and update frame sampling."""
        if self._diagnostics_visible == visible:
            return
        self._diagnostics_visible = visible
        for side, diagnostics in self._diagnostics.items():
            # Hidden frames cannot contribute evidence that a target was held still.
            diagnostics.reset()
            self._last_diagnostic_revisions[side] = -1
        self._sync_update_subscription()

    def _sync_update_subscription(self) -> None:
        """Observe app frames only while a displayed arm is being driven."""
        wanted = (
            self._diagnostics_visible
            and self._is_playing
            and any(self._ik.is_running(side) for side in ("left", "right"))
        )
        if wanted and self._update_sub is None:
            self._update_sub = carb.eventdispatcher.get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_UPDATE,
                on_event=self._on_update,
                observer_name="isaacsim.replicator.teleop.ui.IKPanel.update",
            )
        elif not wanted and self._update_sub is not None:
            self._update_sub.reset()
            self._update_sub = None

    def _on_update(self, _event: object) -> None:
        """Sample each driven arm's live verdict and paint it."""
        frame = self._tm.last_input_frame if self._tm else None
        for side in ("left", "right"):
            diagnostics = self._diagnostics[side]
            if not diagnostics.is_attached or not self._ik.is_running(side):
                continue
            # The manager hands the controller world-space aim poses and sets it
            # to RAW, so this is the target the solver is chasing with no further
            # conversion. Re-deriving it from the source pose here would rotate
            # it a second time.
            pose = getattr(frame, side).world_aim_pose if frame is not None else None
            reading = diagnostics.sample(
                pose.position if pose is not None and pose.is_valid else None,
                pose.orientation_xyzw if pose is not None and pose.is_valid else None,
            )
            revision = diagnostics.revision
            if revision == self._last_diagnostic_revisions[side]:
                continue
            self._last_diagnostic_revisions[side] = revision
            row = self._get_field(side, "verdict_row")
            if row:
                row.show(reading.status, reading.evidence, format_arm_diagnostics(reading.diagnostics))

    def reset_ui(self) -> None:
        """Reset all UI widgets to idle state (e.g. after stage close)."""
        self._is_playing = False
        self._configured = {"left": False, "right": False}
        self._desired_enabled = {"left": False, "right": False}
        for side in ("left", "right"):
            self._detach_diagnostics(side)
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if status:
                set_status(status, "", CLR_DIM)

    def on_stage_closed(self) -> None:
        """Clear stage-bound runtime state while preserving the configured profile in the UI."""
        self._is_playing = False
        self._configured = {"left": False, "right": False}
        for side in ("left", "right"):
            self._detach_diagnostics(side)
            self._sync_side_controls(side)
            status = self._get_field(side, "status")
            if status:
                path = self._get_path(side).strip()
                ee_combo = self._get_field(side, "ee_combo")
                has_ee_selection = False
                if ee_combo:
                    ee_index = ee_combo.model.get_item_value_model().get_value_as_int()
                    has_ee_selection = ee_index >= 0 and len(ee_combo.model.get_item_children()) > 0
                if path or has_ee_selection or self._desired_enabled[side]:
                    set_status(status, "Configuration retained - apply after opening a stage.", CLR_YELLOW)
                else:
                    set_status(status, "", CLR_DIM)

    def destroy(self) -> None:
        """Release the timeline and app-frame subscriptions."""
        for side in ("left", "right"):
            self._diagnostics[side].detach()
        if self._update_sub is not None:
            self._update_sub.reset()
            self._update_sub = None
        self._timeline_play_sub = None
        self._timeline_stop_sub = None
