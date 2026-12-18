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

"""Read-only controller checks for selected stage prims."""

from __future__ import annotations

import carb
import omni.ui as ui
import omni.usd
from isaacsim.replicator.teleop import LocomotionDriveMode
from isaacsim.replicator.teleop.stage_checks import StageCheckSession

from .controller_guide import CONTROLLER_GUIDES
from .ui_helpers import (
    CLR_GREEN,
    CLR_RED,
    CLR_YELLOW,
    build_prim_path_row,
    build_reset_button,
    get_single_selected_prim_path,
    set_status,
)

_KINDS = ("floating", "ik", "grasp", "base", "articulation", "attachment")
_TITLES = (
    "Floating body",
    "IK arm",
    "Grasp / fingers",
    "Base / locomotion",
    "Articulation structure",
    "Arm / gripper attachment",
)
_DRIVE_MODES = tuple(mode.value for mode in LocomotionDriveMode)
_LABEL_WIDTH = 140
_ROW_HEIGHT = 26
_PRIM_PATH_TOOLTIPS = {
    "grasp": "Gripper or hand Xform containing the finger joints.\nChecks for enabled, independently driven joints.",
    "base": "Robot base body or tracking-origin Xform.\nChecks Teleport support and whether the base is eligible for Velocity.",
    "articulation": "Rigid link, connected joint, child of a link, or articulation root.\nFollows the joint graph to inspect bodies, joints, and root annotations.",
}


class StageCheckPanel:
    """Inspect scene prims without configuring controllers or changing physics."""

    def __init__(self) -> None:
        self._destroyed = False
        self._path_labels: dict[str, ui.Label] = {}
        self._session = StageCheckSession(self._on_stale)
        self._build()
        self._refresh_controls()

    def destroy(self) -> None:
        """Release stage observers without changing the scene."""
        self._destroyed = True
        self._session.close()

    def _build(self) -> None:
        """Build native Kit controls for selection and read-only assessment."""
        with ui.VStack(height=0, spacing=8):
            self._kind, _, self._kind_reset = self._build_choice(
                "Check type",
                _TITLES,
                tooltip="Controller prerequisite or attachment to inspect in the current stage.\nChecks read USD structure without authoring physics or configuring controllers.",
            )
            self._summary = ui.Label(CONTROLLER_GUIDES[self._kind_name()].summary, height=0, word_wrap=True)
            self._prim_row = ui.VStack(height=0)
            with self._prim_row:
                self._prim, self._prim_buttons = self._build_path("Prim path")
            self._ik_root_row = ui.VStack(height=0)
            with self._ik_root_row:
                self._ik_root, self._ik_root_buttons = self._build_path(
                    "Articulation root",
                    "Prim carrying the arm's Articulation Root component.\nCan be an Xform, root joint, or rigid-body link.",
                )
            self._body_row = ui.VStack(height=0)
            with self._body_row:
                self._body, self._body_buttons = self._build_path(
                    "Rigid body",
                    "Rigid-body prim that Floating drives.\nMust be enabled and dynamic, with an enabled fixed attachment to the asset.",
                )
            self._asset_row = ui.VStack(height=0)
            with self._asset_row:
                self._asset, self._asset_buttons = self._build_path(
                    "Articulation / asset",
                    "Articulation root or Xform containing the attached asset.\nEvery articulation in this scope needs a fixed-joint path to the control body.",
                )
            self._arm_row = ui.VStack(height=0)
            with self._arm_row:
                self._arm, self._arm_buttons = self._build_path(
                    "Arm",
                    "Arm articulation root, connected link, or containing Xform.\nA world-anchored arm base is allowed.",
                )
            self._gripper_row = ui.VStack(height=0)
            with self._gripper_row:
                self._gripper, self._gripper_buttons = self._build_path(
                    "Gripper asset",
                    "Xform containing all gripper links, separate from the arm.\nDefines the gripper side of the mounting connection.",
                )
            self._ee_row = ui.VStack(height=0)
            with self._ee_row:
                self._ee, self._ee_buttons = self._build_path(
                    "End-effector body",
                    "Rigid-body link positioned by IK, usually carrying the TCP.\nMust belong to the same connected arm.",
                )
            for field, buttons in (
                (self._prim, self._prim_buttons),
                (self._ik_root, self._ik_root_buttons),
                (self._body, self._body_buttons),
                (self._asset, self._asset_buttons),
                (self._arm, self._arm_buttons),
                (self._gripper, self._gripper_buttons),
                (self._ee, self._ee_buttons),
            ):
                buttons["plus"].set_clicked_fn(lambda field=field: self._load_selection(field))
            self._drive, self._drive_row, self._drive_reset = self._build_choice(
                "Base movement",
                tuple(mode.title() for mode in _DRIVE_MODES),
                tooltip="Movement mode to evaluate: Auto, Teleport, or Velocity.\nAuto chooses Velocity for an eligible dynamic base and Teleport otherwise.",
            )
            with ui.HStack(height=30):
                self._check = ui.Button("Check", width=100, clicked_fn=self._inspect)
            self._status = ui.Label("", height=0, word_wrap=True)
            with ui.VStack(height=0, spacing=8):
                self._checked_details = ui.Label("", height=0, word_wrap=True)
                self._results = ui.Frame(height=0)
        self._kind.model.add_item_changed_fn(lambda *_: self._inputs_changed())
        self._drive.model.add_item_changed_fn(lambda *_: self._inputs_changed())
        for field in (self._prim, self._ik_root, self._body, self._asset, self._ee, self._arm, self._gripper):
            field.model.add_value_changed_fn(lambda *_: self._inputs_changed())

    def _build_path(self, label: str, tooltip: str = "") -> tuple[ui.StringField, dict]:
        """Use the common path controls without repeating their labels in tooltips."""
        buttons = {}
        labels = []
        field = build_prim_path_row(
            label,
            tooltip=tooltip,
            reset_value="",
            reset_tooltip="Reset to empty",
            buttons_out=buttons,
            label_width=_LABEL_WIDTH,
            labels_out=labels,
        )
        self._path_labels[label] = labels[0]
        field.tooltip = tooltip
        return field, buttons

    def _build_choice(
        self, label: str, choices: tuple[str, ...], default: int = 0, *, tooltip: str = ""
    ) -> tuple[ui.ComboBox, ui.HStack, ui.InvisibleButton]:
        """Build a native selection row with the same default indicator used in Teleop."""
        row = ui.HStack(height=_ROW_HEIGHT, spacing=6)
        with row:
            ui.Spacer(width=15)
            ui.Label(label, width=_LABEL_WIDTH, tooltip=tooltip)
            choice = ui.ComboBox(default, *choices, tooltip=tooltip)
            model = choice.model.get_item_value_model()
            reset = build_reset_button(
                clicked_fn=lambda: model.set_value(default),
                tooltip=f"Reset to {choices[default]}",
                tracked_values=((model, default),),
            )
        return choice, row, reset

    @property
    def _path(self) -> ui.StringField:
        return {"floating": self._body, "attachment": self._arm, "ik": self._ik_root}.get(self._kind_name(), self._prim)

    @property
    def _path_buttons(self) -> dict:
        return {"floating": self._body_buttons, "attachment": self._arm_buttons, "ik": self._ik_root_buttons}.get(
            self._kind_name(), self._prim_buttons
        )

    def select_kind(self, kind: str) -> None:
        """Select the controller kind without applying changes."""
        self._kind.model.get_item_value_model().set_value(_KINDS.index(kind))

    def _selected_drive_mode(self) -> str:
        """Return the base movement mode chosen for a base target."""
        return _DRIVE_MODES[self._drive.model.get_item_value_model().as_int]

    def _kind_name(self) -> str:
        """Return the requested control kind."""
        return _KINDS[self._kind.model.get_item_value_model().as_int]

    def _inputs_changed(self) -> None:
        """Require another explicit check after changing controller options or the tool."""
        if self._destroyed:
            return
        self._session.close()
        self._checked_details.text = ""
        self._results.clear()
        set_status(self._status, "")
        self._refresh_controls()

    def _on_stale(self) -> None:
        """Mark findings stale after the inspected stage structure changes."""
        if self._destroyed:
            return
        set_status(self._status, "Stage changed; the previous check is stale.", CLR_YELLOW)
        self._checked_details.text = ""

    def stage_closed(self) -> None:
        """Clear findings tied to a closed stage."""
        for field in (self._prim, self._ik_root, self._body, self._asset, self._ee, self._arm, self._gripper):
            field.model.set_value("")
        self._inputs_changed()
        set_status(self._status, "Stage closed.")

    def stage_opened(self) -> None:
        """Enable checks for the new stage; paths are entered again explicitly."""
        set_status(self._status, "")
        self._refresh_controls()

    def _refresh_controls(self) -> None:
        """Show the selected controller's fields and enable checks for loaded stage paths."""
        if self._destroyed:
            return
        kind = self._kind_name()
        guide = CONTROLLER_GUIDES[kind]
        self._summary.text = (
            "Checks the movable joint chain from the articulation root to the end-effector body."
            if kind == "ik"
            else guide.summary
        )
        self._body_row.visible = self._asset_row.visible = kind == "floating"
        self._prim_row.visible = kind not in ("floating", "attachment", "ik")
        self._ik_root_row.visible = kind == "ik"
        self._arm_row.visible = self._gripper_row.visible = kind == "attachment"
        tooltip = _PRIM_PATH_TOOLTIPS.get(kind, "")
        self._prim.tooltip = self._path_labels["Prim path"].tooltip = tooltip
        self._ee_row.visible = kind == "ik"
        self._drive_row.visible = kind == "base"
        self._check.enabled = (
            omni.usd.get_context().get_stage() is not None
            and bool(self._path.model.as_string.strip())
            and (kind != "floating" or bool(self._asset.model.as_string.strip()))
            and (kind != "attachment" or bool(self._gripper.model.as_string.strip()))
        )

    def _load_selection(self, field: ui.StringField | None = None) -> None:
        """Load exactly one stage selection into a path field without checking it.

        A rejected selection leaves the field and any displayed result unchanged.

        Args:
            field: Path field to fill; defaults to the selected check's main path.
        """
        if self._destroyed:
            return
        path, error = get_single_selected_prim_path()
        if path is None:
            set_status(self._status, error, CLR_YELLOW, source="Setup", emit_terminal=True)
            return
        (field or self._path).model.set_value(path)

    def _inspect(self) -> None:
        """Check the exact loaded prim without discovering child targets."""
        if self._destroyed:
            return
        self._checked_details.text = ""
        try:
            self._session.inspect(
                self._path.model.as_string.strip(),
                self._kind_name(),
                search_children=False,
                articulation_path=(
                    self._asset.model.as_string.strip()
                    if self._kind_name() == "floating"
                    else self._gripper.model.as_string.strip() if self._kind_name() == "attachment" else None
                ),
                ee_link=self._ee.model.as_string.strip(),
                drive_mode=self._selected_drive_mode(),
            )
            self._show_report()
        except Exception as exc:
            # UI boundary: any assessment failure becomes a status instead of an unhandled callback error.
            self._session.close()
            self._results.clear()
            set_status(self._status, str(exc), CLR_RED, source="Setup", emit_terminal=True)
            if not isinstance(exc, (ValueError, RuntimeError)):
                carb.log_warn(f"Teleop stage check failed: {exc!r}")
        self._refresh_controls()

    def _show_report(self) -> None:
        """Show the current structural findings without changing the stage."""
        self._draw_report()
        self._print_report()
        report = self._session.report
        if report.structural_ready:
            set_status(self._status, "Physics prerequisites passed.", CLR_GREEN)
        else:
            issue = next((item for item in report.issues if item.severity == "error"), None)
            set_status(self._status, issue.message if issue else "Review the prerequisite below.", CLR_RED)

    def _draw_report(self) -> None:
        """Show only the next useful finding; keep complete diagnostics in the core report."""
        self._results.clear()
        self._checked_details.text = "\n\n".join(self._success_details())
        report = self._session.report
        if report is None:
            return
        first = next((issue for issue in report.issues if issue.severity == "error"), None)
        if first is None:
            first = next(iter(report.issues), None)
        if first is None:
            return
        with self._results, ui.VStack(height=0, spacing=6):
            if first.severity != "error":
                ui.Label(first.message, height=0, word_wrap=True, style={"color": CLR_YELLOW})
            if first.suggestion:
                ui.Label(first.suggestion, height=0, word_wrap=True)

    def _success_details(self) -> list[str]:
        """Explain the checked structure identically in the window and terminal."""
        report = self._session.report
        if report is None or not report.structural_ready or self._session.stale:
            return []
        if report.control_kind == "floating":
            lines = [f"Rigid body '{report.target_path}' has physics enabled and is dynamic."]
            for root, joints in report.articulation_attachments.items():
                attachment = (
                    f"Enabled fixed joint '{joints[0]}'"
                    if len(joints) == 1
                    else "Enabled fixed-joint chain " + " -> ".join(f"'{path}'" for path in joints)
                )
                if root == report.target_path:
                    lines.append(
                        f"{attachment} attaches the selected asset to this body. "
                        f"They share articulation root '{root}'."
                    )
                else:
                    lines.append(f"{attachment} attaches this body to the articulation rooted at '{root}'.")
            lines.append("No enabled joint anchors this assembly to the world or a static / kinematic body.")
            lines.append(
                "Floating moves the rigid body; the attached asset follows. Finger motion is controlled separately."
            )
            return lines
        if report.control_kind == "ik":
            return [
                f"Articulation '{report.articulation_root_path}' has a chain of "
                f"{len(report.chain_joint_paths)} movable joint(s) to end-effector body '{report.end_effector_path}'. "
                "IK uses this chain to position the end effector."
            ]
        if report.control_kind == "attachment":
            lines = []
            for connection in report.gripper_attachments:
                joints = connection.joint_paths
                mount = (
                    f"Enabled fixed joint '{joints[0]}'"
                    if len(joints) == 1
                    else "Enabled fixed-joint chain " + " -> ".join(f"'{path}'" for path in joints)
                )
                lines.append(
                    f"{mount} connects arm link '{connection.arm_body_path}' "
                    f"to gripper body '{connection.gripper_body_path}'."
                )
            lines.append(
                "The gripper has no additional world, static, or kinematic mounting constraint. The arm's base may be world-anchored."
            )
            lines.append("This checks the physical attachment. Verify IK binding and finger control separately.")
            return lines
        if report.control_kind == "grasp":
            return [
                f"Found {len(report.controllable_joint_paths)} independently driven finger joint(s) "
                f"under '{report.target_path}'. Grasp maps input to these joints; it does not position the hand."
            ]
        if report.control_kind == "base":
            modes = ", ".join(mode.title() for mode in report.available_drive_modes)
            mode = self._selected_drive_mode()
            mode = report.resolved_drive_mode if mode == "auto" else mode
            motion = (
                "Teleport moves this prim and its transform hierarchy."
                if mode == "teleport"
                else "Velocity drives the dynamic body; physically connected bodies follow."
            )
            lines = [f"Target '{report.target_path}' supports {modes}. This check uses {mode.title()}. {motion}"]
        else:
            lines = [
                f"Articulation '{report.articulation_root_path}' contains {len(report.body_paths)} connected rigid "
                f"body link(s) and {len(report.joint_paths)} enabled joint(s). This checks structure without commanding motion."
            ]
        if len(report.articulation_root_paths) > 1:
            annotations = ", ".join(f"'{path}'" for path in report.articulation_root_paths)
            lines.append(f"Root annotations {annotations} describe the same connected bodies and base.")
        return lines

    def _print_report(self) -> None:
        """Log copyable results once per explicit action without a separate report UI."""
        report = self._session.report
        if report is None:
            return
        lines = [f"[Teleop Setup] Check: {_TITLES[_KINDS.index(report.control_kind)]}"]
        if self._session.stale:
            lines.append("STALE REPORT: press Check again before continuing.")
        target_label = {"attachment": "Arm", "ik": "Articulation root"}.get(report.control_kind, "Prim path")
        lines.append(f"{target_label}: {report.selected_path}")
        if report.articulation_selection_path:
            label = "Gripper asset" if report.control_kind == "attachment" else "Articulation / asset"
            lines.append(f"{label}: {report.articulation_selection_path}")
        if report.end_effector_path:
            lines.append(f"End-effector body: {report.end_effector_path}")
        lines.append(f"Physics prerequisites: {'passed' if report.structural_ready else 'needs attention'}")
        lines.extend(self._success_details())
        for issue in report.issues:
            lines.append(f"{issue.severity.title()}: {issue.message}")
            if issue.prim_path != report.selected_path and issue.prim_path not in issue.message:
                lines.append(f"  Prim: {issue.prim_path}")
            if issue.suggestion:
                lines.append(f"  {issue.suggestion}")
        print("\n".join(lines))
