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

"""Teleop profile validation against USD stage state."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass, field
from typing import Any

import isaacsim.core.experimental.utils.stage as stage_utils
import omni.usd
from pxr import Sdf, Usd, UsdGeom

from .controllers.grasp import load_grasp_config
from .coordinate_utils import CoordinateSystem
from .markers_manager import MarkersManager
from .retargeting_grasp import (
    GraspDriveMode,
    GraspRetargeterKind,
    parse_grasp_drive_mode,
    parse_grasp_retargeter_kind,
    validate_trihand_joint_aliases,
)
from .stage_assessment import TeleopTargetAssessment, assess_teleop_target, shared_stage_topology
from .teleop_profiles import TeleopProfile
from .xr_anchor_manager import AnchorRotationMode

STAGE_STATE_NO_STAGE = "no_stage"
STAGE_STATE_LOADING = "loading"
STAGE_STATE_READY = "ready"

SEVERITY_ERROR = "error"
SEVERITY_WARNING = "warning"


@dataclass
class TeleopResolverIssue:
    """Structured issue surfaced by the teleop resolver."""

    source: str
    severity: str
    message: str
    code: str = ""
    prim_path: str = ""
    suggestion: str = ""


@dataclass
class TeleopResolutionReport:
    """Read-only readiness report for a teleop profile."""

    stage_state: str
    stage_message: str
    issues: list[TeleopResolverIssue] = field(default_factory=list)
    assessments: dict[str, TeleopTargetAssessment] = field(default_factory=dict)

    @property
    def error_count(self) -> int:
        """Return the number of errors in the report.

        Returns:
            The requested value.
        """
        return sum(issue.severity == SEVERITY_ERROR for issue in self.issues)

    @property
    def warning_count(self) -> int:
        """Return the number of warnings in the report.

        Returns:
            The requested value.
        """
        return sum(issue.severity == SEVERITY_WARNING for issue in self.issues)

    @property
    def ready(self) -> bool:
        """Return whether the stage and structural checks pass; simulation remains unverified.

        Returns:
            The requested value.
        """
        return self.stage_state == STAGE_STATE_READY and self.error_count == 0


def resolve_teleop_profile(profile: TeleopProfile) -> TeleopResolutionReport:
    """Resolve a teleop profile against the current USD stage.

    Args:
        profile: Value for profile.

    Returns:
        The requested value.
    """
    if not stage_utils.is_stage_set() and omni.usd.get_context().get_stage() is None:
        return TeleopResolutionReport(
            stage_state=STAGE_STATE_NO_STAGE,
            stage_message="No stage is open.",
        )

    if stage_utils.is_stage_loading():
        return TeleopResolutionReport(
            stage_state=STAGE_STATE_LOADING,
            stage_message="Stage is still loading.",
        )

    stage = stage_utils.get_current_stage()
    report = TeleopResolutionReport(
        stage_state=STAGE_STATE_READY,
        stage_message="Stage is ready.",
    )
    with shared_stage_topology():
        _validate_session_settings(profile, stage, report)
        _validate_floating_profile(profile, stage, report)
        _validate_ik_profile(profile, stage, report)
        _validate_grasp_profile(profile, stage, report)
        _validate_locomotion_profile(profile, stage, report)
        _validate_visual_cues_profile(profile, stage, report)
    return report


def _validate_session_settings(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    coordinate_system = profile.session.coordinate_system
    if coordinate_system not in {member.value for member in CoordinateSystem}:
        report.issues.append(
            TeleopResolverIssue(
                source="Session",
                severity=SEVERITY_ERROR,
                message=f"Unknown coordinate system '{coordinate_system}'.",
            )
        )

    rotation_mode = profile.session.anchor_rotation_mode
    if rotation_mode not in {member.value for member in AnchorRotationMode}:
        report.issues.append(
            TeleopResolverIssue(
                source="Session",
                severity=SEVERITY_ERROR,
                message=f"Unknown XR anchor rotation mode '{rotation_mode}'.",
            )
        )

    tracking_space_path = profile.session.tracking_space_path.strip()
    if not profile.session.tracking_space_enabled or not tracking_space_path:
        return

    if tracking_space_path == MarkersManager.MARKERS_SCOPE or tracking_space_path.startswith(
        f"{MarkersManager.MARKERS_SCOPE}/"
    ):
        report.issues.append(
            TeleopResolverIssue(
                source="Session Tracking Space",
                severity=SEVERITY_WARNING,
                message=(
                    f"Custom tracking space '{tracking_space_path}' targets Teleop markers. "
                    "Built-in tracking space will be used instead."
                ),
            )
        )
        return

    if not Sdf.Path.IsValidPathString(tracking_space_path):
        report.issues.append(
            TeleopResolverIssue(
                source="Session Tracking Space",
                severity=SEVERITY_WARNING,
                message=f"Invalid custom path '{tracking_space_path}'. Built-in tracking space will be used instead.",
            )
        )
        return

    path_report = TeleopResolutionReport(stage_state=report.stage_state, stage_message=report.stage_message)
    _validate_xformable_path(stage, source="Session Tracking Space", path=tracking_space_path, report=path_report)
    for issue in path_report.issues:
        report.issues.append(
            TeleopResolverIssue(
                source=issue.source,
                severity=SEVERITY_WARNING,
                message=f"{issue.message} Built-in tracking space will be used instead.",
            )
        )


def _add_assessment(report: TeleopResolutionReport, source: str, assessment: TeleopTargetAssessment) -> None:
    """Retain the structural report and adapt findings to the profile issue API."""
    report.assessments[source] = assessment
    report.issues.extend(
        TeleopResolverIssue(source, issue.severity, issue.message, issue.code, issue.prim_path, issue.suggestion)
        for issue in assessment.issues
    )


def _validate_floating_profile(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    for side_name, side in (("Left", profile.floating.left), ("Right", profile.floating.right)):
        if not side.enabled:
            continue
        path = str(side.settings.get("prim_path", "")).strip()
        _add_assessment(report, f"Floating {side_name}", assess_teleop_target(path, "floating", stage=stage))


def _validate_ik_profile(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    for side_name, side in (("Left", profile.ik.left), ("Right", profile.ik.right)):
        if not side.enabled:
            continue
        path = str(side.settings.get("robot_path", "")).strip()
        ee_link = str(side.settings.get("ee_link", ""))
        _add_assessment(
            report,
            f"IK {side_name}",
            assess_teleop_target(path, "ik", search_children=True, ee_link=ee_link, stage=stage),
        )


def _validate_grasp_profile(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    for side_name, side in (("Left", profile.grasp.left), ("Right", profile.grasp.right)):
        if not side.enabled:
            continue
        source = f"Grasp {side_name}"
        severity = SEVERITY_ERROR
        try:
            drive_mode = parse_grasp_drive_mode(side.drive_mode)
        except ValueError:
            drive_mode = None
            report.issues.append(
                TeleopResolverIssue(
                    source=source,
                    severity=severity,
                    message=f"Unknown grasp drive_mode '{side.drive_mode}'.",
                )
            )

        retargeter_kind = None
        if drive_mode == GraspDriveMode.RETARGETED:
            try:
                retargeter_kind = parse_grasp_retargeter_kind(side.retargeter_kind)
            except ValueError:
                report.issues.append(
                    TeleopResolverIssue(
                        source=source,
                        severity=severity,
                        message=f"Unknown grasp retargeter_kind '{side.retargeter_kind}'.",
                    )
                )
            if retargeter_kind != GraspRetargeterKind.TRIHAND:
                report.issues.append(
                    TeleopResolverIssue(
                        source=source,
                        severity=severity,
                        message="retargeted drive_mode requires retargeter_kind 'trihand'.",
                    )
                )

        prim_path = side.prim_path.strip()
        has_config_path = bool(side.config_path.strip())
        if not prim_path:
            if side.enabled or has_config_path:
                report.issues.append(
                    TeleopResolverIssue(
                        source=source,
                        severity=SEVERITY_ERROR,
                        message="No grasp prim path is configured.",
                    )
                )
            continue

        assessment = assess_teleop_target(prim_path, "grasp", search_children=True, stage=stage)
        _add_assessment(report, source, assessment)

        if has_config_path:
            config, errors = load_grasp_config(side.config_path)
        else:
            config = None
            errors = ["No grasp config is selected."]

        if errors:
            report.issues.append(
                TeleopResolverIssue(
                    source=source,
                    severity=severity,
                    message="; ".join(errors),
                )
            )

        if drive_mode == GraspDriveMode.RETARGETED:
            available_joint_names = None
            if assessment.structural_ready:
                paths = [Sdf.Path(path) for path in assessment.controllable_joint_paths]
                counts = Counter(path.name for path in paths)
                available_joint_names = {str(path) for path in paths}
                available_joint_names.update(path.name for path in paths if counts[path.name] == 1)
                available_joint_names.update(str(path.MakeRelativePath(Sdf.Path(prim_path))) for path in paths)
            alias_errors = validate_trihand_joint_aliases(
                config,
                side.joint_aliases,
                available_joint_names=available_joint_names,
            )
            for message in alias_errors:
                report.issues.append(
                    TeleopResolverIssue(
                        source=source,
                        severity=severity,
                        message=message,
                    )
                )


def _validate_locomotion_profile(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    if not profile.locomotion.enabled:
        return
    prim_path = str(profile.locomotion.settings.get("prim_path", "")).strip()
    if not prim_path:
        if profile.locomotion.enabled:
            report.issues.append(
                TeleopResolverIssue(
                    source="Locomotion",
                    severity=SEVERITY_ERROR,
                    message="Controller is enabled but no base prim is configured.",
                )
            )
        return

    try:
        assessment = assess_teleop_target(
            prim_path, "base", stage=stage, drive_mode=str(profile.locomotion.settings.get("drive_mode", "auto"))
        )
    except ValueError as exc:
        report.issues.append(
            TeleopResolverIssue("Locomotion", SEVERITY_ERROR, str(exc), "invalid_drive_mode", prim_path)
        )
        return
    _add_assessment(report, "Locomotion", assessment)


def _validate_visual_cues_profile(profile: TeleopProfile, stage: Usd.Stage, report: TeleopResolutionReport) -> None:
    for side_name, side in (("Left", profile.visual_cues.left), ("Right", profile.visual_cues.right)):
        if not side.enabled:
            continue
        prim_path = side.prim_path.strip()
        if not prim_path:
            continue
        _validate_xformable_path(stage, f"Visual Cues {side_name}", prim_path, report)


def _validate_xformable_path(stage: Usd.Stage, source: str, path: str, report: TeleopResolutionReport) -> None:
    if not path or not Sdf.Path.IsValidPathString(path):
        report.issues.append(
            TeleopResolverIssue(
                source=source,
                severity=SEVERITY_ERROR,
                message=f"Invalid prim path '{path}'.",
            )
        )
        return

    prim = _get_stage_prim(stage, path, source, report)
    if prim is None:
        return

    if not prim.IsA(UsdGeom.Xformable):
        report.issues.append(
            TeleopResolverIssue(
                source=source,
                severity=SEVERITY_ERROR,
                message=f"'{path}' is not Xformable.",
            )
        )


def _get_stage_prim(stage: Usd.Stage, path: str, source: str, report: TeleopResolutionReport) -> Any:
    if not Sdf.Path.IsValidPathString(path):
        report.issues.append(
            TeleopResolverIssue(
                source=source,
                severity=SEVERITY_ERROR,
                message=f"Invalid prim path '{path}'.",
            )
        )
        return None

    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsValid():
        report.issues.append(
            TeleopResolverIssue(
                source=source,
                severity=SEVERITY_ERROR,
                message=f"Prim not found: {path}",
            )
        )
        return None
    return prim
