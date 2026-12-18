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

"""Validate schema 2 teleop profiles without reading or changing a stage."""

from __future__ import annotations

import copy
from collections.abc import Mapping
from dataclasses import asdict, dataclass, fields, is_dataclass
from typing import Any, Literal, get_args, get_origin, get_type_hints

import numpy as np
from pxr import Sdf

from ._definitions import REMOVED_TIMING_SETTINGS
from ._validation import is_finite_number
from .controllers.locomotion import LocomotionDriveMode
from .controllers.robot_ik import IKMethod, IKSolverType
from .coordinate_utils import CoordinateSystem
from .retargeting_grasp import parse_grasp_drive_mode, parse_grasp_retargeter_kind
from .teleop_profiles import (
    TELEOP_PROFILE_SCHEMA_VERSION,
    TeleopProfile,
    dataclass_from_dict,
    unwrap_optional,
    validate_teleop_profile_stage,
)
from .xr_anchor_manager import AnchorRotationMode

_REAL_NUMBERS = (int, float, np.integer, np.floating)
_BOOLEANS = (bool, np.bool_)


@dataclass(frozen=True)
class ProfileIssue:
    """One profile diagnostic, with stable code and dot-separated field path."""

    code: str
    path: str
    message: str
    severity: Literal["error", "warning"] = "error"

    def __str__(self) -> str:
        """Format a diagnostic with its field path."""
        return f"{self.path}: {self.message}" if self.path else self.message


@dataclass
class ProfileLoadReport:
    """Loaded profile, or no profile when diagnostics contain an error."""

    profile: TeleopProfile | None
    issues: list[ProfileIssue]


class ProfileValidationError(ValueError):
    """Profile validation failure retaining machine-readable diagnostics.

    Args:
        issues: Errors that prevented the profile from being accepted.
    """

    def __init__(self, issues: list[ProfileIssue]) -> None:
        self.issues = issues
        super().__init__("; ".join(str(issue) for issue in issues))


def _check_value(value: Any, annotation: Any, path: str, issues: list[ProfileIssue]) -> None:
    """Check declared field types before constructing dataclasses."""
    expected, optional = unwrap_optional(annotation)
    if value is None and optional:
        return
    if is_dataclass(expected):
        if not isinstance(value, Mapping):
            issues.append(ProfileIssue("invalid_type", path, "Expected a mapping"))
            return
        hints = get_type_hints(expected)
        for key, item in value.items():
            child = f"{path}.{key}" if path else str(key)
            if key not in hints:
                issues.append(ProfileIssue("unknown_field", child, "Unknown field was ignored", "warning"))
            else:
                _check_value(item, hints[key], child, issues)
        return
    origin = get_origin(expected)
    if origin in (dict, list):
        valid = isinstance(value, Mapping) if origin is dict else isinstance(value, (list, tuple))
        if not valid:
            issues.append(ProfileIssue("invalid_type", path, f"Expected a {'mapping' if origin is dict else 'list'}"))
            return
        arguments = get_args(expected)
        if origin is dict:
            for key, item in value.items():
                if not isinstance(key, str):
                    issues.append(ProfileIssue("invalid_type", path, "Mapping keys must be strings"))
                _check_value(item, arguments[1], f"{path}.{key}", issues)
        else:
            for index, item in enumerate(value):
                _check_value(item, arguments[0], f"{path}[{index}]", issues)
        return
    if expected is Any:
        if isinstance(value, float) and not is_finite_number(value):
            issues.append(ProfileIssue("nonfinite_value", path, "Expected a finite number"))
        return
    if expected is float:
        valid = isinstance(value, _REAL_NUMBERS) and not isinstance(value, _BOOLEANS)
    elif expected in (bool, int, str):
        valid = type(value) is expected
    else:
        valid = True
    if not valid:
        issues.append(ProfileIssue("invalid_type", path, f"Expected {expected.__name__}"))
    elif expected is float and not is_finite_number(value):
        issues.append(ProfileIssue("nonfinite_value", path, "Expected a finite number"))


def _check_settings(settings: dict, path: str, issues: list[ProfileIssue]) -> None:
    """Validate known controller fields while retaining extension-owned settings."""
    strings = {"prim_path", "robot_path", "ee_link", "solver", "method", "pink_qp_solver", "drive_mode"}
    booleans = {"absolute_target_rotation"}
    nonnegative = {
        "pos_kp",
        "pos_kd",
        "orient_kp",
        "orient_kd",
        "scale",
        "gain",
        "damping",
        "target_smoothing_time",
        "max_joint_speed",
        "pink_response_rate",
        "pink_posture_cost",
        "pink_lm_damping",
        "linear_speed",
        "angular_speed",
    }
    signed = {
        *(f"target_rot_{axis}_deg" for axis in "xyz"),
        *(f"ee_rot_{axis}_deg" for axis in "xyz"),
        *(f"target_pos_{axis}" for axis in "xyz"),
    }
    for key, value in settings.items():
        field_path = f"{path}.{key}"
        if key in REMOVED_TIMING_SETTINGS:
            issues.append(ProfileIssue("deprecated_setting", field_path, REMOVED_TIMING_SETTINGS[key]))
            continue
        if key in strings:
            _check_value(value, str, field_path, issues)
        elif key in booleans:
            _check_value(value, bool, field_path, issues)
        elif key in nonnegative | signed:
            before = len(issues)
            _check_value(value, float, field_path, issues)
            if len(issues) == before and key in nonnegative and value < 0:
                issues.append(ProfileIssue("out_of_range", field_path, "Expected a nonnegative number"))
        if key in ("prim_path", "robot_path") and isinstance(value, str) and value:
            _check_prim_path(value, field_path, issues)
    choices = {
        "solver": {item.value for item in IKSolverType},
        "method": {item.value for item in IKMethod},
        "drive_mode": {item.value for item in LocomotionDriveMode},
    }
    for key, allowed in choices.items():
        if key in settings and isinstance(settings[key], str) and settings[key] not in allowed:
            issues.append(
                ProfileIssue("invalid_choice", f"{path}.{key}", f"Expected one of {', '.join(sorted(allowed))}")
            )


def _check_prim_path(value: str, path: str, issues: list[ProfileIssue]) -> None:
    """Check path syntax without requiring the prim to exist yet."""
    if not Sdf.Path.IsValidPathString(value):
        valid = False
    else:
        usd_path = Sdf.Path(value)
        valid = usd_path.IsAbsolutePath() and usd_path.IsPrimPath()
    if not valid:
        issues.append(ProfileIssue("invalid_path", path, "Expected an absolute prim path"))


def validate_teleop_profile(profile: TeleopProfile) -> list[ProfileIssue]:
    """Return structural and semantic diagnostics without accessing a stage.

    Missing optional bindings remain valid for deferred stage resolution.
    Unknown controller settings remain available to extensions.

    Args:
        profile: Profile to check, including one constructed by a script.

    Returns:
        Diagnostics with stable codes, field paths, and severity.
    """
    issues: list[ProfileIssue] = []
    if not isinstance(profile, TeleopProfile):
        return [ProfileIssue("invalid_type", "", "Expected a TeleopProfile")]

    def check_blocks(value: object, cls: type, path: str) -> None:
        if not isinstance(value, cls):
            issues.append(ProfileIssue("invalid_type", path, f"Expected {cls.__name__}"))
            return
        hints = get_type_hints(cls)
        for entry in fields(cls):
            expected, optional = unwrap_optional(hints[entry.name])
            item = getattr(value, entry.name)
            if isinstance(expected, type) and is_dataclass(expected) and not (optional and item is None):
                check_blocks(item, expected, f"{path}.{entry.name}" if path else entry.name)

    check_blocks(profile, TeleopProfile, "")
    if issues:
        return issues
    _check_value(asdict(profile), TeleopProfile, "", issues)
    if any(issue.severity == "error" for issue in issues):
        return issues
    if profile.schema_version != TELEOP_PROFILE_SCHEMA_VERSION:
        issues.append(
            ProfileIssue(
                "unsupported_version",
                "schema_version",
                f"Only schema_version: {TELEOP_PROFILE_SCHEMA_VERSION} is supported. Update the profile to physical-unit settings before loading.",
            )
        )
    for field, allowed in (
        ("coordinate_system", {item.value for item in CoordinateSystem}),
        ("anchor_rotation_mode", {item.value for item in AnchorRotationMode}),
    ):
        if getattr(profile.session, field) not in allowed:
            issues.append(
                ProfileIssue("invalid_choice", f"session.{field}", f"Expected one of {', '.join(sorted(allowed))}")
            )
    for path, value, positive in (
        ("session.marker_scale", profile.session.marker_scale, True),
        ("session.anchor_smoothing", profile.session.anchor_smoothing, False),
        ("visual_cues.size", profile.visual_cues.size, True),
    ):
        if value < 0 or (positive and value == 0):
            issues.append(
                ProfileIssue(
                    "out_of_range", path, "Expected a positive number" if positive else "Expected a nonnegative number"
                )
            )
    if not 0 <= profile.visual_cues.opacity <= 1:
        issues.append(ProfileIssue("out_of_range", "visual_cues.opacity", "Expected a value between 0 and 1"))
    for section in ("floating", "ik"):
        for side in ("left", "right"):
            _check_settings(getattr(getattr(profile, section), side).settings, f"{section}.{side}.settings", issues)
    _check_settings(profile.locomotion.settings, "locomotion.settings", issues)
    for side in ("left", "right"):
        grasp = getattr(profile.grasp, side)
        for key, parse in (("drive_mode", parse_grasp_drive_mode), ("retargeter_kind", parse_grasp_retargeter_kind)):
            try:
                parse(getattr(grasp, key))
            except ValueError as exc:
                issues.append(ProfileIssue("invalid_choice", f"grasp.{side}.{key}", str(exc)))
        for section in ("grasp", "visual_cues"):
            value = getattr(getattr(profile, section), side).prim_path
            if value:
                _check_prim_path(value, f"{section}.{side}.prim_path", issues)
    if profile.session.tracking_space_path:
        _check_prim_path(profile.session.tracking_space_path, "session.tracking_space_path", issues)
    if profile.stage is not None and profile.stage.teleop_root:
        _check_prim_path(profile.stage.teleop_root, "stage.teleop_root", issues)
    for message in validate_teleop_profile_stage(profile):
        issues.append(ProfileIssue("invalid_stage", "stage", message))
    return issues


def prepare_teleop_profile(profile: TeleopProfile) -> TeleopProfile:
    """Validate and copy a schema 2 profile without modifying the caller.

    Args:
        profile: Profile in physical units.

    Returns:
        Independent profile with canonical grasp enum strings.

    Raises:
        ProfileValidationError: If fields are invalid, obsolete, or from another schema.
    """
    errors = [issue for issue in validate_teleop_profile(profile) if issue.severity == "error"]
    if errors:
        raise ProfileValidationError(errors)
    result = copy.deepcopy(profile)
    for side in ("left", "right"):
        grasp = getattr(result.grasp, side)
        grasp.drive_mode = parse_grasp_drive_mode(grasp.drive_mode).value
        kind = parse_grasp_retargeter_kind(grasp.retargeter_kind)
        grasp.retargeter_kind = kind.value if kind is not None else ""
    return result


def profile_from_mapping(data: Mapping[str, Any]) -> ProfileLoadReport:
    """Require explicit schema 2 and validate all fields before accepting a file."""
    issues: list[ProfileIssue] = []
    _check_value(data, TeleopProfile, "", issues)
    if any(issue.severity == "error" for issue in issues):
        return ProfileLoadReport(None, issues)
    if "schema_version" not in data:
        issues.append(
            ProfileIssue(
                "missing_version",
                "schema_version",
                f"Add schema_version: {TELEOP_PROFILE_SCHEMA_VERSION} and replace old step settings with physical-unit values before loading. No automatic migration is performed.",
            )
        )
    try:
        profile = prepare_teleop_profile(dataclass_from_dict(TeleopProfile, data))
    except ProfileValidationError as exc:
        return ProfileLoadReport(None, issues + exc.issues)
    return ProfileLoadReport(None if any(issue.severity == "error" for issue in issues) else profile, issues)
