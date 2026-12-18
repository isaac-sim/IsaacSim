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

"""Teleop profile data classes and file I/O utilities.

A profile binds a teleop session to prims. Every binding is a prim path, which
means a profile describes a session on a stage that already holds those prims.
The optional ``stage`` block lifts that restriction: a side names a
floating-gripper or arm definition instead, and the prim paths its
controller blocks bind to are derived from that name. A profile carrying the
block builds the stage it describes; a profile without it is unchanged and binds
to what is already there.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field, fields, is_dataclass
from pathlib import Path
from types import UnionType
from typing import TYPE_CHECKING, Any, Union, get_args, get_origin, get_type_hints

import isaacsim.core.experimental.utils.app as app_utils
import numpy as np

from ._validation import is_finite_number
from .coordinate_utils import CoordinateSystem
from .markers_manager import MarkersManager
from .visual_cues_manager import VisualCuesManager
from .xr_anchor_manager import AnchorRotationMode

if TYPE_CHECKING:
    from .profile_validation import ProfileLoadReport

TELEOP_PROFILE_SCHEMA_VERSION = 2

# Definition kinds one side of a profile may name. A side loads exactly one of
# them, because each already resolves to a complete component: a floating
# gripper is an end effector on a floating root, an arm is an articulation with
# a tool frame.
TELEOP_DEFINITION_KINDS = ("floating_gripper", "arm")


@dataclass
class TeleopSettingsProfile:
    """Top-level settings shared across teleop controllers."""

    coordinate_system: str = CoordinateSystem.ISAAC_SIM.value
    tracking_space_enabled: bool = False
    tracking_space_path: str = ""
    marker_scale: float = MarkersManager.DEFAULT_FRAME_SCALE
    marker_axes_visible: bool = True
    controller_meshes_visible: bool = True
    anchor_x: float = 0.0
    anchor_y: float = 0.0
    anchor_z: float = 0.0
    anchor_rotation_mode: str = AnchorRotationMode.FIXED.value
    anchor_smoothing: float = 1.0
    anchor_fixed_height: bool = True


@dataclass
class ControllerSideProfile:
    """Exact settings plus desired enabled state for one controller side."""

    enabled: bool = False
    settings: dict[str, Any] = field(default_factory=dict)


@dataclass
class BimanualControllerProfile:
    """Left/right controller profile container."""

    left: ControllerSideProfile = field(default_factory=ControllerSideProfile)
    right: ControllerSideProfile = field(default_factory=ControllerSideProfile)


@dataclass
class GraspSideProfile:
    """Exact grasp settings for one side."""

    enabled: bool = False
    prim_path: str = ""
    config_path: str = ""
    drive_mode: str = "trigger"
    retargeter_kind: str = ""
    joint_aliases: dict[str, str] = field(default_factory=dict)


@dataclass
class GraspControllerProfile:
    """Left/right grasp controller profile container."""

    left: GraspSideProfile = field(default_factory=GraspSideProfile)
    right: GraspSideProfile = field(default_factory=GraspSideProfile)


@dataclass
class LocomotionProfile:
    """Locomotion settings plus desired enabled state."""

    enabled: bool = False
    settings: dict[str, Any] = field(default_factory=dict)


@dataclass
class VisualCueSideProfile:
    """Drop-line settings for one side."""

    enabled: bool = False
    prim_path: str = ""


@dataclass
class VisualCuesProfile:
    """Visual cue panel settings (2D depth aids)."""

    reference_z: float = VisualCuesManager.DEFAULT_REFERENCE_Z
    opacity: float = VisualCuesManager.DEFAULT_OPACITY
    size: float = VisualCuesManager.DEFAULT_SIZE
    left: VisualCueSideProfile = field(default_factory=VisualCueSideProfile)
    right: VisualCueSideProfile = field(default_factory=VisualCueSideProfile)


@dataclass
class StageSideProfile:
    """Definition one side loads, and the pose it is spawned at.

    Exactly one of `floating_gripper` and `arm` names a definition.
    The name is a stable identifier the definition layer resolves without a
    stage, so a profile carrying one can be loaded into an empty stage.

    `spawn_position` is required because a definition states what a component is
    and never where it goes, and no loader can derive it. Everything else is
    optional and stays absent when undeclared, so an undeclared quantity is
    distinguishable from a declared one.
    """

    floating_gripper: str | None = None
    arm: str | None = None
    spawn_position: list[float] | None = None
    spawn_orientation: list[float] | None = None

    def resolve_definition(self) -> tuple[str, str]:
        """Return the definition kind and name this side names.

        Returns:
            The kind, one of :data:`TELEOP_DEFINITION_KINDS`, paired with the
            definition name.

        Raises:
            ValueError: If the side names no definition, or more than one.

        Example:

        .. code-block:: python

            >>> from isaacsim.replicator.teleop import StageSideProfile

            >>> StageSideProfile(floating_gripper="xarm").resolve_definition()
            ('floating_gripper', 'xarm')
        """
        declared = [
            (kind, str(getattr(self, kind)).strip())
            for kind in TELEOP_DEFINITION_KINDS
            if str(getattr(self, kind) or "").strip()
        ]
        if not declared:
            raise ValueError(f"This side names no definition; set one of {', '.join(TELEOP_DEFINITION_KINDS)}")
        if len(declared) > 1:
            named = ", ".join(f"{kind}='{name}'" for kind, name in declared)
            raise ValueError(f"This side names {len(declared)} definitions ({named}); a side loads exactly one")
        return declared[0]


@dataclass
class StageProfile:
    """Definitions a profile loads into a stage, and where it builds them.

    A profile carrying this block constructs the stage it describes rather than
    binding to one that already exists. Each side names one definition, and the
    prim paths the controller blocks bind to are derived from that name together
    with `teleop_root`, so a recorded path is never the source of truth for a
    side that names a definition.
    """

    teleop_root: str | None = None
    left: StageSideProfile | None = None
    right: StageSideProfile | None = None


@dataclass
class TeleopProfile:
    """Unified teleop profile.

    The on-disk YAML is an exact mirror of this dataclass hierarchy.
    ``schema_version: 2`` identifies settings in physical units. Files with an
    absent or different version, or with obsolete step settings, are rejected
    before controller state is changed.

    A field holding None is left out of the file entirely, which is what keeps
    an undeclared optional value distinguishable from a declared one. Every
    field of the prim-path schema carries a concrete default and is therefore
    always written.
    """

    session: TeleopSettingsProfile = field(default_factory=TeleopSettingsProfile)
    floating: BimanualControllerProfile = field(default_factory=BimanualControllerProfile)
    ik: BimanualControllerProfile = field(default_factory=BimanualControllerProfile)
    grasp: GraspControllerProfile = field(default_factory=GraspControllerProfile)
    locomotion: LocomotionProfile = field(default_factory=LocomotionProfile)
    visual_cues: VisualCuesProfile = field(default_factory=VisualCuesProfile)
    stage: StageProfile | None = None
    schema_version: int = TELEOP_PROFILE_SCHEMA_VERSION

    def to_dict(self) -> dict[str, Any]:
        """Return a YAML-serializable representation.

        Returns:
            The requested value.
        """
        return _to_yaml_value(self)


def _to_yaml_value(value: Any) -> Any:
    """Convert a profile dataclass tree into types the YAML dumper accepts.

    A dataclass field holding None is dropped, so an undeclared optional field
    leaves no key behind in the file.

    Args:
        value: Dataclass, container, or scalar to convert.

    Returns:
        The converted value.
    """
    if is_dataclass(value) and not isinstance(value, type):
        return {
            entry.name: _to_yaml_value(getattr(value, entry.name))
            for entry in fields(value)
            if getattr(value, entry.name) is not None
        }
    if isinstance(value, Mapping):
        return {str(key): _to_yaml_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_yaml_value(item) for item in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def unwrap_optional(annotation: Any) -> tuple[Any, bool]:
    """Split an annotation into its single non-None member and whether None is allowed.

    Args:
        annotation: Resolved type annotation.

    Returns:
        The annotation with None removed, paired with whether it was optional.
        An annotation that is not an optional of exactly one type is returned
        unchanged.
    """
    if get_origin(annotation) not in (Union, UnionType):
        return annotation, False
    members = [member for member in get_args(annotation) if member is not type(None)]
    if len(members) != 1:
        return annotation, False
    return members[0], True


def dataclass_from_dict(cls: type, data: Any) -> Any:
    """Reconstruct a dataclass from a plain dict, recursing into nested dataclasses.

    Missing keys use the dataclass defaults.  Extra keys are silently ignored.
    This keeps the YAML format in lockstep with the dataclass definitions.

    Args:
        cls: Dataclass to reconstruct.
        data: Value for data.

    Returns:
        The requested value.
    """
    if not isinstance(data, dict):
        return cls()

    hints = get_type_hints(cls)
    kwargs: dict[str, Any] = {}
    for f in fields(cls):
        if f.name not in data:
            continue
        value = data[f.name]
        resolved_type, optional = unwrap_optional(hints.get(f.name))
        if resolved_type is not None and is_dataclass(resolved_type):
            # An optional block given a non-mapping stays absent. Substituting an
            # empty block instead would read as a declared-but-empty one.
            kwargs[f.name] = (
                None if optional and not isinstance(value, Mapping) else dataclass_from_dict(resolved_type, value)
            )
        elif optional and value is None:
            kwargs[f.name] = None
        elif get_origin(resolved_type) is dict and isinstance(value, Mapping):
            kwargs[f.name] = dict(value)
        elif get_origin(resolved_type) is dict:
            continue
        else:
            kwargs[f.name] = value
    return cls(**kwargs)


# -- Stage block validation --


def _is_numbers(value: Any, count: int) -> bool:
    """Return whether a value is a sequence of exactly `count` numbers."""
    if isinstance(value, str) or not isinstance(value, Sequence) or len(value) != count:
        return False
    return all(is_finite_number(item) for item in value)


def _validate_stage_side(side: StageSideProfile, label: str) -> list[str]:
    """Check one side of a profile's stage block."""
    issues: list[str] = []
    try:
        side.resolve_definition()
    except ValueError as exc:
        issues.append(f"'{label}': {exc}")

    if side.spawn_position is None:
        issues.append(
            f"'{label}.spawn_position' is required, because a definition states what a component is "
            "and never where it goes"
        )
    elif not _is_numbers(side.spawn_position, 3):
        issues.append(f"'{label}.spawn_position' must be three numbers")

    if side.spawn_orientation is not None:
        if not _is_numbers(side.spawn_orientation, 4):
            issues.append(f"'{label}.spawn_orientation' must be four numbers in wxyz order")
        elif sum(float(value) ** 2 for value in side.spawn_orientation) <= 0.0:
            issues.append(f"'{label}.spawn_orientation' must have nonzero length")
    return issues


def validate_teleop_profile_stage(profile: TeleopProfile) -> list[str]:
    """Check a profile's definition references and return every problem found.

    The checks read the profile alone and perform no I/O, so they say nothing
    about whether a named definition exists. That is settled by
    :func:`~isaacsim.replicator.teleop.resolve_teleop_profile_stage`, which
    looks each name up in its registry.

    Args:
        profile: Profile to check.

    Returns:
        Problem descriptions. Empty when the profile names no definitions, or
        when every side that does is well formed.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import (
        ...     StageProfile,
        ...     StageSideProfile,
        ...     TeleopProfile,
        ...     validate_teleop_profile_stage,
        ... )

        >>> profile = TeleopProfile(
        ...     stage=StageProfile(
        ...         right=StageSideProfile(floating_gripper="xarm", spawn_position=[0.3, 0.0, 0.5])
        ...     )
        ... )
        >>> validate_teleop_profile_stage(profile)
        []
    """
    stage = profile.stage
    if stage is None:
        return []

    issues: list[str] = []
    if stage.teleop_root is not None and not str(stage.teleop_root).strip():
        issues.append("'stage.teleop_root' is empty")

    sides = [(name, getattr(stage, name)) for name in ("left", "right")]
    if all(side is None for _name, side in sides):
        issues.append("'stage' names no definition on either side")
    for name, side in sides:
        if side is not None:
            issues += _validate_stage_side(side, f"stage.{name}")
    return issues


# -- File I/O --


def get_builtin_teleop_profiles_dir() -> str:
    """Return the absolute path to the built-in teleop profile directory.

    Returns:
        The requested value.
    """
    try:
        ext_path = app_utils.get_extension_path("isaacsim.replicator.teleop")
        if ext_path:
            return str(Path(ext_path) / "data" / "teleop_profiles")
    except Exception:
        pass
    return ""


def get_last_teleop_profile_path() -> str:
    """Return the user-writable path for the auto-saved last profile.

    The autosave is kept under Kit's per-user ``${data}`` directory so opening
    and closing the Teleop window never modifies an installed extension or a
    source checkout.

    Returns:
        The requested value.
    """
    import carb.tokens

    data_dir = carb.tokens.get_tokens_interface().resolve("${data}")
    return str(Path(data_dir) / "IsaacSim" / "teleop" / "last_profile.yaml")


def scan_teleop_profiles(directory: str) -> list[tuple[str, str]]:
    """Return available YAML teleop profiles from a directory.

    Args:
        directory: Value for directory.

    Returns:
        The requested value.
    """
    profiles_dir = Path(directory)
    if not profiles_dir.is_dir():
        return []

    results: list[tuple[str, str]] = []
    for suffix in ("*.yaml", "*.yml"):
        for path in sorted(profiles_dir.glob(suffix)):
            results.append((path.stem, str(path)))
    return results


def save_teleop_profile(path: str, profile: TeleopProfile) -> tuple[bool, str]:
    """Write a unified teleop profile to YAML.

    Args:
        path: Value for path.
        profile: Value for profile.

    Returns:
        The requested value.
    """
    import os
    import tempfile

    import yaml

    from .profile_validation import prepare_teleop_profile

    temporary: str | None = None
    try:
        normalized = prepare_teleop_profile(profile)
        target = Path(path)
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=target.parent, delete=False) as file_obj:
            temporary = file_obj.name
            yaml.safe_dump(normalized.to_dict(), file_obj, default_flow_style=False, sort_keys=False)
        os.replace(temporary, target)
        return True, f"Saved to {target.name}"
    except (OSError, ValueError, TypeError, yaml.YAMLError) as exc:
        return False, f"Save failed: {exc}"
    finally:
        if temporary is not None:
            Path(temporary).unlink(missing_ok=True)


def load_teleop_profile_report(path: str) -> ProfileLoadReport:
    """Load schema 2 YAML with structured diagnostics, without touching a stage.

    Args:
        path: YAML file to read.

    Returns:
        Profile and diagnostics carrying field paths, codes, and severity. A
        report with errors has no profile. Unknown fields produce warnings.
    """
    import yaml

    from .profile_validation import ProfileIssue, ProfileLoadReport, profile_from_mapping

    try:
        with Path(path).open("r", encoding="utf-8") as file_obj:
            data = yaml.safe_load(file_obj)
    except (OSError, ValueError, yaml.YAMLError) as exc:
        return ProfileLoadReport(None, [ProfileIssue("read_failed", "", f"Failed to read {path}: {exc}")])
    if not isinstance(data, dict):
        return ProfileLoadReport(None, [ProfileIssue("invalid_type", "", f"Expected a YAML mapping in {path}")])
    return profile_from_mapping(data)


def load_teleop_profile(path: str) -> tuple[TeleopProfile | None, list[str]]:
    """Read a schema 2 teleop profile, returning readable errors.

    Missing fields use defaults. Malformed fields and unsupported versions fail
    with field-specific errors. Unknown fields are ignored with logged warnings;
    use :func:`load_teleop_profile_report` to inspect those warnings directly.

    Args:
        path: YAML file to read.

    Returns:
        Profile and error descriptions. A failed load returns no profile.
    """
    import carb

    report = load_teleop_profile_report(path)
    for issue in report.issues:
        if issue.severity == "warning":
            carb.log_warn(f"Teleop profile: {issue}")
    return report.profile, [str(issue) for issue in report.issues if issue.severity == "error"]
