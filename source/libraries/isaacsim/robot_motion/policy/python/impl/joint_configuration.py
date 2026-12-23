# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Resolve exported joint patterns and implicit-drive properties."""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any


def _resolve_limit_alias(group: Mapping[str, Any], field: str, alias: str, joint_names: list[str]) -> object:
    """Resolve a canonical limit and reject a conflicting deprecated alias.

    Args:
        group: Exported actuator configuration.
        field: Canonical limit field.
        alias: Deprecated field with the same meaning.
        joint_names: Joints selected by this actuator group.

    Returns:
        The configured scalar or pattern mapping, or None.

    Raises:
        ValueError: If both fields specify different non-null values.
    """
    value, legacy = group.get(field), group.get(alias)
    if value is not None and legacy is not None:
        for joint in joint_names:
            current = _joint_property(value, joint, None, field, joint_names=joint_names, limit=True)
            old = _joint_property(legacy, joint, None, alias, joint_names=joint_names, limit=True)
            if current != old:
                raise ValueError(f"Conflicting actuator limits {field!r} and {alias!r} for joint {joint!r}.")
    return legacy if value is None else value


def _normalize_actuator_limits(group: Mapping[str, Any], joint_names: list[str]) -> dict[str, Any]:
    """Normalize current Isaac Lab limit fields while retaining legacy defaults.

    Args:
        group: Exported actuator configuration, which is never mutated.
        joint_names: Simulator joint names used to resolve alias equivalence.

    Returns:
        A copy using the adapter's legacy internal field names.
    """
    normalized = dict(group)
    selected = _select_group_joints(group, joint_names)
    implicit = _actuator_class_name(group) in {"", "ImplicitActuator"}
    normalized["effort_limit_sim"] = _resolve_limit_alias(group, "joint_effort_limit", "effort_limit_sim", selected)
    normalized["velocity_limit_sim"] = _resolve_limit_alias(
        group, "joint_velocity_limit", "velocity_limit_sim", selected
    )
    normalized["velocity_limit"] = _resolve_limit_alias(group, "actuator_velocity_limit", "velocity_limit", selected)
    normalized["effort_limit"] = _resolve_limit_alias(group, "actuator_effort_limit", "effort_limit", selected)
    if implicit and normalized["effort_limit_sim"] is None:
        # Legacy implicit effort_limit configures the solver. The new actuator
        # effort field is telemetry-only and must never change that solver limit.
        normalized["effort_limit_sim"] = group.get("effort_limit")
    return normalized


def _matches_joint_pattern(joint_name: str, pattern: str, joint_names: list[str]) -> bool:
    """Match one Isaac Lab regular expression, including a literal USD-uniquified alias.

    Args:
        joint_name: DOF name to match.
        pattern: Joint-name pattern from the env config.
        joint_names: Complete available joint names, used to reject ambiguous import aliases.

    Returns:
        True on success.
    """
    if re.fullmatch(pattern, joint_name):
        return True

    # USD import may uniquify a literal trained name (for example, torso -> torso_1). Keep that
    # compatibility narrow: arbitrary prefixes and glob syntax are not Isaac Lab semantics.
    if pattern in joint_names:
        return False
    aliases = [name for name in joint_names if re.fullmatch(re.escape(pattern) + r"_\d+", name)]
    return aliases == [joint_name]


def _select_group_joints(group: Mapping[str, Any], joint_names: list[str]) -> list[str]:
    """Resolve one exported joint group in simulator order.

    Args:
        group: Exported actuator group.
        joint_names: Simulator joint order, also used to reject ambiguous aliases.

    Returns:
        Joints matched by the group's patterns.
    """
    patterns = group.get("joint_names_expr") or group.get("joint_names") or []
    if isinstance(patterns, str):
        patterns = [patterns]
    return [
        joint
        for joint in joint_names
        if any(_matches_joint_pattern(joint, pattern, joint_names) for pattern in patterns)
    ]


def _actuator_class_name(actuator_config: dict[str, Any]) -> str:
    """Return the trailing class name from an exported Isaac Lab actuator config.

    Args:
        actuator_config: One actuator group from the env config.

    Returns:
        The resolved string.
    """
    return str(actuator_config.get("class_type") or "").rsplit(":", 1)[-1]


@dataclass(frozen=True)
class JointProperties:
    """Per-joint simulation properties resolved in simulator DOF order.

    Each vector is ordered by ``joint_names``. A None property preserves the
    imported USD value; reset positions and velocities are always numeric.

    Args:
        joint_names: DOF names the vectors below are ordered by.
        effort_limits: Per-joint solver limits from ``joint_effort_limit`` or its
            ``effort_limit_sim`` alias. Legacy implicit groups can also use plain
            ``effort_limit``. ``actuator_effort_limit`` does not set a solver limit.
            None preserves the imported USD limit.
        velocity_limits: Per-joint solver limits from ``joint_velocity_limit`` or its
            ``velocity_limit_sim`` alias. ``actuator_velocity_limit`` and plain
            ``velocity_limit`` do not set a solver limit. None preserves the imported USD limit.
        stiffness: Per-joint drive stiffness gains.
        damping: Per-joint drive damping gains.
        armature: Per-joint rotor armature (reflected inertia); None preserves the imported value.
        friction: Optional Newton dry-friction loss, resolved only when explicitly requested.
            Otherwise entries are None and the imported value is preserved.
        default_positions: Per-joint reset positions. Policy action offsets are supplied
            separately by the IO descriptor.
        default_velocities: Per-joint reset velocities.
    """

    joint_names: tuple[str, ...]
    effort_limits: tuple[float | None, ...]
    velocity_limits: tuple[float | None, ...]
    stiffness: tuple[float | None, ...]
    damping: tuple[float | None, ...]
    armature: tuple[float | None, ...]
    friction: tuple[float | None, ...]
    default_positions: tuple[float, ...]
    default_velocities: tuple[float, ...]


def _joint_property(
    value: object, joint: str, default: float | None, label: str, *, joint_names: list[str], limit: bool = False
) -> float | None:
    """Resolve and validate a property inside its owning group, never across groups.

    Args:
        value: Scalar or group-local pattern mapping.
        joint: Simulator joint name.
        default: Value for an absent or null entry.
        label: Property name for diagnostics.
        joint_names: Complete available joint names for unambiguous alias resolution.
        limit: Whether positive infinity denotes an unlimited solver bound.

    Returns:
        Validated scalar or the absent-value sentinel.

    Raises:
        ValueError: Property patterns are ambiguous or incomplete, or the selected value is invalid.
    """
    if isinstance(value, Mapping):
        matches = [pattern for pattern in value if _matches_joint_pattern(joint, pattern, joint_names)]
        if not matches:
            raise ValueError(f"Actuator joint {joint!r} has no {label} entry in its owning group.")
        if len(matches) > 1:
            raise ValueError(f"Actuator {label} for {joint!r} matches multiple patterns: {matches}.")
        value = value[matches[0]]
    if value is None:
        value = default
    if value is None:
        return None
    number = float(value)
    if number < 0 or math.isnan(number) or (not limit and not math.isfinite(number)):
        raise ValueError(f"Actuator {label} for {joint!r} must be nonnegative and {'not NaN' if limit else 'finite'}.")
    # Both APIs use the same finite float32 limit for an exported positive infinity.
    return min(number, float.fromhex("0x1.fffffep+127")) if limit else number


def _get_scene_entity(
    data: Mapping[str, Any], entity_name: str, source: str, *, required: bool = True
) -> Mapping[str, Any]:
    """Read a scene entity, allowing missing optional entities but not malformed mappings.

    Args:
        data: Parsed environment configuration.
        entity_name: Key below the scene block.
        source: Source label for diagnostics.
        required: Whether the entity must exist.

    Returns:
        The entity's configuration, or an empty mapping for an absent optional entity.

    Raises:
        ValueError: A required entity is absent, or the scene or entity is not a mapping.
    """
    scene = data.get("scene")
    if scene is not None and not isinstance(scene, Mapping):
        raise ValueError(f"{source}: 'scene' must be a mapping to read 'scene.{entity_name}'.")
    entity = None if scene is None else scene.get(entity_name)
    if entity is None:
        if required:
            raise ValueError(f"{source}: no 'scene.{entity_name}' block.")
        return {}
    if not isinstance(entity, Mapping):
        raise ValueError(f"{source}: 'scene.{entity_name}' must be a mapping.")
    return entity


def _get_initial_state(entity: Mapping[str, Any], entity_name: str, source: str) -> Mapping[str, Any]:
    """Read an optional initial state without treating malformed values as missing.

    Args:
        entity: Validated scene entity.
        entity_name: Key below the exported scene block.
        source: Configuration label for diagnostics.

    Returns:
        The initial state, or an empty mapping when it is not configured.

    Raises:
        ValueError: The initial state is not a mapping.
    """
    initial = entity.get("init_state")
    if initial is None:
        return {}
    if not isinstance(initial, Mapping):
        raise ValueError(f"{source}: 'scene.{entity_name}.init_state' must be a mapping.")
    return initial


def _resolve_joint_properties(
    data: dict[str, Any], entity_name: str, joint_names: list[str], source: str, *, include_friction: bool = False
) -> JointProperties:
    """Resolve one scene entity's ownership first, then properties solely within that actuator group.

    Partial reset mappings default to zero, matching Isaac Lab's initialized joint
    buffers. Missing simulation limits and armatures preserve the imported USD,
    when no override is supplied.
    Mapping-valued drive properties must cover every joint owned by their group.

    Args:
        data: Parsed environment configuration.
        entity_name: Articulation entry below the ``scene`` block.
        joint_names: Simulator joint order.
        source: Source label for diagnostics.
        include_friction: Validate and resolve Newton dry-friction loss only when the consumer requests it.

    Returns:
        Validated properties in the requested joint order.

    Raises:
        ValueError: The entity is absent, or actuator ownership or a joint property is ambiguous,
            incomplete, or invalid.
        NotImplementedError: An actuator is not implicit.
    """
    entity = _get_scene_entity(data, entity_name, source)
    initial = _get_initial_state(entity, entity_name, source)
    groups = {
        name: _normalize_actuator_limits(group, joint_names) for name, group in (entity.get("actuators") or {}).items()
    }
    joints_by_group = {name: _select_group_joints(group, joint_names) for name, group in groups.items()}
    values = {key: [] for key in ("stiffness", "damping", "armature", "friction", "effort_limits", "velocity_limits")}
    for joint in joint_names:
        owners = [name for name, selected in joints_by_group.items() if joint in selected]
        if not owners:
            raise ValueError(
                f"{source}: joint {joint!r} does not match any pattern in 'scene.{entity_name}.actuators'."
            )
        if len(owners) != 1:
            raise ValueError(f"{source}: joint {joint!r} is matched by multiple actuator groups {owners}.")
        group = groups[owners[0]]
        if _actuator_class_name(group) not in {"", "ImplicitActuator"}:
            raise NotImplementedError("Policy deployment supports implicit actuators only.")
        for key, default in (("stiffness", None), ("damping", None), ("armature", None)):
            values[key].append(_joint_property(group.get(key), joint, default, key, joint_names=joint_names))
        values["friction"].append(
            _joint_property(group.get("friction"), joint, None, "friction", joint_names=joint_names)
            if include_friction
            else None
        )
        # Validate model limits even when they do not configure the solver.
        for key in ("effort_limit", "velocity_limit", "actuator_effort_limit"):
            _joint_property(group.get(key), joint, None, key, joint_names=joint_names, limit=True)
        effort = group.get("effort_limit_sim")
        values["effort_limits"].append(
            _joint_property(effort, joint, None, "effort_limit_sim", joint_names=joint_names, limit=True)
        )
        values["velocity_limits"].append(
            _joint_property(
                group.get("velocity_limit_sim"), joint, None, "velocity_limit_sim", joint_names=joint_names, limit=True
            )
        )
    defaults = [_resolve_per_joint(initial.get(key), 0.0, joint_names) for key in ("joint_pos", "joint_vel")]
    return JointProperties(
        joint_names=tuple(joint_names),
        **{key: tuple(value) for key, value in values.items()},
        default_positions=tuple(defaults[0]),
        default_velocities=tuple(defaults[1]),
    )


def _resolve_per_joint(value: object, default: float, group_joints: list[str]) -> list[float]:
    """Expand a scalar or pattern-keyed mapping to one float per joint in ``group_joints``.

    Args:
        value: Raw exported value.
        default: Value used when the config omits the field.
        group_joints: Joints belonging to the actuator group.

    Returns:
        The resulting list.

    Raises:
        ValueError: Initial-state patterns are ambiguous or a selected value is not a finite number.
    """
    resolved = []
    for joint in group_joints:
        selected = value
        if isinstance(value, Mapping):
            matches = [pattern for pattern in value if _matches_joint_pattern(joint, pattern, group_joints)]
            if len(matches) > 1:
                raise ValueError(f"Initial state for joint {joint!r} matches multiple patterns: {matches}.")
            selected = value[matches[0]] if matches else None
        try:
            number = float(default if selected is None else selected)
        except (OverflowError, TypeError, ValueError):
            raise ValueError(f"Initial state for joint {joint!r} must be a finite number.") from None
        if not math.isfinite(number):
            raise ValueError(f"Initial state for joint {joint!r} must be finite.")
        resolved.append(number)
    return resolved
