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

"""Config-driven floating-gripper helpers for scripted teleop validation."""

from __future__ import annotations

import copy
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any
from uuid import uuid4

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from pxr import PhysxSchema, Sdf, Usd, UsdPhysics

from ._bringup_utils import _copy_stage_metrics, _create_tcp_xform, _definition_relative_path, to_yaml_types
from ._definitions import (
    DefinitionDirectorySearchPath,
)
from ._definitions import is_three_numbers as _is_three_numbers
from ._definitions import (
    normalize_grasp_controller,
)
from ._definitions import optional_number as _optional_number
from ._definitions import (
    resolve_definition_asset_path_async,
    resolve_definition_relative_asset_path,
    validate_grasp_controller,
)
from ._definitions import validate_optional_number as _validate_optional_number
from .controllers import FloatingRigidBodyController, GraspController, load_grasp_config
from .coordinate_utils import CoordinateSystem
from .markers_manager import MarkersManager
from .scripted_motion import (
    MotionResult,
    PoseMap,
    make_pose,
    move_debug_markers_to_world_targets_async,
    set_debug_grasp_async,
    set_debug_markers_world_poses,
    wait_for_controllers_running_async,
)
from .scripted_types import FloatingGripperContext
from .teleop_manager import TeleopManager
from .visual_cues_manager import VisualCuesManager

_REQUIRED_GRIPPER_FIELDS = (
    "name",
    "asset_path",
    "root_xform_name",
    "rigid_root_name",
    "gripper_prim_name",
    "base_link_name",
    "tcp",
    "floating_controller",
    "grasp_controller",
)

# Starting gains for a drive this module has to author itself, which happens
# only on assets that ship a joint with no drive at all. They are deliberately
# stiff enough to hold a grasp against gravity and are expected to be replaced
# by calibrated values once the gripper closes on a real object.
_DEFAULT_DRIVE_GAINS: dict[str, dict[str, float]] = {
    "linear": {"stiffness": 1.0e4, "damping": 1.0e3, "max_force": 500.0},
    "angular": {"stiffness": 1.0e5, "damping": 1.0e4, "max_force": 500.0},
}

# Label naming this definition kind in a shared asset-path resolution error.
_ASSET_PATH_LABEL = "Floating-gripper"

# File extensions an overlay layer may be written to.
_USD_SUFFIXES = (".usd", ".usda", ".usdc")

# Extra definition directories, searched after the built-in one so a later
# directory can shadow a shipped definition. Registration order is preserved, and
# a registered directory is restored in the next session.
_extra_definition_dirs = DefinitionDirectorySearchPath("floating_grippers")

# Definitions registered directly, without a file. These win over any directory,
# which is what makes an in-memory iteration loop possible.
_registered_specs: dict[str, dict[str, Any]] = {}


def _get_floating_grippers_dir() -> Path:
    try:
        ext_path = app_utils.get_extension_path("isaacsim.replicator.teleop")
        if ext_path:
            candidate = Path(ext_path) / "data" / "floating_grippers"
            if candidate.is_dir():
                return candidate
    except Exception:
        pass

    candidate = Path(__file__).resolve().parents[3] / "data" / "floating_grippers"
    if candidate.is_dir():
        return candidate
    raise RuntimeError("Built-in floating-gripper definitions directory was not found")


def get_floating_gripper_search_path() -> tuple[str, ...]:
    """Return the directories searched for floating-gripper definitions, in order.

    Returns:
        Built-in definitions directory followed by any registered directories.
    """
    return (str(_get_floating_grippers_dir()), *(str(path) for path in _extra_definition_dirs.paths()))


def register_floating_gripper_definitions(directory: str | Path, *, persist: bool = True) -> str:
    """Add a directory of floating-gripper definition files to the search path.

    A definition can live outside installed package data, so bringing up an end
    effector does not mean writing into the extension. Registered directories are
    searched after the built-in one, so a definition here shadows a shipped
    definition of the same name.

    Args:
        directory: Directory holding ``*.yaml`` or ``*.yml`` definitions.
        persist: Record the directory under Kit's per-user ``${data}`` directory,
            so the next session searches it without being asked again. Pass False
            for a directory that belongs to one session only, such as a test's
            scratch directory. :func:`get_teleop_definition_dirs_path` names the
            record, and the ``persist_definition_dirs`` setting disables it
            wholesale.

    Returns:
        Resolved directory that was registered.

    Raises:
        NotADirectoryError: If the path is not an existing directory.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import register_floating_gripper_definitions

        >>> register_floating_gripper_definitions("/data/grippers")  # doctest: +NO_CHECK
        '/data/grippers'
    """
    return str(_extra_definition_dirs.add(directory, persist=persist))


def unregister_floating_gripper_definitions(directory: str | Path | None = None) -> None:
    """Remove registered definition directories, and stop recording them.

    Args:
        directory: Directory to drop. Removes every registered directory when
            omitted, which also empties the per-user record, so an unregistered
            directory does not return in the next session.
    """
    _extra_definition_dirs.discard(directory)


def register_floating_gripper_spec(spec: Mapping[str, Any]) -> str:
    """Register one floating-gripper definition from memory.

    Use this while iterating on a definition that is not yet worth writing to
    disk. The specification is validated on the way in, so an incomplete draft
    fails here rather than at load time.

    A specification registered this way has no directory of its own, so a
    relative ``asset_path`` or ``grasp_controller.config_path`` has nothing to
    resolve against. Give both as an absolute path, a URI, or ``builtin://``.

    Args:
        spec: Definition mapping using the same schema as the definition files.

    Returns:
        Normalized gripper name it was registered under.

    Raises:
        ValueError: If the specification is invalid.
    """
    normalized = _normalize_gripper_spec(spec, source="<registered spec>")
    _registered_specs[normalized["name"]] = normalized
    return normalized["name"]


def unregister_floating_gripper_spec(name: str | None = None) -> None:
    """Remove specifications registered from memory.

    Args:
        name: Gripper name to drop. Removes every registered specification when omitted.
    """
    if name is None:
        _registered_specs.clear()
        return
    _registered_specs.pop(name.strip().lower(), None)


def validate_floating_gripper_spec(spec: Mapping[str, Any]) -> list[str]:
    """Check a floating-gripper definition and return every problem found.

    The loader applies these same checks but raises on the first one. Collecting
    them instead is what lets a bring-up tool report everything wrong with a
    draft definition in a single pass.

    Args:
        spec: Definition mapping to check.

    Returns:
        Problem descriptions. Empty when the definition is valid.
    """
    if not isinstance(spec, Mapping):
        return ["definition must be a mapping"]

    issues = [f"missing required field '{field}'" for field in _REQUIRED_GRIPPER_FIELDS if field not in spec]
    if "name" in spec and not str(spec["name"]).strip():
        issues.append("'name' is empty")

    tcp = spec.get("tcp")
    if "tcp" in spec:
        if not isinstance(tcp, Mapping):
            issues.append("'tcp' must be a mapping")
        else:
            if not str(tcp.get("parent_link", "")).strip():
                issues.append("'tcp.parent_link' is missing or empty")
            if not str(tcp.get("prim_name", "")).strip():
                issues.append("'tcp.prim_name' is missing or empty")
            if not _is_three_numbers(tcp.get("translation")):
                issues.append("'tcp.translation' must be three numbers")
            issues += _validate_optional_number(tcp.get("linear_unit_scale"), "tcp.linear_unit_scale")

    floating = spec.get("floating_controller")
    if "floating_controller" in spec:
        if not isinstance(floating, Mapping):
            issues.append("'floating_controller' must be a mapping")
        else:
            if not _is_three_numbers(floating.get("rotation_offset_degrees")):
                issues.append("'floating_controller.rotation_offset_degrees' must be three numbers")
            for field in ("approach_axis", "jaw_axis"):
                if floating.get(field) is not None and not _is_three_numbers(floating.get(field)):
                    issues.append(f"'floating_controller.{field}' must be three numbers")
            for field in ("position_kp", "position_kd", "orientation_kp", "orientation_kd", "settle_steps"):
                issues += _validate_optional_number(floating.get(field), f"floating_controller.{field}")

    if "grasp_controller" in spec:
        issues += validate_grasp_controller(spec["grasp_controller"])
    return issues


async def validate_floating_gripper_spec_async(
    spec: Mapping[str, Any], *, base_dir: str | Path | None = None
) -> list[str]:
    """Check a floating-gripper definition and that its asset resolves.

    :func:`validate_floating_gripper_spec` checks the fields alone and performs
    no I/O, because the loader runs it on every definition it finds. This adds
    the one check that needs the assets root and a stat, which is what turns a
    definition pointing at a missing asset into a named problem instead of an
    empty reference discovered when the attach fails.

    Args:
        spec: Definition mapping to check.
        base_dir: Directory a relative ``asset_path`` is resolved against, as
            described by :func:`resolve_floating_gripper_asset_path_async`. Pass
            the directory a draft definition will be written to when checking one
            that names an asset beside it.

    Returns:
        Problem descriptions. Empty when the definition is valid and its asset
        resolves.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import (
        ...     get_floating_gripper_spec,
        ...     validate_floating_gripper_spec_async,
        ... )

        >>> spec = get_floating_gripper_spec("xarm")  # doctest: +NO_CHECK
        >>> asyncio.ensure_future(validate_floating_gripper_spec_async(spec))  # doctest: +NO_CHECK
        []
    """
    issues = validate_floating_gripper_spec(spec)
    if not isinstance(spec, Mapping) or "asset_path" not in spec:
        return issues
    try:
        await resolve_floating_gripper_asset_path_async(str(spec["asset_path"]), base_dir=base_dir)
    except (RuntimeError, ValueError) as exc:
        issues.append(str(exc))
    return issues


async def resolve_floating_gripper_asset_path_async(
    asset_path: str,
    *,
    assets_root: str | None = None,
    base_dir: str | Path | None = None,
    verify: bool = True,
) -> str:
    """Resolve a definition's ``asset_path`` to a location USD can reference.

    Four forms are accepted, and the first that applies decides:

    1. A URI carrying a scheme, such as ``omniverse://server/gripper.usda``,
       ``file:///data/gripper.usda``, or ``https://host/gripper.usda``. Used as
       authored, whichever provider serves it.
    2. An absolute path naming a file on this machine, including a Windows
       drive-letter path when running on Windows. Used as authored.
    3. A relative path naming a file inside `base_dir`, the directory the
       definition was read from. This is the form that keeps a definition and the
       overlay layer beside it loadable after the pair is moved together.
    4. Anything else, appended to the Isaac assets root. This is the shipped
       convention, ``/Isaac/Robots/<vendor>/<asset>.usd``.

    A shipped fragment is itself absolute in POSIX terms, so forms 2 and 4 can
    only be separated by asking whether the file is there, and the same question
    separates forms 3 and 4. Both are answered on the local filesystem and cost
    no network access, and the assets root is not resolved at all for forms 1
    to 3. A definition registered from memory has no directory of its own, so
    form 3 is unavailable to it and a relative value is read as form 4.

    An overlay layer written by :func:`save_floating_gripper_overlay_async` is
    referenced through form 3 when it sits beside its definition and through
    form 1 or form 2 otherwise, which is what lets a definition point outside
    the assets root.

    Args:
        asset_path: Value as authored in a gripper definition.
        assets_root: Assets root a fragment is appended to. Resolved on demand
            when omitted.
        base_dir: Directory the definition was read from, which a relative
            `asset_path` is resolved against. Pass None for a definition that has
            no directory of its own, such as one registered from memory.
        verify: Check that the resolved location exists.

    Returns:
        Location that can be passed to a USD reference.

    Raises:
        ValueError: If `asset_path` is empty, or `verify` is set and the resolved
            location does not exist.
        RuntimeError: If the assets root is needed and cannot be resolved.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import resolve_floating_gripper_asset_path_async

        >>> asyncio.ensure_future(
        ...     resolve_floating_gripper_asset_path_async(
        ...         "/Isaac/Robots/Ufactory/xarm_gripper/xarm_gripper.usd"
        ...     )
        ... )  # doctest: +NO_CHECK
    """
    return await resolve_definition_asset_path_async(
        asset_path,
        label=_ASSET_PATH_LABEL,
        assets_root=assets_root,
        base_dir=base_dir,
        verify=verify,
    )


def _is_grasp_joint_map(data: Mapping[str, Any]) -> bool:
    """Return whether a mapping is a grasp joint map rather than a gripper definition.

    A definition directory naturally holds both, since a gripper's joint map is
    authored next to it. Recognizing the joint map by shape lets both live
    together without a naming rule.
    """
    return "joints" in data and "floating_controller" not in data


def _normalize_gripper_spec(spec: Mapping[str, Any], *, source: str, base_dir: Path | None = None) -> dict[str, Any]:
    """Validate a definition and return it in resolved, typed form.

    Args:
        spec: Definition mapping to normalize.
        source: Origin used in error messages, such as a file path.
        base_dir: Directory to resolve a relative grasp config path and a
            relative asset path against.

    Returns:
        Normalized definition.

    Raises:
        ValueError: If the definition is invalid.
    """
    issues = validate_floating_gripper_spec(spec)
    if issues:
        raise ValueError(f"Floating-gripper definition '{source}' is invalid: {'; '.join(issues)}")

    tcp = spec["tcp"]
    floating = spec["floating_controller"]
    normalized = {
        "name": str(spec["name"]).strip().lower(),
        "asset_path": resolve_definition_relative_asset_path(str(spec["asset_path"]), base_dir)[0],
        "root_xform_name": str(spec["root_xform_name"]),
        "rigid_root_name": str(spec["rigid_root_name"]),
        "gripper_prim_name": str(spec["gripper_prim_name"]),
        "base_link_name": str(spec["base_link_name"]),
        "root_joint_name": str(spec.get("root_joint_name", "root_joint")),
        "tcp": {
            "parent_link": str(tcp["parent_link"]).strip(),
            "prim_name": str(tcp["prim_name"]).strip(),
            "translation": tuple(float(value) for value in tcp["translation"]),
        },
        "floating_controller": {
            "position_kp": float(floating.get("position_kp", 20.0)),
            "position_kd": float(floating.get("position_kd", 0.5)),
            "orientation_kp": float(floating.get("orientation_kp", 20.0)),
            "orientation_kd": float(floating.get("orientation_kd", 0.2)),
            "rotation_offset_degrees": tuple(float(value) for value in floating["rotation_offset_degrees"]),
        },
        "grasp_controller": normalize_grasp_controller(spec["grasp_controller"], base_dir),
    }

    # Optional descriptive fields. A person driving in VR reads these off the
    # viewport; a script cannot, so carrying them with the definition is what
    # lets an autonomous caller pick a reachable object and a workable approach.
    # Absent keys stay absent instead of defaulting, so a caller can tell an
    # undeclared value from a declared one.
    linear_unit_scale = _optional_number(tcp, "linear_unit_scale")
    if linear_unit_scale is not None:
        normalized["tcp"]["linear_unit_scale"] = linear_unit_scale
    for field in ("approach_axis", "jaw_axis"):
        if floating.get(field) is not None:
            normalized["floating_controller"][field] = tuple(float(value) for value in floating[field])
    settle_steps = _optional_number(floating, "settle_steps")
    if settle_steps is not None:
        normalized["floating_controller"]["settle_steps"] = int(settle_steps)
    if spec.get("provenance") is not None:
        normalized["provenance"] = copy.deepcopy(dict(spec["provenance"]))
    return normalized


def _load_floating_gripper_definitions() -> dict[str, dict[str, Any]]:
    import yaml

    definitions: dict[str, dict[str, Any]] = {}
    sources: dict[str, str] = {}
    for directory in get_floating_gripper_search_path():
        directory_path = Path(directory)
        for path in sorted((*directory_path.glob("*.yaml"), *directory_path.glob("*.yml"))):
            # A leading underscore marks a file that is not a definition, such as
            # a template to copy from.
            if path.name.startswith("_"):
                continue
            try:
                with path.open(encoding="utf-8") as file_obj:
                    data = yaml.safe_load(file_obj)
            except Exception as exc:
                raise RuntimeError(f"Could not read floating-gripper definition '{path}': {exc}") from exc
            if not isinstance(data, dict):
                raise RuntimeError(f"Floating-gripper definition '{path}' must contain a YAML mapping")
            if _is_grasp_joint_map(data):
                continue
            try:
                normalized = _normalize_gripper_spec(data, source=str(path), base_dir=directory_path)
            except ValueError as exc:
                raise RuntimeError(str(exc)) from exc
            # A later directory shadowing an earlier one is the documented way to
            # override a shipped definition, so only a collision inside a single
            # directory is an authoring mistake.
            name = normalized["name"]
            if sources.get(name) == directory:
                raise RuntimeError(f"Duplicate floating-gripper definition '{name}' in '{directory}'")
            definitions[name] = normalized
            sources[name] = directory

    definitions.update(copy.deepcopy(_registered_specs))
    if not definitions:
        raise RuntimeError("No floating-gripper definitions were found")
    return definitions


def get_supported_floating_grippers() -> tuple[str, ...]:
    """Return names of all config-defined floating grippers."""
    return tuple(sorted(_load_floating_gripper_definitions()))


def get_floating_gripper_spec(name: str | Mapping[str, Any]) -> dict[str, Any]:
    """Return one config-defined floating-gripper specification.

    Args:
        name: Stable gripper name.

    Returns:
        Independent copy of the matching YAML definition.
    """
    if isinstance(name, Mapping):
        return _normalize_gripper_spec(name, source="<draft>")
    definitions = _load_floating_gripper_definitions()
    normalized = name.strip().lower()
    if normalized not in definitions:
        supported = ", ".join(sorted(definitions))
        raise ValueError(f"Unsupported floating gripper '{name}'. Supported grippers: {supported}")
    return copy.deepcopy(definitions[normalized])


def get_floating_gripper_paths(teleop_root: str, side: str, gripper: str | Mapping[str, Any]) -> dict[str, str]:
    """Resolve instance prim paths from a config-defined gripper specification."""
    normalized_side = side.strip().lower()
    if normalized_side not in ("left", "right"):
        raise ValueError(f"Unsupported controller side '{side}'")
    spec = get_floating_gripper_spec(gripper) if isinstance(gripper, str) else dict(gripper)
    root_xform = f"{teleop_root}/gripper_origin_xform/{normalized_side}_{spec['root_xform_name']}"
    gripper_path = f"{root_xform}/{spec['gripper_prim_name']}"
    tcp = spec["tcp"]
    return {
        "root_xform": root_xform,
        "rigid_root": f"{root_xform}/{spec['rigid_root_name']}",
        "gripper": gripper_path,
        "root_joint": f"{gripper_path}/{spec['root_joint_name']}",
        "base_link": f"{gripper_path}/{spec['base_link_name']}",
        "tcp": f"{gripper_path}/{tcp['parent_link']}/{tcp['prim_name']}",
    }


def _create_floating_rigid_root(path: str) -> None:
    from isaacsim.core.experimental.objects import Cube
    from isaacsim.core.experimental.prims import GeomPrim

    Cube(path, sizes=1.0, scales=(0.01, 0.01, 0.01))
    geometry = GeomPrim(path, apply_collision_apis=True)
    geometry.set_enabled_collisions([False])
    RigidPrim(path)
    stage = stage_utils.get_current_stage()
    prim = stage.GetPrimAtPath(path)
    prim_utils.ensure_api(prim, UsdPhysics.ArticulationRootAPI)
    prim_utils.ensure_api(prim, PhysxSchema.PhysxArticulationAPI)
    Articulation(path).set_enabled_self_collisions(False)


def _gripper_subtree(stage: Usd.Stage, gripper_path: str, predicate: Callable[[Usd.Prim], bool]) -> list[Usd.Prim]:
    """Prims at or under the gripper prim that satisfy a predicate.

    Scoped by prim path rather than by name so the sibling floating rigid root,
    whose name shares a prefix with the gripper prim, is never included.
    """
    gripper_prim = stage.GetPrimAtPath(gripper_path)
    if not gripper_prim or not gripper_prim.IsValid():
        raise RuntimeError(f"No gripper prim at {gripper_path}")
    return prim_utils.get_all_matching_child_prims(
        gripper_prim, predicate=lambda prim, _: predicate(prim), include_self=True
    )


def _relocate_articulation_root(stage: Usd.Stage, gripper_path: str, target: Usd.Prim | None) -> list[str]:
    """Leave one articulation root inside a gripper subtree, or none at all.

    An asset built to bolt onto something else puts its articulation root on its
    top prim, which is correct until a root joint exists. Leaving it there nests
    one articulation inside another, and the result reports a plausible tracking
    error while nothing physically moves.

    Removal is a list-op deletion, so it composes over the reference arcs a
    definition or an overlay layer adds rather than needing the asset edited.

    Args:
        stage: Stage holding the resolved gripper reference.
        gripper_path: Prim path of the gripper.
        target: Prim the articulation root is moved onto. Pass None when an
            enclosing articulation owns the gripper, which is the assembled case.

    Returns:
        Paths the articulation root was removed from.
    """
    moved_from = []
    for prim in _gripper_subtree(
        stage, gripper_path, lambda prim: prim_utils.has_api(prim, UsdPhysics.ArticulationRootAPI)
    ):
        if target is not None and prim == target:
            continue
        prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
        moved_from.append(str(prim.GetPath()))
    if target is not None:
        prim_utils.ensure_api(target, UsdPhysics.ArticulationRootAPI)
        prim_utils.ensure_api(target, PhysxSchema.PhysxArticulationAPI)
    return moved_from


def _author_gripper_drives(
    stage: Usd.Stage,
    gripper_path: str,
    drive_gains: Mapping[str, Mapping[str, float]] | None,
) -> tuple[list[str], list[dict[str, Any]], list[dict[str, Any]]]:
    """Give a gripper's joints a drive when its asset declares none, and list the map candidates.

    Drives are only authored when the asset declares none anywhere. An asset that
    drives one joint has already said which joint actuates the others, whether
    through mimic joints or a closed linkage, and adding drives to the rest would
    fight that mechanism instead of completing it.

    Args:
        stage: Stage holding the resolved gripper reference.
        gripper_path: Prim path of the gripper.
        drive_gains: Gains for drives this function creates, keyed by ``linear``
            and ``angular``. Missing entries fall back to the module defaults.

    Returns:
        Names of the joints a drive was authored on, the candidates a grasp joint
        map may name, and the candidates that were excluded with the reason.

    Raises:
        RuntimeError: If the gripper has no non-mimic revolute or prismatic
            joint, so there is nothing to open or close.
    """
    gains = {kind: dict(values) for kind, values in _DEFAULT_DRIVE_GAINS.items()}
    for kind, values in (drive_gains or {}).items():
        gains.setdefault(kind, {}).update(values)

    candidates = []
    for prim in _gripper_subtree(
        stage,
        gripper_path,
        lambda prim: prim.IsA(UsdPhysics.RevoluteJoint) or prim.IsA(UsdPhysics.PrismaticJoint),
    ):
        if prim.HasAPI(PhysxSchema.PhysxMimicJointAPI):
            continue
        revolute = prim.IsA(UsdPhysics.RevoluteJoint)
        kind = "angular" if revolute else "linear"
        schema = UsdPhysics.RevoluteJoint(prim) if revolute else UsdPhysics.PrismaticJoint(prim)
        lower, upper = schema.GetLowerLimitAttr().Get(), schema.GetUpperLimitAttr().Get()
        candidates.append(
            {
                "prim": prim,
                "name": prim.GetName(),
                "path": str(prim.GetPath()),
                "kind": kind,
                "lower_limit": None if lower is None else float(lower),
                "upper_limit": None if upper is None else float(upper),
                "has_drive": bool(prim.HasAPI(UsdPhysics.DriveAPI, kind)),
            }
        )

    if not candidates:
        raise RuntimeError(
            f"{gripper_path} has no non-mimic revolute or prismatic joint, so there is nothing to open or close. "
            "Every joint being a mimic, or there being no joints at all, is an authoring gap this cannot fill."
        )

    applied = []
    if not any(candidate["has_drive"] for candidate in candidates):
        for candidate in candidates:
            kind = candidate["kind"]
            drive = UsdPhysics.DriveAPI.Apply(candidate["prim"], kind)
            drive.CreateTypeAttr().Set("force")
            drive.CreateStiffnessAttr().Set(float(gains[kind]["stiffness"]))
            drive.CreateDampingAttr().Set(float(gains[kind]["damping"]))
            drive.CreateMaxForceAttr().Set(float(gains[kind]["max_force"]))
            candidate["has_drive"] = True
            applied.append(candidate["name"])

    # Candidates for a grasp joint map, and why each rejection was rejected. A
    # joint with an infinite limit cannot be in a map at all, since a map takes
    # a normalized input onto a target range.
    drive_joints, excluded = [], []
    for candidate in candidates:
        if not candidate["has_drive"]:
            excluded.append({"name": candidate["name"], "reason": "no drive"})
            continue
        limits = (candidate["lower_limit"], candidate["upper_limit"])
        if any(limit is None or not np.isfinite(limit) for limit in limits):
            excluded.append({"name": candidate["name"], "reason": "unbounded limits"})
            continue
        drive_joints.append({key: candidate[key] for key in ("name", "path", "kind", "lower_limit", "upper_limit")})
    return applied, drive_joints, excluded


def repair_floating_gripper_asset(
    stage: Usd.Stage,
    paths: Mapping[str, str],
    *,
    drive_gains: Mapping[str, Mapping[str, float]] | None = None,
) -> dict[str, Any]:
    """Author the physics schemas a floating-gripper attach needs but an asset omits.

    An end effector authored to bolt onto a robot arm often carries no root joint
    of its own, because the arm supplies one, and it places its articulation root
    on its top prim rather than on that absent joint. Both are structural
    conventions rather than properties of the asset, so both can be supplied
    here. A joint with no drive at all is the third case.

    Every change is additive and lands in the current edit target, so the
    referenced asset is untouched and stays canonical. Call this after the asset
    reference has resolved and before attaching, which is what passing
    ``repair=True`` to :func:`load_floating_grippers_async` arranges.

    Args:
        stage: Stage holding the resolved gripper reference.
        paths: Prim paths for one gripper, as returned by
            :func:`get_floating_gripper_paths`.
        drive_gains: Gains for drives this function creates, keyed by ``linear``
            and ``angular``, each mapping ``stiffness``, ``damping``, and
            ``max_force``. Missing entries fall back to the module defaults.
            Drives the asset already declares are never modified, and drives are
            only ever created for an asset that declares none at all.

    Returns:
        A report of what was missing, with keys ``root_joint_created``,
        ``articulation_root_moved_from``, ``drive_api_applied``,
        ``drive_joints``, and ``excluded_joints``. ``drive_joints`` lists the
        candidates for a grasp joint map rather than the map itself: on a closed
        linkage most of them are moved by the mechanism, and driving them
        alongside it destabilizes the articulation, so which subset actuates the
        grasp has to be settled by running one. The report is also the provenance
        an autonomous caller should record in the definition it writes, since a
        repaired gripper is not the asset the vendor shipped.

    Note:
        A repaired asset attaches, which is a structural guarantee, not a promise
        that it simulates well. A closed linkage or a many-bodied hand can still
        be too poorly conditioned to hold a pose, and no schema this function
        writes can change that.

    Raises:
        RuntimeError: The gripper prim is missing, the configured base link is
            absent or is not a rigid body, or a prim already occupies the root
            joint path with an incompatible type. None of those are repairable by
            authoring schemas.
    """
    base_link_prim = stage.GetPrimAtPath(paths["base_link"])
    if not base_link_prim or not base_link_prim.IsValid():
        raise RuntimeError(f"No base link at {paths['base_link']}; check base_link_name against the asset")
    if not prim_utils.has_api(base_link_prim, UsdPhysics.RigidBodyAPI):
        raise RuntimeError(
            f"Base link {paths['base_link']} is not a rigid body, so nothing can be attached to the floating root. "
            "An asset with no rigid bodies is a visual prop, not a simulable gripper."
        )

    report: dict[str, Any] = {}

    root_joint_prim = stage.GetPrimAtPath(paths["root_joint"])
    already_present = bool(root_joint_prim and root_joint_prim.IsValid())
    if already_present and not root_joint_prim.IsA(UsdPhysics.FixedJoint):
        raise RuntimeError(
            f"{paths['root_joint']} exists but is a {root_joint_prim.GetTypeName()}, not a fixed joint; "
            "point root_joint_name at a free path instead"
        )
    joint = UsdPhysics.FixedJoint.Define(stage, paths["root_joint"])
    if not joint.GetBody1Rel().GetTargets():
        joint.CreateBody1Rel().SetTargets([Sdf.Path(paths["base_link"])])
    report["root_joint_created"] = not already_present

    # The articulation root belongs on the root joint, which is where every
    # attachable asset puts it.
    report["articulation_root_moved_from"] = _relocate_articulation_root(stage, paths["gripper"], joint.GetPrim())

    # A joint the grasp controller could drive but that carries no drive is
    # invisible to it, so the gripper configures with zero controllable joints.
    applied, drive_joints, excluded = _author_gripper_drives(stage, paths["gripper"], drive_gains)
    report["drive_api_applied"] = applied
    report["drive_joints"] = drive_joints
    report["excluded_joints"] = excluded
    return report


def _log_repair_report(side: str, gripper: str, report: Mapping[str, Any]) -> None:
    """Announce a repair, since it edits the stage on the caller's behalf."""
    changes = []
    if report.get("root_joint_created"):
        changes.append("authored a fixed root joint")
    if report.get("articulation_root_moved_from"):
        changes.append(f"moved the articulation root off {', '.join(report['articulation_root_moved_from'])}")
    if report.get("drive_api_applied"):
        changes.append(f"added a drive to {', '.join(report['drive_api_applied'])}")
    summary = "; ".join(changes) if changes else "nothing to repair"
    print(f"[Teleop][Repair] {side} '{gripper}': {summary}")


def _write_overlay_definition(
    spec: Mapping[str, Any],
    definition_path: Path,
    overlay_file: Path,
    asset_uri: str,
    report: Mapping[str, Any],
) -> None:
    """Write the companion definition that loads a gripper from its overlay."""
    import yaml

    definition = to_yaml_types(spec)
    definition["asset_path"] = _definition_relative_path(overlay_file, definition_path)

    # A grasp joint map is a companion file too, and one already resolved to an
    # absolute path would pin the definition to this machine just as an absolute
    # overlay path would. A `builtin://` URI and an already relative value are
    # both portable as authored.
    grasp = definition.get("grasp_controller")
    config_path = str(grasp.get("config_path", "")) if isinstance(grasp, dict) else ""
    if config_path and not config_path.startswith("builtin://") and Path(config_path).is_absolute():
        grasp["config_path"] = _definition_relative_path(config_path, definition_path)

    provenance = definition.get("provenance")
    provenance = dict(provenance) if isinstance(provenance, Mapping) else {}
    provenance["asset_path"] = "overlay"
    provenance["source_asset_path"] = str(spec["asset_path"])
    provenance["source_asset_uri"] = asset_uri
    provenance["overlay_repair"] = to_yaml_types(report)
    definition["provenance"] = provenance

    definition_path.parent.mkdir(parents=True, exist_ok=True)
    with definition_path.open("w", encoding="utf-8") as file_obj:
        file_obj.write(
            "# Floating-gripper definition generated alongside a repair overlay layer.\n"
            "# 'asset_path' points at the overlay, so this gripper loads without a repair call.\n"
            "# It is relative to this file whenever the overlay sits beside it, so the pair can be\n"
            "# moved or checked out anywhere and still load; keep the two files together.\n"
            "# 'provenance.overlay_repair' records which schemas the vendor asset was missing.\n\n"
        )
        yaml.safe_dump(definition, file_obj, sort_keys=False, default_flow_style=False)


async def save_floating_gripper_overlay_async(
    gripper: str | Mapping[str, Any],
    overlay_path: str | Path,
    *,
    definition_path: str | Path | None = None,
    drive_gains: Mapping[str, Mapping[str, float]] | None = None,
) -> dict[str, Any]:
    """Write a standalone overlay layer that makes a gripper asset attachable.

    The overlay is a few kilobytes of USD that references the vendor asset and
    carries the schemas :func:`repair_floating_gripper_asset` authors at runtime.
    Point a definition's ``asset_path`` at it and the gripper attaches with no
    repair call, which is what makes a repair outlive the session that found it.
    The asset is referenced rather than copied, so the vendor file stays
    canonical, a vendor update is picked up rather than silently going stale, and
    megabytes of geometry are not duplicated to carry a page of schema.

    The overlay is composed on its own stage, so this neither reads nor modifies
    the current stage and can run before anything is loaded. The reference is
    written as the resolved location of the asset, which is a server URI whenever
    the assets root is one, so an overlay over an asset from the assets root
    resolves the same on any machine.

    An overlay expresses schema opinions over a reference, so it cannot change an
    asset's linear units. A millimetre-authored articulation stays
    millimetre-authored, and a definition wrapping one still needs a
    millimetre-scaled ``tcp.translation``.

    Args:
        gripper: Gripper name, or a definition mapping being iterated on. Only
            ``asset_path``, ``gripper_prim_name``, ``base_link_name``, and
            ``root_joint_name`` are read.
        overlay_path: File the overlay layer is written to, with a ``.usd``,
            ``.usda``, or ``.usdc`` extension. An existing file is replaced.
        definition_path: File a companion definition is written to, carrying this
            specification with ``asset_path`` pointing at the overlay and the
            repair recorded under ``provenance``. An overlay written inside this
            file's own directory is named relative to it, so the pair stays
            loadable after being moved or checked out elsewhere. Pass None to
            write only the overlay.
        drive_gains: Gains for drives the repair creates, as described by
            :func:`repair_floating_gripper_asset`.

    Returns:
        A report with keys ``overlay_path``, ``definition_path``, ``asset_uri``,
        ``gripper_prim_path``, and ``repair``, the last being the report
        :func:`repair_floating_gripper_asset` returned while authoring the
        overlay. ``repair`` names the joints a grasp map for this gripper should
        list, which is still the one thing the overlay cannot settle.

    Raises:
        ValueError: If the specification omits a field the overlay needs, or
            `overlay_path` does not name a USD file.
        RuntimeError: If the asset cannot be opened as a USD layer, or the repair
            cannot complete. The latter means the asset is not repairable, which
            no persistence format changes.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import save_floating_gripper_overlay_async

        >>> asyncio.ensure_future(
        ...     save_floating_gripper_overlay_async(
        ...         "hand_e",
        ...         "/tmp/hand_e_overlay.usda",
        ...         definition_path="/tmp/grippers/hand_e_overlay.yaml",
        ...     )
        ... )  # doctest: +NO_CHECK
    """
    spec = get_floating_gripper_spec(gripper) if isinstance(gripper, str) else dict(gripper)
    missing = [
        field for field in ("asset_path", "gripper_prim_name", "base_link_name") if not str(spec.get(field, "")).strip()
    ]
    if missing:
        raise ValueError(f"An overlay needs {', '.join(missing)} in the gripper definition")

    overlay_file = Path(overlay_path).expanduser()
    if overlay_file.suffix.lower() not in _USD_SUFFIXES:
        raise ValueError(f"Overlay path '{overlay_file}' must end in one of {', '.join(_USD_SUFFIXES)}")

    asset_uri = await resolve_floating_gripper_asset_path_async(str(spec["asset_path"]))
    if Sdf.Layer.FindOrOpen(asset_uri) is None:
        raise RuntimeError(f"'{asset_uri}' resolved but could not be opened as a USD layer")

    gripper_prim_path = f"/{str(spec['gripper_prim_name']).strip('/')}"
    root_joint_name = str(spec.get("root_joint_name") or "root_joint")
    paths = {
        "gripper": gripper_prim_path,
        "base_link": f"{gripper_prim_path}/{str(spec['base_link_name']).strip('/')}",
        "root_joint": f"{gripper_prim_path}/{root_joint_name.strip('/')}",
    }

    overlay_stage = Usd.Stage.CreateInMemory()
    prim = overlay_stage.DefinePrim(gripper_prim_path, "Xform")
    if not prim.GetReferences().AddReference(Sdf.Reference(asset_uri)):
        raise RuntimeError(f"Could not reference '{asset_uri}' from the overlay layer")
    overlay_stage.SetDefaultPrim(prim)
    _copy_stage_metrics(asset_uri, overlay_stage)

    report = repair_floating_gripper_asset(overlay_stage, paths, drive_gains=drive_gains)

    overlay_file.parent.mkdir(parents=True, exist_ok=True)
    overlay_stage.GetRootLayer().Export(str(overlay_file))
    # A layer already open under this identifier would otherwise keep serving the
    # previous contents to the next reference, which hides an overlay rewritten
    # during one session.
    written = Sdf.Layer.Find(str(overlay_file))
    if written is not None:
        written.Reload(force=True)

    resolved_definition_path = None
    if definition_path is not None:
        resolved_definition_path = Path(definition_path).expanduser()
        _write_overlay_definition(spec, resolved_definition_path, overlay_file, asset_uri, report)

    return {
        "overlay_path": str(overlay_file),
        "definition_path": None if resolved_definition_path is None else str(resolved_definition_path),
        "asset_uri": asset_uri,
        "gripper_prim_path": gripper_prim_path,
        "repair": report,
    }


def _attach_to_floating_root(stage: Usd.Stage, paths: Mapping[str, str]) -> None:
    """Retarget an asset's authored root joint to the floating rigid body."""
    root_joint_prim = stage.GetPrimAtPath(paths["root_joint"])
    if not root_joint_prim or not root_joint_prim.IsValid() or not root_joint_prim.IsA(UsdPhysics.FixedJoint):
        raise RuntimeError(
            f"Expected an authored fixed root joint at {paths['root_joint']}. "
            "Assets built to bolt onto an arm often omit it; pass repair=True to load_floating_grippers_async "
            "to have one authored on the stage."
        )

    joint = UsdPhysics.FixedJoint(root_joint_prim)
    if not joint.GetBody1Rel().GetTargets():
        joint.CreateBody1Rel().SetTargets([Sdf.Path(paths["base_link"])])
    joint.GetBody0Rel().SetTargets([Sdf.Path(paths["rigid_root"])])


def _disable_gravity(stage: Usd.Stage, root_path: str) -> None:
    root = stage.GetPrimAtPath(root_path)
    if not root or not root.IsValid():
        return
    rigid_bodies = prim_utils.get_all_matching_child_prims(
        root,
        predicate=lambda prim, _: prim_utils.has_api(prim, UsdPhysics.RigidBodyAPI),
        include_self=True,
    )
    if rigid_bodies:
        RigidPrim([str(prim.GetPath()) for prim in rigid_bodies]).set_enabled_gravities(False)


async def load_floating_grippers_async(
    assignments: Mapping[str, str | Mapping[str, Any]],
    spawn_poses: PoseMap,
    *,
    teleop_root: str = "/World/Teleop",
    disable_gravity: bool = True,
    repair: bool = False,
    repair_reports: dict[str, dict[str, Any]] | None = None,
) -> dict[str, dict[str, str]]:
    """Load config-defined grippers and attach them to floating rigid roots.

    Args:
        assignments: Gripper name per side.
        spawn_poses: Spawn pose per side.
        teleop_root: Prim path the gripper hierarchy is built under.
        disable_gravity: Disable gravity on every rigid body in the hierarchy.
        repair: Author the missing physics schemas described in
            :func:`repair_floating_gripper_asset` after each reference resolves
            and before it is attached. Leave it off for an asset known to attach,
            so an unexpected authoring gap stays an error rather than becoming a
            silent stage edit.
        repair_reports: Filled with the repair report per side when `repair` is
            set. Pass a dict to record which schemas an asset was missing.
    """
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.experimental.prims import XformPrim

    if set(assignments) != set(spawn_poses):
        raise ValueError("Assignment and spawn-pose sides must match")
    if not assignments:
        raise ValueError("At least one gripper assignment is required")

    # Resolve all assets before modifying the stage; local-only loads need no assets server.
    specs = {side: get_floating_gripper_spec(name) for side, name in assignments.items()}
    asset_paths = {
        side: await resolve_floating_gripper_asset_path_async(spec["asset_path"]) for side, spec in specs.items()
    }

    stage_utils.define_prim(teleop_root, "Xform")
    origins_path = f"{teleop_root}/gripper_origin_xform"
    stage_utils.define_prim(origins_path, "Xform")
    XformPrim(origins_path, reset_xform_op_properties=True).set_world_poses(
        positions=np.zeros((1, 3), dtype=np.float64)
    )

    resolved: dict[str, dict[str, str]] = {}
    for side, spec in specs.items():
        paths = get_floating_gripper_paths(teleop_root, side, spec)
        position, _orientation = make_pose(*spawn_poses[side])
        stage_utils.define_prim(paths["root_xform"], "Xform")
        # The floating controller caches the controlled body's authored world
        # orientation as an asset offset. Keep scripted wrapper roots at identity
        # so the marker orientation and YAML tool-frame offset are each applied once.
        XformPrim(paths["root_xform"], reset_xform_op_properties=True).set_world_poses(
            positions=np.asarray([position], dtype=np.float64),
            orientations=np.asarray([[1.0, 0.0, 0.0, 0.0]], dtype=np.float64),
        )
        _create_floating_rigid_root(paths["rigid_root"])
        stage_utils.add_reference_to_stage(asset_paths[side], paths["gripper"])
        resolved[side] = paths

    for _ in range(300):
        await app_utils.update_app_async(steps=1)
        if not stage_utils.is_stage_loading():
            break
    if stage_utils.is_stage_loading():
        raise RuntimeError("Timed out while loading floating-gripper assets")

    stage = stage_utils.get_current_stage()
    for side, paths in resolved.items():
        spec = specs[side]
        if repair:
            report = repair_floating_gripper_asset(stage, paths)
            if repair_reports is not None:
                repair_reports[side] = report
            _log_repair_report(side, spec["name"], report)
        _attach_to_floating_root(stage, paths)
        _create_tcp_xform(paths["tcp"], spec["tcp"]["translation"])
        if disable_gravity:
            _disable_gravity(stage, paths["root_xform"])
    return resolved


async def setup_floating_gripper_controllers_async(
    assignments: Mapping[str, str | Mapping[str, Any]],
    paths: Mapping[str, Mapping[str, str]],
    initial_poses: PoseMap,
    *,
    marker_scale: float = 0.05,
    visual_cues: bool = True,
    visual_cue_reference_z: float = 0.0,
) -> FloatingGripperContext:
    """Configure controllers and return a dictionary described by FloatingGripperContext.

    A setup that fails releases the managers and markers it created before
    raising. The timeline and the loaded prims are left as they are.
    """
    if set(assignments) != set(paths) or set(initial_poses) != set(assignments):
        raise ValueError("Assignment, path, and initial-pose sides must match")

    context: FloatingGripperContext = {
        "assignments": dict(assignments),
        "paths": {side: dict(value) for side, value in paths.items()},
        "active_sides": tuple(assignments),
        "markers": MarkersManager(namespace=f"/TeleopScript_{uuid4().hex}"),
        "floating": FloatingRigidBodyController(),
        "grasp": GraspController(),
        "manager": TeleopManager(interactive=False),
        "visual_cues": VisualCuesManager() if visual_cues else None,
        "handles": {},
        "grasp_sides": (),
    }

    try:
        await _configure_floating_gripper_controllers_async(
            context,
            initial_poses,
            marker_scale=marker_scale,
            visual_cue_reference_z=visual_cue_reference_z,
        )
    except BaseException:
        # The manager holds timeline and update subscriptions, so release it
        # before the caller loses the only reference to it.
        try:
            stop_floating_gripper_controllers(context)
        except Exception as exc:  # noqa: BLE001
            carb.log_warn(f"Releasing floating-gripper controllers after a failed setup raised: {exc}")
        raise
    return context


async def _configure_floating_gripper_controllers_async(
    context: FloatingGripperContext,
    initial_poses: PoseMap,
    *,
    marker_scale: float,
    visual_cue_reference_z: float,
) -> None:
    """Wire, start, and verify the controllers of a context being built.

    Args:
        context: Context being built by
            :func:`setup_floating_gripper_controllers_async`, filled in place.
        initial_poses: Initial marker pose per side.
        marker_scale: Debug marker frame scale.
        visual_cue_reference_z: Height the visual cues are drawn relative to.

    Raises:
        RuntimeError: If a marker, controller, grasp configuration, or visual cue
            cannot be created or started.
    """
    assignments = context["assignments"]
    paths = context["paths"]
    active_sides = context["active_sides"]

    context["manager"].set_markers_manager(context["markers"])
    context["manager"].set_floating_controller(context["floating"])
    context["manager"].set_grasp_controller(context["grasp"])
    context["manager"].set_coordinate_system(CoordinateSystem.ISAAC_SIM)
    context["manager"].disable_tracking_space()
    context["markers"].set_frame_scale(marker_scale)
    for marker_name in ("origin", *active_sides):
        ok, message = context["markers"].ensure_marker(marker_name)
        if not ok:
            raise RuntimeError(f"Could not create marker '{marker_name}': {message}")
    context["manager"].set_debug_tracking(True)
    for side in ("left", "right"):
        context["manager"].set_floating_side_assigned(side, side in active_sides)

    specs = {side: get_floating_gripper_spec(assignments[side]) for side in active_sides}
    for side in active_sides:
        settings = specs[side]["floating_controller"]
        context["floating"].set_prim_path(side, paths[side]["rigid_root"])
        context["floating"].set_gains(
            settings["position_kp"],
            settings["position_kd"],
            settings["orientation_kp"],
            settings["orientation_kd"],
            side=side,
        )
        context["floating"].set_target_rotation_offsets(side, *settings["rotation_offset_degrees"])
        valid, message = context["floating"].validate(side)
        if not valid or not context["floating"].configure(side):
            raise RuntimeError(f"Could not configure {side} floating controller: {message}")
        context["handles"][side] = RigidPrim(paths[side]["rigid_root"])

    set_debug_markers_world_poses(context["markers"], initial_poses)

    app_utils.play()
    context["manager"].set_floating_tracking(True)
    await app_utils.update_app_async(steps=1)
    controllers = dict.fromkeys(active_sides, context["floating"])
    if not await wait_for_controllers_running_async(
        controllers,
        app_utils.update_app_async,
        max_steps=29,
    ):
        raise RuntimeError("Floating controllers did not start")

    grasp_sides = []
    for side in active_sides:
        settings = specs[side]["grasp_controller"]
        config, errors = load_grasp_config(settings["config_path"])
        if config is None or errors:
            raise RuntimeError(f"Could not load {side} grasp config: {errors}")
        if not context["grasp"].configure(paths[side]["gripper"], side, config):
            raise RuntimeError(f"Could not configure {side} grasp controller")
        context["grasp"].set_side_tracking_enabled(side, True)
        context["manager"].set_debug_trigger(side, 0.0)
        # The debug snapshot is initialized to zero, so assigning zero again
        # does not create an input transition. Apply the open target explicitly
        # before the scripted approach begins.
        context["grasp"].set_input(side, 0.0)
        grasp_sides.append(side)
    context["grasp_sides"] = tuple(grasp_sides)
    context["manager"].set_grasp_tracking(bool(grasp_sides))

    if context["visual_cues"] is not None:
        context["visual_cues"].set_reference_z(visual_cue_reference_z)
        for side in active_sides:
            context["visual_cues"].set_override_prim_path(side, paths[side]["tcp"])
            ok, message = context["visual_cues"].show_side(side)
            if not ok:
                raise RuntimeError(f"Could not create {side} visual cue: {message}")


async def move_floating_grippers_to_targets_async(
    context: FloatingGripperContext,
    targets: PoseMap,
    *,
    sample_count: int = 100,
    position_tolerance: float = 0.01,
    orientation_tolerance: float = np.pi,
    max_steps_per_target: int = 30,
) -> MotionResult:
    """Execute one tolerance-gated scripted move for configured grippers."""
    import isaacsim.core.experimental.utils.app as app_utils

    async def update_async() -> None:
        await app_utils.update_app_async(steps=1)

    if set(targets) != set(context["active_sides"]):
        raise ValueError("Target sides must match active sides")
    return await move_debug_markers_to_world_targets_async(
        context["markers"],
        context["handles"],
        targets,
        update_async,
        sample_count=sample_count,
        position_tolerance=position_tolerance,
        orientation_tolerance=orientation_tolerance,
        max_steps_per_target=max_steps_per_target,
    )


async def set_floating_gripper_grasp_async(context: Mapping[str, Any], close: bool, *, settle_steps: int = 60) -> None:
    """Open or close configured floating grippers and settle the simulation."""
    await set_debug_grasp_async(
        context["manager"],
        context["grasp_sides"],
        close,
        app_utils.update_app_async,
        settle_steps=settle_steps,
    )


def stop_floating_gripper_controllers(context: Mapping[str, Any]) -> None:
    """Stop scripted controllers and release their teleop-session resources."""
    context["manager"].set_floating_tracking(False)
    context["manager"].set_grasp_tracking(False)
    if context["visual_cues"] is not None:
        context["visual_cues"].hide_all()
    context["markers"].remove_all_markers()
    context["manager"].destroy()
