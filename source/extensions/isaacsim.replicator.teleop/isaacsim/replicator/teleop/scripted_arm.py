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

r"""Config-driven robot-arm helpers for scripted teleop validation.

An arm definition carries what a USD asset does not: which link the end effector
is, how that link's frame is rotated relative to the shared teleop tool
convention, which solver drives it, and a starting posture. Everything the asset
does carry - the articulation's links, its joints, and the kinematic chain
between them - is derived at load time and never written into a definition.

No field names a DOF index or a DOF count. Both are properties of the simulated
articulation rather than of the arm, and PhysX orders DOFs by kinematic depth
rather than by authored order, so either would be a stale copy of something that
has to be resolved at runtime anyway. Joints are named, and their indices are
looked up.

An arm may carry its own hand. An arm such as the Franka Panda is one asset
with both, and its finger joints share the arm's articulation
without sitting on the root-to-end-effector chain. Such an arm declares a
``grasp_controller`` naming the joint map that closes the hand and a ``tcp``
naming where the tool point sits on it, and both are optional\\: an arm ending in
a bare flange declares neither and behaves exactly as an arm with no hand does.
The two controllers never write each other's DOFs, because IK resolves the
chain's joints by name and the grasp controller resolves its own by name against
the same articulation.

The Jacobian-based solvers require a fixed base; PINK also supports floating
bases through its model Jacobian. See
:class:`~isaacsim.replicator.teleop.RobotIKController`.
"""

from __future__ import annotations

import copy
import math
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any, get_args

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim, XformPrim
from pxr import Usd, UsdPhysics

from ._bringup_utils import _create_tcp_xform
from ._definitions import (
    ARM_IK_NUMERIC_SETTINGS,
    DefinitionDirectorySearchPath,
    is_three_numbers,
    normalize_grasp_controller,
    optional_number,
    removed_timing_settings_issues,
    resolve_definition_asset_path_async,
    resolve_definition_relative_asset_path,
    validate_grasp_controller,
    validate_optional_number,
)
from .arm_workspace import (
    _classify_position,
    _link_to_tool_quats,
    _read_base_frame,
    measure_arm_manipulability,
    measure_arm_workspace,
    measure_envelope_base_drift,
)
from .controllers import GraspController, IKMethod, IKSolverType, RobotIKController, load_grasp_config
from .coordinate_utils import CoordinateSystem
from .scripted_motion import (
    Pose,
    PoseMap,
    execute_pose_trajectory_async,
    interpolate_pose_targets,
    make_pose,
    wait_for_controllers_running_async,
)
from .scripted_types import ArmContext, ArmMoveReport, ArmMoveStatus, ArmSideMoveReport

_REQUIRED_ARM_FIELDS = (
    "name",
    "asset_path",
    "root_xform_name",
    "arm_prim_name",
    "end_effector",
    "ik",
)

# Label naming this definition kind in a shared asset-path resolution error.
_ASSET_PATH_LABEL = "Arm"

_IK_SOLVERS = tuple(solver.value for solver in IKSolverType)
_IK_METHODS = tuple(method.value for method in IKMethod)

# Frames a commanded target is held for before the tracking error is read. A
# differential IK step is a fraction of the remaining error, so an error sampled
# the frame a waypoint is issued reports the arm's lag rather than where it can
# hold.
_DEFAULT_SETTLE_STEPS = 60

# Verdicts a move report can carry, in the order that decides an aggregate
# verdict across arms. `tracked` is first because it is the absence of a failure;
# the rest run from the target's fault to the arm's, so a report names the owner
# furthest upstream of the problem. Compare against `tracked` rather than
# enumerating the failures: this set grows as classes become distinguishable.
ARM_MOVE_STATUSES: tuple[ArmMoveStatus, ...] = get_args(ArmMoveStatus)

# Smallest singular value of the end-effector Jacobian below which a posture is
# reported as degenerate. Matches the manipulability floor the position-based
# backend uses to freeze its own step.
_DEFAULT_SINGULAR_VALUE_FLOOR = 1e-3

# How close a joint has to sit to a limit to count as pinned against it, in
# radians for a revolute joint and stage linear units for a prismatic one.
_DEFAULT_JOINT_LIMIT_MARGIN = 1e-3

# Beyond this, a joint range stands in for "unlimited" rather than naming a limit
# an arm can be driven into, so a joint sitting there is not a limited posture.
_UNLIMITED_JOINT_RANGE = 1.0e6

# Residual samples taken while a target is held, used to separate an arm still
# converging from one that has stopped short.
_DEFAULT_RESIDUAL_SAMPLE_COUNT = 5

# How far an arm's base may move from where its envelope was measured before the
# envelope stops describing the arm. An envelope is anchored to a base pose, so
# a repositioned arm has a self-consistent envelope for somewhere it no longer
# is, and a reach verdict taken from it names the wrong owner.
_DEFAULT_ENVELOPE_DRIFT_TOLERANCE = 1.0e-3
_DEFAULT_ENVELOPE_ROTATION_TOLERANCE = 1.0e-3  # Radians.

# Fraction of its initial value a held residual has to fall below to count as
# still decaying rather than plateaued.
_RESIDUAL_DECAY_RATIO = 0.9

# Frames a target has to be held for before the residual's direction means
# anything. Over fewer, an arm still mid-swing can show a rising residual while
# it is in fact converging.
_MIN_TREND_HOLD_STEPS = 20

# Joint configurations sampled to measure an arm's workspace at configure time.
# Enough for the radial bounds the `unreachable` verdict needs; a caller wanting
# the inner box calls `measure_arm_workspace` again with more.
_SETUP_WORKSPACE_SAMPLES = 4096

# Extra definition directories, searched after the built-in one so a later
# directory can shadow a shipped definition. Registration order is preserved, and
# a registered directory is restored in the next session.
_extra_definition_dirs = DefinitionDirectorySearchPath("arms")

# Definitions registered directly, without a file. These win over any directory,
# which is what makes an in-memory iteration loop possible.
_registered_specs: dict[str, dict[str, Any]] = {}


def _get_arms_dir() -> Path:
    try:
        ext_path = app_utils.get_extension_path("isaacsim.replicator.teleop")
        if ext_path:
            candidate = Path(ext_path) / "data" / "arms"
            if candidate.is_dir():
                return candidate
    except Exception:
        pass

    candidate = Path(__file__).resolve().parents[3] / "data" / "arms"
    if candidate.is_dir():
        return candidate
    raise RuntimeError("Built-in arm definitions directory was not found")


def get_arm_search_path() -> tuple[str, ...]:
    """Return the directories searched for arm definitions, in order.

    Returns:
        Built-in definitions directory followed by any registered directories.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_arm_search_path

        >>> get_arm_search_path()  # doctest: +NO_CHECK
    """
    return (str(_get_arms_dir()), *(str(path) for path in _extra_definition_dirs.paths()))


def register_arm_definitions(directory: str | Path, *, persist: bool = True) -> str:
    """Add a directory of arm definition files to the search path.

    Bringing up a new arm does not mean writing into installed package data.
    Registered directories are searched after the built-in one, so a definition
    here shadows a shipped definition of the same name.

    Every ``*.yaml`` or ``*.yml`` file in the directory that does not start with
    an underscore has to be a valid arm definition. Keep arm definitions in a
    directory of their own.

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

        >>> from isaacsim.replicator.teleop import register_arm_definitions

        >>> register_arm_definitions("/data/arms")  # doctest: +NO_CHECK
    """
    return str(_extra_definition_dirs.add(directory, persist=persist))


def unregister_arm_definitions(directory: str | Path | None = None) -> None:
    """Remove registered arm definition directories, and stop recording them.

    Args:
        directory: Directory to drop. Removes every registered directory when
            omitted, which also empties the per-user record, so an unregistered
            directory does not return in the next session.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import unregister_arm_definitions

        >>> unregister_arm_definitions()
    """
    _extra_definition_dirs.discard(directory)


def register_arm_spec(spec: Mapping[str, Any]) -> str:
    """Register one arm definition from memory.

    Use this while iterating on a definition that is not yet worth writing to
    disk. The specification is validated on the way in, so an incomplete draft
    fails here rather than at load time.

    A specification registered this way has no directory of its own, so a
    relative ``asset_path`` has nothing to resolve against. Give it as an
    absolute path or a URI.

    Args:
        spec: Definition mapping using the same schema as the definition files.

    Returns:
        Normalized arm name it was registered under.

    Raises:
        ValueError: If the specification is invalid.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_arm_spec, register_arm_spec

        >>> draft = get_arm_spec("ur3e")  # doctest: +NO_CHECK
        >>> draft["name"] = "ur3e_trial"  # doctest: +NO_CHECK
        >>> register_arm_spec(draft)  # doctest: +NO_CHECK
        'ur3e_trial'
    """
    normalized = _normalize_arm_spec(spec, source="<registered spec>")
    _registered_specs[normalized["name"]] = normalized
    return normalized["name"]


def unregister_arm_spec(name: str | None = None) -> None:
    """Remove arm specifications registered from memory.

    Args:
        name: Arm name to drop. Removes every registered specification when omitted.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import unregister_arm_spec

        >>> unregister_arm_spec()
    """
    if name is None:
        _registered_specs.clear()
        return
    _registered_specs.pop(name.strip().lower(), None)


def _validate_end_effector(end_effector: Any) -> list[str]:
    """Check the ``end_effector`` block of an arm definition."""
    if not isinstance(end_effector, Mapping):
        return ["'end_effector' must be a mapping"]

    issues: list[str] = []
    if not str(end_effector.get("link_name", "")).strip():
        issues.append("'end_effector.link_name' is missing or empty")
    if not is_three_numbers(end_effector.get("rotation_offset_degrees")):
        issues.append("'end_effector.rotation_offset_degrees' must be three numbers")
    chain_joints = end_effector.get("chain_joints")
    if chain_joints is not None:
        if not isinstance(chain_joints, (list, tuple)) or not chain_joints:
            issues.append("'end_effector.chain_joints' must be a non-empty list of joint names")
        elif any(not str(joint).strip() for joint in chain_joints):
            issues.append("'end_effector.chain_joints' contains an empty joint name")
    return issues


def _validate_ik(ik: Any) -> list[str]:
    """Check the ``ik`` block of an arm definition."""
    if not isinstance(ik, Mapping):
        return ["'ik' must be a mapping"]

    issues = removed_timing_settings_issues(ik, "ik")
    solver = str(ik.get("solver", "")).strip()
    if solver not in _IK_SOLVERS:
        issues.append(f"'ik.solver' must be one of {', '.join(_IK_SOLVERS)}")
    method = ik.get("method")
    if method is not None and str(method) not in _IK_METHODS:
        issues.append(f"'ik.method' must be one of {', '.join(_IK_METHODS)}")
    if ik.get("pink_qp_solver") is not None and not str(ik["pink_qp_solver"]).strip():
        issues.append("'ik.pink_qp_solver' is empty")
    for field, _setter in ARM_IK_NUMERIC_SETTINGS:
        issues += validate_optional_number(ik.get(field), f"ik.{field}")
    issues += validate_optional_number(ik.get("settle_steps"), "ik.settle_steps")
    return issues


def _validate_mount(mount: Any) -> list[str]:
    """Check the optional ``mount`` block of an arm definition."""
    if not isinstance(mount, Mapping):
        return ["'mount' must be a mapping"]

    issues: list[str] = []
    if not str(mount.get("link_name", "")).strip():
        issues.append("'mount.link_name' is missing or empty")
    return issues


def _validate_tcp(tcp: Any) -> list[str]:
    """Check the optional ``tcp`` block of an arm definition."""
    if not isinstance(tcp, Mapping):
        return ["'tcp' must be a mapping"]

    issues: list[str] = []
    if not str(tcp.get("parent_link", "")).strip():
        issues.append("'tcp.parent_link' is missing or empty")
    if not str(tcp.get("prim_name", "")).strip():
        issues.append("'tcp.prim_name' is missing or empty")
    if tcp.get("translation") is not None and not is_three_numbers(tcp.get("translation")):
        issues.append("'tcp.translation' must be three numbers")
    return issues


def _validate_home_joint_positions(home: Any) -> list[str]:
    """Check the optional ``home_joint_positions`` mapping of an arm definition."""
    if not isinstance(home, Mapping):
        return ["'home_joint_positions' must be a mapping of joint name to target"]
    issues: list[str] = []
    for joint, value in home.items():
        if not str(joint).strip():
            issues.append("'home_joint_positions' contains an empty joint name")
        issues += validate_optional_number(value, f"home_joint_positions.{joint}")
    return issues


def validate_arm_spec(spec: Mapping[str, Any]) -> list[str]:
    r"""Check an arm definition and return every problem found.

    The loader applies these same checks but raises on the first one. Collecting
    them instead is what lets a bring-up tool report everything wrong with a
    draft definition in a single pass.

    These checks read the definition alone. They do not open the asset, so they
    say nothing about whether the named end-effector link exists or whether the
    articulation has a fixed base. Both are settled by
    :func:`setup_arm_controllers_async`, which validates against the loaded
    articulation.

    An integrated hand is checked as a pair. ``grasp_controller`` closes the hand
    and ``tcp`` says where the point between its jaws is, and an arm carrying one
    without the other is refused here\\: a hand with no tool point cannot be
    commanded to a graspable pose, and a tool point with no hand has nothing to
    close.

    Args:
        spec: Definition mapping to check.

    Returns:
        Problem descriptions. Empty when the definition is valid.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_arm_spec, validate_arm_spec

        >>> validate_arm_spec(get_arm_spec("ur3e"))  # doctest: +NO_CHECK
        []
    """
    if not isinstance(spec, Mapping):
        return ["definition must be a mapping"]

    issues = [f"missing required field '{field}'" for field in _REQUIRED_ARM_FIELDS if field not in spec]
    if "name" in spec and not str(spec["name"]).strip():
        issues.append("'name' is empty")
    if spec.get("articulation_root_name") is not None and not str(spec["articulation_root_name"]).strip():
        issues.append("'articulation_root_name' is empty")
    if "end_effector" in spec:
        issues += _validate_end_effector(spec["end_effector"])
    if "ik" in spec:
        issues += _validate_ik(spec["ik"])
    if spec.get("mount") is not None:
        issues += _validate_mount(spec["mount"])
    if spec.get("home_joint_positions") is not None:
        issues += _validate_home_joint_positions(spec["home_joint_positions"])
    if spec.get("tcp") is not None:
        issues += _validate_tcp(spec["tcp"])
    if spec.get("grasp_controller") is not None:
        issues += validate_grasp_controller(spec["grasp_controller"])
    declared_hand = [field for field in ("grasp_controller", "tcp") if spec.get(field) is not None]
    if len(declared_hand) == 1:
        missing = "tcp" if declared_hand[0] == "grasp_controller" else "grasp_controller"
        issues.append(f"'{declared_hand[0]}' is declared without '{missing}'; an integrated hand declares both")
    return issues


async def validate_arm_spec_async(spec: Mapping[str, Any], *, base_dir: str | Path | None = None) -> list[str]:
    """Check an arm definition and that its asset resolves.

    :func:`validate_arm_spec` checks the fields alone and performs no I/O,
    because the loader runs it on every definition it finds. This adds the one
    check that needs the assets root and a stat, which is what turns a definition
    pointing at a missing asset into a named problem instead of an empty
    reference discovered when the load fails.

    Args:
        spec: Definition mapping to check.
        base_dir: Directory a relative ``asset_path`` is resolved against, as
            described by :func:`resolve_arm_asset_path_async`. Pass the directory
            a draft definition will be written to when checking one that names an
            asset beside it.

    Returns:
        Problem descriptions. Empty when the definition is valid and its asset
        resolves.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import get_arm_spec, validate_arm_spec_async

        >>> spec = get_arm_spec("ur3e")  # doctest: +NO_CHECK
        >>> asyncio.ensure_future(validate_arm_spec_async(spec))  # doctest: +NO_CHECK
        []
    """
    issues = validate_arm_spec(spec)
    if not isinstance(spec, Mapping) or "asset_path" not in spec:
        return issues
    try:
        await resolve_arm_asset_path_async(str(spec["asset_path"]), base_dir=base_dir)
    except (RuntimeError, ValueError) as exc:
        issues.append(str(exc))
    return issues


async def resolve_arm_asset_path_async(
    asset_path: str,
    *,
    assets_root: str | None = None,
    base_dir: str | Path | None = None,
    verify: bool = True,
) -> str:
    """Resolve an arm definition's ``asset_path`` to a location USD can reference.

    Accepts the same four forms as
    :func:`resolve_floating_gripper_asset_path_async`, and resolves them the same
    way: a URI, an absolute path naming a local file, a path relative to the
    directory the definition was read from, and otherwise a fragment appended to
    the Isaac assets root.

    Args:
        asset_path: Value as authored in an arm definition.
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
        >>> from isaacsim.replicator.teleop import resolve_arm_asset_path_async

        >>> asyncio.ensure_future(
        ...     resolve_arm_asset_path_async("/Isaac/Robots/UniversalRobots/ur3e/ur3e.usd")
        ... )  # doctest: +NO_CHECK
    """
    return await resolve_definition_asset_path_async(
        asset_path,
        label=_ASSET_PATH_LABEL,
        assets_root=assets_root,
        base_dir=base_dir,
        verify=verify,
    )


def _normalize_arm_spec(spec: Mapping[str, Any], *, source: str, base_dir: Path | None = None) -> dict[str, Any]:
    """Validate a definition and return it in resolved, typed form.

    Args:
        spec: Definition mapping to normalize.
        source: Origin used in error messages, such as a file path.
        base_dir: Directory to resolve a relative asset path and a relative grasp
            config path against.

    Returns:
        Normalized definition.

    Raises:
        ValueError: If the definition is invalid.
    """
    issues = validate_arm_spec(spec)
    if issues:
        raise ValueError(f"Arm definition '{source}' is invalid: {'; '.join(issues)}")

    end_effector = spec["end_effector"]
    ik = spec["ik"]
    normalized: dict[str, Any] = {
        "name": str(spec["name"]).strip().lower(),
        "asset_path": resolve_definition_relative_asset_path(str(spec["asset_path"]), base_dir)[0],
        "root_xform_name": str(spec["root_xform_name"]),
        "arm_prim_name": str(spec["arm_prim_name"]),
        "end_effector": {
            "link_name": str(end_effector["link_name"]).strip(),
            "rotation_offset_degrees": tuple(float(value) for value in end_effector["rotation_offset_degrees"]),
        },
        "ik": {"solver": str(ik["solver"]).strip()},
    }

    # Optional fields. Every one of them is either derivable from the loaded
    # articulation or only knowable by running the arm, so an absent key stays
    # absent instead of defaulting and a caller can tell an undeclared value from
    # a declared one.
    if spec.get("articulation_root_name") is not None:
        normalized["articulation_root_name"] = str(spec["articulation_root_name"]).strip("/")
    if end_effector.get("chain_joints") is not None:
        normalized["end_effector"]["chain_joints"] = tuple(str(joint).strip() for joint in end_effector["chain_joints"])
    if ik.get("method") is not None:
        normalized["ik"]["method"] = str(ik["method"]).strip()
    if ik.get("pink_qp_solver") is not None:
        normalized["ik"]["pink_qp_solver"] = str(ik["pink_qp_solver"]).strip()
    for field, _setter in ARM_IK_NUMERIC_SETTINGS:
        value = optional_number(ik, field)
        if value is not None:
            normalized["ik"][field] = value
    settle_steps = optional_number(ik, "settle_steps")
    if settle_steps is not None:
        normalized["ik"]["settle_steps"] = int(settle_steps)
    if spec.get("mount") is not None:
        mount = spec["mount"]
        normalized["mount"] = {"link_name": str(mount["link_name"]).strip()}
    if spec.get("home_joint_positions") is not None:
        normalized["home_joint_positions"] = {
            str(joint): float(value) for joint, value in spec["home_joint_positions"].items()
        }
    if spec.get("tcp") is not None:
        tcp = spec["tcp"]
        normalized["tcp"] = {
            "parent_link": str(tcp["parent_link"]).strip(),
            "prim_name": str(tcp["prim_name"]).strip(),
        }
        # Absent when the asset already authors the frame, which is the case a
        # vendor hand usually is. Declared only for an asset that authors none,
        # and then the frame is created at that offset.
        if tcp.get("translation") is not None:
            normalized["tcp"]["translation"] = tuple(float(value) for value in tcp["translation"])
    if spec.get("grasp_controller") is not None:
        normalized["grasp_controller"] = normalize_grasp_controller(spec["grasp_controller"], base_dir)
    if spec.get("provenance") is not None:
        normalized["provenance"] = copy.deepcopy(dict(spec["provenance"]))
    return normalized


def _load_arm_definitions() -> dict[str, dict[str, Any]]:
    import yaml

    definitions: dict[str, dict[str, Any]] = {}
    sources: dict[str, str] = {}
    for directory in get_arm_search_path():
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
                raise RuntimeError(f"Could not read arm definition '{path}': {exc}") from exc
            if not isinstance(data, dict):
                raise RuntimeError(f"Arm definition '{path}' must contain a YAML mapping")
            try:
                normalized = _normalize_arm_spec(data, source=str(path), base_dir=directory_path)
            except ValueError as exc:
                raise RuntimeError(str(exc)) from exc
            # A later directory shadowing an earlier one is the documented way to
            # override a shipped definition, so only a collision inside a single
            # directory is an authoring mistake.
            name = normalized["name"]
            if sources.get(name) == directory:
                raise RuntimeError(f"Duplicate arm definition '{name}' in '{directory}'")
            definitions[name] = normalized
            sources[name] = directory

    definitions.update(copy.deepcopy(_registered_specs))
    if not definitions:
        raise RuntimeError("No arm definitions were found")
    return definitions


def get_supported_arms() -> tuple[str, ...]:
    """Return names of all config-defined arms.

    Returns:
        Arm names in alphabetical order.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_supported_arms

        >>> get_supported_arms()  # doctest: +NO_CHECK
        ('ur3e',)
    """
    return tuple(sorted(_load_arm_definitions()))


def get_arm_spec(name: str | Mapping[str, Any]) -> dict[str, Any]:
    """Return one config-defined arm specification.

    Args:
        name: Stable arm name.

    Returns:
        Independent copy of the matching YAML definition.

    Raises:
        ValueError: If no definition carries that name.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_arm_spec

        >>> get_arm_spec("ur3e")["end_effector"]["link_name"]  # doctest: +NO_CHECK
        'wrist_3_link'
    """
    if isinstance(name, Mapping):
        return _normalize_arm_spec(name, source="<draft>")
    definitions = _load_arm_definitions()
    normalized = name.strip().lower()
    if normalized not in definitions:
        supported = ", ".join(sorted(definitions))
        raise ValueError(f"Unsupported arm '{name}'. Supported arms: {supported}")
    return copy.deepcopy(definitions[normalized])


def _resolve_arm_spec(arm: str | Mapping[str, Any]) -> dict[str, Any]:
    """Return a normalized arm definition from a name or from a definition mapping.

    A mapping is what lets a caller configure an arm it has adjusted without
    registering the adjustment, for example to select a different end effector.

    Args:
        arm: Arm name, or a definition mapping.

    Returns:
        Normalized arm definition.

    Raises:
        ValueError: If the name is undefined or the mapping is invalid.
    """
    if isinstance(arm, str):
        return get_arm_spec(arm)
    return _normalize_arm_spec(arm, source="<specification>")


def get_arm_paths(teleop_root: str, side: str, arm: str | Mapping[str, Any]) -> dict[str, str]:
    """Resolve instance prim paths from a config-defined arm specification.

    Args:
        teleop_root: Prim path the arm hierarchy is built under.
        side: Controller side, ``left`` or ``right``.
        arm: Arm name, or a definition mapping being iterated on.

    Returns:
        Prim paths keyed by ``root_xform`` and ``arm``, plus ``articulation_root``
        when the definition names one. A definition that does not name one leaves
        the key absent, and the articulation root is discovered under ``arm``.
        An arm carrying its own hand gets a ``tcp`` path from
        :func:`load_arms_async`, which can only be resolved against the loaded
        asset because a link's depth in the hierarchy is the asset's business.

    Raises:
        ValueError: If `side` is neither ``left`` nor ``right``.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import get_arm_paths

        >>> get_arm_paths("/World/Teleop", "right", "ur3e")  # doctest: +NO_CHECK
    """
    normalized_side = side.strip().lower()
    if normalized_side not in ("left", "right"):
        raise ValueError(f"Unsupported controller side '{side}'")
    spec = get_arm_spec(arm) if isinstance(arm, str) else dict(arm)
    root_xform = f"{teleop_root}/arm_origin_xform/{normalized_side}_{spec['root_xform_name']}"
    arm_path = f"{root_xform}/{spec['arm_prim_name']}"
    paths = {"root_xform": root_xform, "arm": arm_path}
    articulation_root_name = spec.get("articulation_root_name")
    if articulation_root_name:
        paths["articulation_root"] = f"{arm_path}/{articulation_root_name}"
    return paths


async def load_arms_async(
    assignments: Mapping[str, str | Mapping[str, Any]],
    base_poses: PoseMap,
    *,
    teleop_root: str = "/World/Teleop",
) -> dict[str, dict[str, str]]:
    """Load config-defined arms and place each one at its base pose.

    Each arm is referenced under a wrapper Xform carrying the base pose, so the
    asset's own transforms are left untouched. A fixed-base articulation is
    anchored where that wrapper puts it.

    Args:
        assignments: Arm name per side.
        base_poses: World pose of the arm base per side.
        teleop_root: Prim path the arm hierarchy is built under.

    Returns:
        Prim paths per side, as returned by :func:`get_arm_paths`, plus ``tcp``
        for an arm carrying its own hand, whose tool-point frame is resolved
        under the hand link here.

    Raises:
        ValueError: If the assignment and base-pose sides differ, or no arm is assigned.
        RuntimeError: If the assets root cannot be resolved, an asset does not
            finish loading, or a definition names a prim the loaded asset does not
            have.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import load_arms_async

        >>> asyncio.ensure_future(
        ...     load_arms_async({"right": "ur3e"}, {"right": ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))})
        ... )  # doctest: +NO_CHECK
    """
    from isaacsim.core.experimental.prims import XformPrim

    if set(assignments) != set(base_poses):
        raise ValueError("Assignment and base-pose sides must match")
    if not assignments:
        raise ValueError("At least one arm assignment is required")

    specs = {side: get_arm_spec(name) for side, name in assignments.items()}
    asset_uris = {side: await resolve_arm_asset_path_async(spec["asset_path"]) for side, spec in specs.items()}

    stage_utils.define_prim(teleop_root, "Xform")
    origins_path = f"{teleop_root}/arm_origin_xform"
    stage_utils.define_prim(origins_path, "Xform")
    XformPrim(origins_path, reset_xform_op_properties=True).set_world_poses(
        positions=np.zeros((1, 3), dtype=np.float64)
    )

    resolved: dict[str, dict[str, str]] = {}
    for side, spec in specs.items():
        paths = get_arm_paths(teleop_root, side, spec)
        position, orientation = make_pose(*base_poses[side])
        stage_utils.define_prim(paths["root_xform"], "Xform")
        XformPrim(paths["root_xform"], reset_xform_op_properties=True).set_world_poses(
            positions=np.asarray([position], dtype=np.float64),
            orientations=np.asarray([orientation], dtype=np.float64),
        )
        stage_utils.add_reference_to_stage(asset_uris[side], paths["arm"])
        resolved[side] = paths

    for _ in range(600):
        await app_utils.update_app_async(steps=1)
        if not stage_utils.is_stage_loading():
            break
    if stage_utils.is_stage_loading():
        raise RuntimeError("Timed out while loading arm assets")

    for side, paths in resolved.items():
        _check_loaded_arm(specs[side]["name"], paths)
        if specs[side].get("tcp") is not None:
            paths["tcp"] = _resolve_arm_tcp(specs[side]["name"], paths["arm"], specs[side]["tcp"])
    return resolved


def _find_arm_link_prim(arm_path: str, link_name: str, *, arm_name: str, label: str) -> Usd.Prim:
    """Find a link prim by name anywhere under a loaded arm prim.

    A definition names links, never prim paths, because how deep a vendor nests
    a link is the asset's business and changes between asset revisions.

    Args:
        arm_path: Prim path the arm asset was referenced onto.
        link_name: Link name as declared.
        arm_name: Arm name, used in error messages.
        label: Dotted field name that declared the link, used in error messages.

    Returns:
        The matching prim.

    Raises:
        RuntimeError: If no prim under the arm carries that name.
    """
    stage = stage_utils.get_current_stage()
    root = stage.GetPrimAtPath(arm_path)
    for prim in Usd.PrimRange(root):
        if prim.GetName() == link_name:
            return prim
    raise RuntimeError(f"Arm '{arm_name}' declares {label} '{link_name}', which no prim under {arm_path} carries")


def _resolve_arm_tcp(arm_name: str, arm_path: str, tcp: Mapping[str, Any]) -> str:
    """Resolve an integrated hand's tool-point frame and return its prim path.

    The frame is a child of the hand link, so physics carries it with the hand
    and a task can be written against the point between the jaws rather than
    against the link origin behind them. A vendor hand usually authors the frame
    already, in which case the definition names it and the authored transform is
    the measurement. A definition declaring a ``translation`` creates the frame
    instead, for an asset that authors none.

    Args:
        arm_name: Arm name, used in error messages.
        arm_path: Prim path the arm asset was referenced onto.
        tcp: Normalized ``tcp`` block.

    Returns:
        Prim path of the tool-point frame.

    Raises:
        RuntimeError: If the declared parent link is not in the loaded asset, or
            the named frame is neither authored by the asset nor given a
            ``translation`` to create it at.
    """
    parent = _find_arm_link_prim(arm_path, tcp["parent_link"], arm_name=arm_name, label="tcp.parent_link")
    path = f"{parent.GetPath()}/{tcp['prim_name']}"
    if "translation" in tcp:
        _create_tcp_xform(path, tcp["translation"])
    elif not prim_utils.is_prim_valid(path):
        raise RuntimeError(
            f"Arm '{arm_name}' names the tool-point frame '{tcp['prim_name']}' on '{tcp['parent_link']}', which the "
            f"loaded asset does not author at {path}. Declare 'tcp.translation' to have it created."
        )
    return path


def _check_loaded_arm(arm_name: str, paths: Mapping[str, str]) -> None:
    """Confirm a referenced arm carries the prims its definition names.

    Args:
        arm_name: Arm name, used in error messages.
        paths: Prim paths for one arm, as returned by :func:`get_arm_paths`.

    Raises:
        RuntimeError: If the arm prim is missing, or a declared articulation root
            is absent or does not carry ``UsdPhysics.ArticulationRootAPI``.
    """
    if not prim_utils.is_prim_valid(paths["arm"]):
        raise RuntimeError(f"Arm '{arm_name}' has no prim at {paths['arm']}; check arm_prim_name and asset_path")
    declared_root = paths.get("articulation_root")
    if declared_root is None:
        return
    if not prim_utils.is_prim_valid(declared_root):
        raise RuntimeError(
            f"Arm '{arm_name}' declares articulation_root_name but no prim exists at {declared_root}. "
            "Drop the field to have the articulation root discovered under the arm prim."
        )
    prim = stage_utils.get_current_stage().GetPrimAtPath(declared_root)
    if not prim_utils.has_api(prim, UsdPhysics.ArticulationRootAPI):
        raise RuntimeError(
            f"Arm '{arm_name}': {declared_root} does not carry UsdPhysics.ArticulationRootAPI, "
            "so it is not the articulation root."
        )


def _apply_home_joint_positions(articulation_path: str, home: Mapping[str, float]) -> dict[str, float]:
    """Drive an articulation to a declared starting posture.

    Args:
        articulation_path: Prim path of the articulation root.
        home: Target per joint name, in radians for a revolute joint and stage
            linear units for a prismatic one.

    Returns:
        The applied targets keyed by joint name.

    Raises:
        RuntimeError: If a named joint is not an articulation DOF, or the physics
            tensor entity is not available to write through.
    """
    robot = Articulation(articulation_path)
    dof_names = list(robot.dof_names or [])
    missing = [joint for joint in home if joint not in dof_names]
    if missing:
        raise RuntimeError(
            f"home_joint_positions names {missing}, which are not articulation DOFs of "
            f"'{articulation_path}'. Articulation DOFs: {dof_names}."
        )
    if not robot.is_physics_tensor_entity_valid():
        raise RuntimeError(
            f"Cannot apply home_joint_positions to '{articulation_path}' while the physics tensor entity "
            "is invalid. Start the timeline before configuring the arm."
        )
    indices = [dof_names.index(joint) for joint in home]
    positions = np.asarray([[float(home[dof_names[index]]) for index in indices]], dtype=np.float32)
    robot.set_dof_positions(positions, dof_indices=indices)
    robot.set_dof_position_targets(positions, dof_indices=indices)
    return {dof_names[index]: float(home[dof_names[index]]) for index in indices}


def _apply_ik_settings(controller: RobotIKController, side: str, spec: Mapping[str, Any]) -> None:
    """Apply one arm definition's solver selection and declared solver settings.

    Args:
        controller: Controller being configured.
        side: Controller side.
        spec: Normalized arm definition.

    Raises:
        RuntimeError: If the declared solver backend or QP backend is unavailable.
    """
    ik = spec["ik"]
    solver_type = IKSolverType(ik["solver"])
    switched, message = controller.set_solver_type(side, solver_type)
    if not switched:
        raise RuntimeError(f"Could not select the {ik['solver']} solver for the {side} arm: {message}")
    if "method" in ik:
        controller.set_ik_method(side, IKMethod(ik["method"]))
    if "pink_qp_solver" in ik:
        accepted, message = controller.set_pink_qp_solver(side, ik["pink_qp_solver"])
        if not accepted:
            raise RuntimeError(f"Could not select PINK QP solver for the {side} arm: {message}")
    for field, setter in ARM_IK_NUMERIC_SETTINGS:
        if field in ik:
            getattr(controller, setter)(side, ik[field])


async def setup_arm_controllers_async(
    assignments: Mapping[str, str | Mapping[str, Any]],
    paths: Mapping[str, Mapping[str, str]],
    *,
    home: bool = True,
    measure_workspace: bool = True,
    workspace_samples: int = _SETUP_WORKSPACE_SAMPLES,
) -> ArmContext:
    r"""Configure arm IK and return a dictionary context for scripted helpers.

    Starts the timeline, applies each arm's declared starting posture, then
    validates and configures its IK solver. Validation happens with physics
    running because the Jacobian-based solvers' fixed-base requirement is only
    observable then. PINK can also drive a floating-base articulation.

    An arm whose definition declares its own hand also gets a grasp controller,
    configured on the same articulation and commanded with
    :func:`set_arm_grasp_async`. Neither controller writes the other's DOFs\\: IK
    resolves the arm's joints by name from the root-to-end-effector chain, and
    the grasp controller resolves its own by name, which is what makes the
    partition safe on an articulation where a positional prefix is not.

    Each arm's workspace envelope is then measured, so a move to a target outside
    it can be reported as ``unreachable`` without the caller having to ask for a
    measurement first. It costs no simulation steps. A measurement that cannot be
    made is recorded rather than raised, because an arm that cannot be measured
    still drives - it only loses that one verdict.

    A setup that fails releases the controllers it configured before raising.
    The timeline and the loaded prims are left as they are.

    Args:
        assignments: Arm name, or a definition mapping being iterated on, per side.
        paths: Prim paths per side, as returned by :func:`load_arms_async`.
        home: Apply each definition's ``home_joint_positions`` before validating.
        measure_workspace: Measure each arm's workspace envelope.
        workspace_samples: Joint configurations sampled per arm. Enough by
            default for the radial bounds a verdict needs; measure again through
            :func:`~isaacsim.replicator.teleop.measure_arm_workspace` for an
            inner box worth placing objects in.

    Returns:
        Dictionary described by :class:`ArmContext`, accepted by :func:`move_arms_to_targets_async` and
        :func:`stop_arm_controllers`. ``workspace`` holds the measured envelope
        per side and ``workspace_issues`` holds the reason for any side that
        could not be measured. For an arm carrying its own hand, ``grasp_sides``
        names the sides a hand was configured on, ``grasp_dof_names`` and
        ``grasp_dof_indices`` hold the DOFs it drives, and ``tool_to_tcp`` holds
        the measured tool-frame offset from the end-effector link to the tool
        point.

    Raises:
        ValueError: If the assignment and path sides differ.
        RuntimeError: If an arm fails validation, its resolved kinematic chain
            contradicts the definition's ``end_effector.chain_joints``, its
            solver does not start, or a declared grasp configuration cannot be
            loaded or names no joint the articulation exposes.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import setup_arm_controllers_async

        >>> asyncio.ensure_future(
        ...     setup_arm_controllers_async({"right": "ur3e"}, arm_paths)
        ... )  # doctest: +NO_CHECK
    """
    if set(assignments) != set(paths):
        raise ValueError("Assignment and path sides must match")

    active_sides = tuple(assignments)
    specs = {side: _resolve_arm_spec(arm) for side, arm in assignments.items()}
    # `TeleopManager` pre-converts VR poses and sets RAW; a scripted caller hands
    # over Isaac Sim world poses directly, so RAW is what keeps them unrotated.
    controller = RobotIKController(CoordinateSystem.RAW)
    context: ArmContext = {
        "assignments": {side: spec["name"] for side, spec in specs.items()},
        "paths": {side: dict(value) for side, value in paths.items()},
        "active_sides": active_sides,
        "controller": controller,
        "specs": {},
        "validation": {},
        "robots": {},
        "ee_links": {},
        "ee_link_indices": {},
        "ee_rotation_offsets": {},
        "settle_steps": {},
        "home_joint_positions": {},
        "workspace": {},
        "workspace_issues": {},
        "tool_to_tcp": {},
    }

    try:
        await _configure_arm_controllers_async(
            context,
            specs,
            paths,
            home=home,
            measure_workspace=measure_workspace,
            workspace_samples=workspace_samples,
        )
    except BaseException:
        # A half-configured controller still holds solver state, so release it
        # before the caller loses the only reference to it.
        try:
            stop_arm_controllers(context)
        except Exception as exc:  # noqa: BLE001
            carb.log_warn(f"Releasing arm controllers after a failed setup raised: {exc}")
        raise
    return context


async def _configure_arm_controllers_async(
    context: ArmContext,
    specs: Mapping[str, Mapping[str, Any]],
    paths: Mapping[str, Mapping[str, str]],
    *,
    home: bool,
    measure_workspace: bool,
    workspace_samples: int,
) -> None:
    """Configure, start, and measure the arms of a context being built.

    Args:
        context: Context being built by :func:`setup_arm_controllers_async`,
            filled in place.
        specs: Normalized arm definition per side.
        paths: Prim paths per side, as returned by :func:`load_arms_async`.
        home: Apply each definition's ``home_joint_positions`` before validating.
        measure_workspace: Measure each arm's workspace envelope.
        workspace_samples: Joint configurations sampled per arm.

    Raises:
        RuntimeError: If an arm fails validation, its resolved kinematic chain
            contradicts its definition, its solver does not start, or its grasp
            controller cannot be configured.
    """
    active_sides = context["active_sides"]
    controller = context["controller"]

    # Measured before the timeline starts, while the authored transforms are
    # still the truth. The hand is rigidly part of the arm, so one reading holds
    # for the session.
    for side in active_sides:
        if specs[side].get("tcp") is not None and "tcp" in paths[side]:
            context["tool_to_tcp"][side] = _measure_arm_tool_to_tcp(
                context["assignments"][side], paths[side], specs[side]
            )

    for side in active_sides:
        spec = specs[side]
        context["specs"][side] = spec
        controller.set_articulation_path(side, paths[side].get("articulation_root") or paths[side]["arm"])
        controller.set_ee_link_name(side, spec["end_effector"]["link_name"])
        controller.set_ee_rotation_offsets(side, *spec["end_effector"]["rotation_offset_degrees"])
        _apply_ik_settings(controller, side, spec)
        context["ee_rotation_offsets"][side] = spec["end_effector"]["rotation_offset_degrees"]
        context["settle_steps"][side] = spec["ik"].get("settle_steps")

    app_utils.play()
    await app_utils.update_app_async(steps=10)

    for side in active_sides:
        spec = context["specs"][side]
        if home and "home_joint_positions" in spec:
            context["home_joint_positions"][side] = _apply_home_joint_positions(
                _resolve_articulation_path(controller, side, paths[side]), spec["home_joint_positions"]
            )
            await app_utils.update_app_async(steps=10)

        arm_name = context["assignments"][side]
        result = controller.validate(side)
        context["validation"][side] = result
        if not result.valid:
            raise RuntimeError(f"Could not validate the {side} arm '{arm_name}': {result.message}")
        _check_declared_chain(controller, side, arm_name, spec)
        if not controller.configure(side):
            raise RuntimeError(f"Could not configure IK for the {side} arm '{arm_name}'")
        if not controller.enable(side):
            raise RuntimeError(f"Could not enable IK for the {side} arm '{arm_name}'")
        robot = Articulation(result.articulation_path)
        ee_link_index = int(robot.get_link_indices(spec["end_effector"]["link_name"]).numpy().item())
        context["robots"][side] = robot
        context["ee_link_indices"][side] = ee_link_index
        # The end-effector pose is read back through `RigidPrim`, which reports the
        # simulated body. `XformPrim` reads authored USD, which physics never
        # writes back, so it would report the spawn pose forever.
        context["ee_links"][side] = RigidPrim(str(robot.link_paths[0][ee_link_index]), reset_xform_op_properties=False)

    if not await wait_for_controllers_running_async(
        dict.fromkeys(active_sides, controller),
        lambda: app_utils.update_app_async(steps=1),
        max_steps=30,
    ):
        raise RuntimeError("Arm IK controllers did not start")

    await _setup_arm_grasp_controllers_async(context)

    if measure_workspace:
        for side in active_sides:
            try:
                context["workspace"][side] = measure_arm_workspace(
                    {**context, "active_sides": (side,)}, samples=workspace_samples
                )[side]
            except (RuntimeError, ValueError) as exc:
                context["workspace_issues"][side] = str(exc)


async def _setup_arm_grasp_controllers_async(context: ArmContext) -> None:
    """Configure a grasp controller for every arm carrying its own hand.

    One controller serves both sides, as it does for a floating gripper, and a
    side whose definition declares no hand is simply not configured on it. The
    controller resolves its joints by name against the arm's own articulation,
    which is what keeps it off the DOFs IK drives even on an asset whose finger
    joints are interleaved with the arm's.

    Args:
        context: Context being built, extended in place with ``grasp``,
            ``grasp_sides``, ``grasp_dof_names``, and ``grasp_dof_indices``.

    Raises:
        RuntimeError: If a declared grasp configuration cannot be loaded, cannot
            be configured on the arm, or names no joint the articulation exposes.
    """
    context["grasp"] = GraspController()
    context["grasp_dof_names"] = {}
    context["grasp_dof_indices"] = {}

    grasp_sides: list[str] = []
    for side in context["active_sides"]:
        spec = context["specs"][side]
        if spec.get("grasp_controller") is None:
            continue
        arm_name = context["assignments"][side]
        config, errors = load_grasp_config(spec["grasp_controller"]["config_path"])
        if config is None or errors:
            raise RuntimeError(f"Could not load the {side} grasp config for '{arm_name}': {errors}")
        # Scoped to the arm prim rather than to the articulation root, because
        # the hand's joints are inside the arm's asset while an articulation root
        # can be authored on a joint with nothing beneath it.
        grasp_root = context["paths"][side]["arm"]
        if not context["grasp"].configure(grasp_root, side, config):
            raise RuntimeError(f"Could not configure the {side} grasp controller for '{arm_name}' at {grasp_root}")
        names, indices = _resolve_arm_grasp_dofs(context, side)
        if not names:
            raise RuntimeError(
                f"The grasp joint map for '{arm_name}' names {[mapping.name for mapping in config.joints]}, none of "
                f"which is a DOF of its articulation. Articulation DOFs: {list(context['robots'][side].dof_names or [])}."
            )
        context["grasp"].set_side_tracking_enabled(side, True)
        context["grasp"].set_input(side, 0.0)
        context["grasp_dof_names"][side] = names
        context["grasp_dof_indices"][side] = indices
        grasp_sides.append(side)
    context["grasp_sides"] = tuple(grasp_sides)
    if grasp_sides:
        await app_utils.update_app_async(steps=5)


def _resolve_arm_grasp_dofs(context: ArmContext, side: str) -> tuple[list[str], list[int]]:
    """Resolve the articulation DOFs one grasp configuration drives.

    Args:
        context: Context being built.
        side: Controller side.

    Returns:
        Native joint names and their validated grasp DOF indices, in ascending
        index order. These describe the grasp controller's own articulation.
    """
    resolved = sorted(context["grasp"].get_side_joint_bindings(side).values(), key=lambda binding: binding[1])
    return [name for name, _index in resolved], [index for _name, index in resolved]


def _resolve_articulation_path(controller: RobotIKController, side: str, paths: Mapping[str, str]) -> str:
    """Return the articulation root path the controller bound for one side.

    Args:
        controller: Controller holding the configured arm path.
        side: Controller side.
        paths: Prim paths for one arm.

    Returns:
        Articulation root prim path.

    Raises:
        RuntimeError: If no articulation root resolves under the arm prim.
    """
    declared = paths.get("articulation_root")
    if declared:
        return declared
    result = controller.validate(side)
    if not result.articulation_path:
        raise RuntimeError(f"No articulation root resolved for the {side} arm: {result.message}")
    return result.articulation_path


def _check_declared_chain(controller: RobotIKController, side: str, arm_name: str, spec: Mapping[str, Any]) -> None:
    """Compare a definition's declared chain joints against the resolved chain.

    Args:
        controller: Controller holding the validated arm.
        side: Controller side.
        arm_name: Arm name, used in error messages.
        spec: Normalized arm definition.

    Raises:
        RuntimeError: If the declared joints differ from the resolved chain.
    """
    declared = spec["end_effector"].get("chain_joints")
    if declared is None:
        return
    resolved = controller.compute_arm_dof_names(side)
    if list(declared) != list(resolved or []):
        raise RuntimeError(
            f"Arm '{arm_name}' declares end_effector.chain_joints {list(declared)}, but the kinematic "
            f"chain from the articulation root to '{spec['end_effector']['link_name']}' resolves to "
            f"{list(resolved or [])}. Correct the declaration or the end-effector link."
        )


def _read_authored_world_pose(prim_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read a prim's composed world position and ``wxyz`` orientation."""
    positions, orientations = XformPrim(prim_path).get_world_poses()
    return (
        np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0],
        np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0],
    )


def _measure_arm_tool_to_tcp(arm_name: str, paths: Mapping[str, str], spec: Mapping[str, Any]) -> np.ndarray:
    """Measure the tool-frame vector from the end-effector link to an integrated hand's tool point.

    Measured in world space rather than read from ``tcp.translation``, which is
    authored in the parent link's own units and would be a thousand times too
    long on a millimetre asset. The hand is rigidly part of the arm, so one
    pre-play reading holds for the session.

    Args:
        arm_name: Arm name, used in error messages.
        paths: Prim paths for one arm, including ``tcp``.
        spec: Normalized arm definition.

    Returns:
        Vector from the end-effector link origin to the tool point, expressed in
        the shared teleop tool convention.

    Raises:
        RuntimeError: If the end-effector link is not in the loaded asset.
    """
    ee_prim = _find_arm_link_prim(
        paths["arm"], spec["end_effector"]["link_name"], arm_name=arm_name, label="end_effector.link_name"
    )
    ee_position, ee_orientation = _read_authored_world_pose(str(ee_prim.GetPath()))
    tcp_position, _ = _read_authored_world_pose(paths["tcp"])
    tool_orientation = _link_to_tool_quats(ee_orientation, spec["end_effector"]["rotation_offset_degrees"])[0]
    tool_rotation = transform_utils.quaternion_to_rotation_matrix(
        tool_orientation, dtype=wp.float64, device="cpu"
    ).numpy()
    return tool_rotation.T @ (tcp_position - ee_position)


def _read_end_effector_poses(context: Mapping[str, Any]) -> dict[str, Pose]:
    """Read every configured arm's end-effector pose in the teleop tool convention.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.

    Returns:
        Pose per side.
    """
    measured: dict[str, Pose] = {}
    for side, ee_link in context["ee_links"].items():
        positions, orientations = ee_link.get_world_poses()
        position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
        orientation = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0]
        measured[side] = make_pose(position, _link_to_tool_quats(orientation, context["ee_rotation_offsets"][side])[0])
    return measured


def _send_targets(context: Mapping[str, Any], targets: PoseMap) -> None:
    """Push one target pose per side into the IK controller.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        targets: Target pose per side, in the teleop tool convention.
    """
    per_side: dict[str, tuple[Any, Any]] = {"left": (None, None), "right": (None, None)}
    for side, target in targets.items():
        position, (w, x, y, z) = make_pose(*target)
        per_side[side] = (position, (x, y, z, w))
    context["controller"].update_targets(*per_side["left"], *per_side["right"])


def _pose_deltas(targets: PoseMap, measured: PoseMap) -> dict[str, tuple[float, float]]:
    """Return the position and orientation error per side.

    Args:
        targets: Commanded poses.
        measured: Measured poses in the same convention.

    Returns:
        ``(position error in metres, orientation error in radians)`` per side.
    """
    deltas: dict[str, tuple[float, float]] = {}
    for side, (target_position, target_orientation) in targets.items():
        measured_position, measured_orientation = make_pose(*measured[side])
        position_error = float(
            np.linalg.norm(np.asarray(measured_position) - np.asarray(target_position, dtype=np.float64))
        )
        dot = abs(float(np.dot(np.asarray(measured_orientation), np.asarray(target_orientation, dtype=np.float64))))
        deltas[side] = (position_error, 2.0 * math.acos(float(np.clip(dot, -1.0, 1.0))))
    return deltas


def _read_joints_at_limit(context: Mapping[str, Any], side: str, margin: float) -> list[dict[str, Any]]:
    """List the controlled joints sitting against a limit.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        side: Controller side to read.
        margin: How close to a limit counts as against it.

    Returns:
        One entry per pinned joint, naming it with its position and its limits.
        Empty when nothing is pinned or the limits cannot be read.
    """
    robot = context["robots"][side]
    indices = context["controller"].get_arm_dof_indices(side)
    if not indices or not robot.is_physics_tensor_entity_valid():
        return []
    try:
        lower_limits, upper_limits = (array.numpy().reshape(-1) for array in robot.get_dof_limits())
        positions = robot.get_dof_positions().numpy().reshape(-1)
    except (AssertionError, RuntimeError):
        return []

    dof_names = list(robot.dof_names or [])
    pinned: list[dict[str, Any]] = []
    for index in indices:
        lower, upper = (float(lower_limits[index]), float(upper_limits[index]))
        if upper - lower <= 2.0 * margin or upper - lower >= _UNLIMITED_JOINT_RANGE:
            continue
        position = float(positions[index])
        if position <= lower + margin or position >= upper - margin:
            pinned.append(
                {
                    "joint": dof_names[index] if index < len(dof_names) else str(index),
                    "position": position,
                    "lower": lower,
                    "upper": upper,
                }
            )
    return pinned


def _test_target_against_envelope(
    context: Mapping[str, Any],
    side: str,
    envelope: Mapping[str, Any] | None,
    target_position: Sequence[float],
    drift_tolerance: float,
) -> dict[str, Any] | None:
    """Test a target against an envelope, unless the arm has moved away from it.

    An envelope is anchored to the base pose it was measured at, so a
    repositioned arm still has one and it still answers - about the place the arm
    used to be. Left alone it produces the exact conflation the taxonomy exists
    to prevent, in both directions: a target the arm can no longer reach reads
    as a posture failure, and a target it now can reads as out of reach.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        side: Controller side to test.
        envelope: Envelope the target is tested against, or None.
        target_position: Commanded world position of the end-effector link.
        drift_tolerance: How far the base may have moved and still be described
            by the envelope.

    Returns:
        The classification, or None when no verdict can be supported.
    """
    if envelope is None:
        return None
    try:
        base_position, base_rotation = _read_base_frame(context["robots"][side])
    except (AssertionError, IndexError, RuntimeError):
        return {"inside": None, "reason": "the current base pose is unavailable"}
    drift = measure_envelope_base_drift(envelope, base_position)
    relative_rotation = np.asarray(envelope["base_rotation"]).T @ base_rotation
    rotation_drift = math.acos(float(np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0)))
    evidence = {
        "base_drift": drift,
        "base_drift_tolerance": float(drift_tolerance),
        "base_rotation_drift": rotation_drift,
    }
    if drift > drift_tolerance or rotation_drift > _DEFAULT_ENVELOPE_ROTATION_TOLERANCE:
        return {
            "inside": None,
            "reason": (
                f"the arm base has moved {drift:.4f} m and rotated {rotation_drift:.4f} rad since measurement; it describes a "
                "pose the arm has left; re-measure with measure_arm_workspace"
            ),
            **evidence,
        }
    return {**_classify_position(envelope, target_position), **evidence}


def _read_self_collisions_enabled(context: Mapping[str, Any], side: str) -> bool | None:
    """Read whether an articulation simulates collisions between its own links.

    A ``limited`` verdict covers a joint limit and would cover a self-collision,
    but a self-collision is only observable through contact reporting, which this
    layer does not subscribe to. Reporting the flag is what lets a caller tell the
    two apart, because an articulation with self-collisions disabled cannot
    self-collide and a joint limit is then the only posture failure available.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        side: Controller side to read.

    Returns:
        Whether self-collisions are enabled, or None when the articulation root
        does not carry the attribute.
    """
    prim = stage_utils.get_current_stage().GetPrimAtPath(context["validation"][side].articulation_path)
    if not prim:
        return None
    attribute = prim.GetAttribute("physxArticulation:enabledSelfCollisions")
    if not attribute or not attribute.HasAuthoredValue():
        return None
    value = attribute.Get()
    return None if value is None else bool(value)


def _residual_trend(trace: Sequence[float], hold_steps: int) -> str:
    """Read a held residual's trace as still converging or stopped short.

    Holding a target and watching the residual is what separates the two reasons
    an arm can miss it. A residual still falling means the arm is behind its
    target and needs longer to settle; a residual that has flattened means it is
    somewhere it will stay, so the frame, the reach, or the posture is wrong.

    The reading needs enough frames to be one. Over a handful the residual of an
    arm mid-swing can rise as easily as fall, so a hold shorter than
    :data:`_MIN_TREND_HOLD_STEPS` reports no trend rather than a misleading one.

    Args:
        trace: Position errors sampled while the final target was held, oldest
            first.
        hold_steps: Frames the target was held for.

    Returns:
        ``decaying``, ``plateaued``, or ``unknown`` when the hold was too short
        to read.
    """
    if len(trace) < 2 or hold_steps < _MIN_TREND_HOLD_STEPS:
        return "unknown"
    first = float(trace[0])
    last = float(trace[-1])
    if first <= 0.0:
        return "plateaued"
    return "decaying" if last < first * _RESIDUAL_DECAY_RATIO else "plateaued"


def _classify_arm_move(
    *,
    tracked: bool,
    envelope_check: Mapping[str, Any] | None,
    min_singular_value: float,
    singular_value_floor: float,
    joints_at_limit: Sequence[Mapping[str, Any]],
) -> ArmMoveStatus:
    """Choose the verdict for one arm from the evidence gathered after settling.

    The order is the point. An unreachable target also leaves the arm stretched
    out, often against a limit, so testing the posture first would blame the arm
    for a task-authoring error - the single conflation this taxonomy exists to
    prevent. A degenerate Jacobian is tested before a joint limit because it
    invalidates the differential step itself, where a limit only removes one
    direction from it.

    Args:
        tracked: Whether both errors landed inside their tolerances.
        envelope_check: Result of testing the target against the measured
            envelope, or None when no envelope was available. An ``inside`` of
            None means the envelope could not support a verdict, which is not
            the same as the target being inside it.
        min_singular_value: Smallest singular value of the end-effector Jacobian
            at the settled posture, or ``nan`` when it could not be read.
        singular_value_floor: Value below which the posture counts as degenerate.
        joints_at_limit: Controlled joints sitting against a limit.

    Returns:
        One of :data:`ARM_MOVE_STATUSES`.
    """
    if tracked:
        return "tracked"
    if envelope_check is not None and envelope_check["inside"] is False:
        return "unreachable"
    if not math.isnan(min_singular_value) and min_singular_value < singular_value_floor:
        return "singular"
    if joints_at_limit:
        return "limited"
    return "untracked"


async def move_arms_to_targets_async(
    context: ArmContext,
    targets: PoseMap,
    *,
    sample_count: int = 60,
    position_tolerance: float = 0.01,
    orientation_tolerance: float = math.radians(5.0),
    max_steps_per_target: int = 30,
    settle_steps: int | None = None,
    envelopes: Mapping[str, Mapping[str, Any]] | None = None,
    singular_value_floor: float = _DEFAULT_SINGULAR_VALUE_FLOOR,
    joint_limit_margin: float = _DEFAULT_JOINT_LIMIT_MARGIN,
    residual_sample_count: int = _DEFAULT_RESIDUAL_SAMPLE_COUNT,
    envelope_drift_tolerance: float = _DEFAULT_ENVELOPE_DRIFT_TOLERANCE,
) -> ArmMoveReport:
    r"""Command configured arms to end-effector target poses and report what happened.

    A target is the world pose the end-effector link is driven to, in the shared
    teleop tool convention: the position is the link origin, and the orientation
    is the one a teleop target would carry, which each definition's
    ``end_effector.rotation_offset_degrees`` maps onto that link's own frame. The
    trajectory is interpolated from the arms' current poses so a large move does
    not ask a differential solver for one impossible step.

    The commanded target is held for `settle_steps` frames before the error is
    read, because a differential IK step is a fraction of the remaining error and
    an error sampled the frame a target is issued measures lag rather than where
    the arm can hold.

    A move that misses is classified rather than merely reported. An unreachable
    target, a degenerate posture, a joint limit, and an arm that solved but did
    not arrive are four different problems with four different owners, and the
    first of them is a task-authoring error rather than a defect in the arm.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        targets: Target pose per side, keyed like the configured sides.
        sample_count: Number of interpolated samples including both endpoints.
        position_tolerance: Required end-effector position accuracy in meters.
        orientation_tolerance: Required end-effector orientation accuracy in radians.
        max_steps_per_target: Maximum simulation steps allowed for each sample.
        settle_steps: Frames the final target is held before the error is read.
            Falls back to each definition's ``ik.settle_steps``, then to a module
            default.
        envelopes: Workspace envelope per side to test the targets against,
            overriding the ones measured at configure time. A side with no
            envelope cannot report ``unreachable``.
        singular_value_floor: Smallest singular value of the end-effector
            Jacobian below which the settled posture is reported as degenerate.
        joint_limit_margin: How close a controlled joint has to sit to a limit to
            count as pinned against it.
        residual_sample_count: Residual samples taken while the final target is
            held, used to report whether a missed target was still converging.
        envelope_drift_tolerance: How far the arm's base may sit from where its
            envelope was measured before the envelope stops being used. Beyond
            it, ``unreachable`` cannot be reported and the diagnostics say why.

    Returns:
        A report of the move. ``status`` is the verdict, one of
        :data:`ARM_MOVE_STATUSES`; branch on equality with ``tracked`` rather
        than enumerating failures, because the set of failure verdicts grows as
        they become distinguishable. ``reached`` mirrors that verdict as a
        boolean. ``position_error`` and ``orientation_error`` are the worst
        measured errors over the arms after settling, and
        ``commanded_distance`` is the furthest any target moved, so an error can
        be read against the move that produced it. ``arms`` carries the same per
        side, together with the solver that ran, the DOF names and indices it
        wrote to, and a ``diagnostics`` mapping holding the evidence behind the
        verdict\\: the measured ``min_singular_value`` and the floor it was
        compared against,             ``joints_at_limit``, the ``envelope`` test and its
            distances, ``base_moved_since_measured`` for how far the arm has been
            repositioned since that envelope was taken,
            the held ``residual_trace`` and its ``residual_trend``,
        ``self_collisions_enabled`` for what a posture failure can consist of on
        this articulation, and ``solver_reachable``, the backend's own flag,
        which reports command validity rather than proving that a target is
        reachable or that the robot reached it.

    Raises:
        ValueError: If the target sides do not match the configured sides.
        RuntimeError: If the timeline is not playing, since IK only advances then.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import move_arms_to_targets_async

        >>> result = asyncio.ensure_future(
        ...     move_arms_to_targets_async(context, {"right": ((0.3, 0.2, 0.4), (1.0, 0.0, 0.0, 0.0))})
        ... )  # doctest: +NO_CHECK
    """
    if set(targets) != set(context["active_sides"]):
        raise ValueError("Target sides must match the configured arm sides")
    if not app_utils.is_playing():
        raise RuntimeError("Arm IK only advances while the timeline is playing")

    starts = _read_end_effector_poses(context)
    final_targets = {side: make_pose(*target) for side, target in targets.items()}
    commanded = {
        side: float(np.linalg.norm(np.asarray(final_targets[side][0]) - np.asarray(starts[side][0])))
        for side in final_targets
    }

    latest: dict[str, Pose] = dict(starts)

    def apply_targets(poses: PoseMap) -> None:
        latest.clear()
        latest.update(poses)

    async def update_async() -> None:
        # The controller both stores the target and takes one solver step, so the
        # sample has to be re-sent every frame for the solve to converge on it.
        _send_targets(context, latest)
        await app_utils.update_app_async(steps=1)

    traverse = await execute_pose_trajectory_async(
        interpolate_pose_targets(starts, final_targets, sample_count),
        apply_targets,
        lambda: _read_end_effector_poses(context),
        update_async,
        position_tolerance=position_tolerance,
        orientation_tolerance=orientation_tolerance,
        max_steps_per_target=max_steps_per_target,
    )

    apply_targets(final_targets)
    hold = _resolve_settle_steps(context, settle_steps)
    stride = max(1, hold // max(1, int(residual_sample_count)))
    entered = _pose_deltas(final_targets, _read_end_effector_poses(context))
    traces: dict[str, list[float]] = {side: [entered[side][0]] for side in context["active_sides"]}
    for step in range(hold):
        await update_async()
        if (step + 1) % stride == 0 or step + 1 == hold:
            sampled = _pose_deltas(final_targets, _read_end_effector_poses(context))
            for side in context["active_sides"]:
                traces[side].append(sampled[side][0])

    deltas = _pose_deltas(final_targets, _read_end_effector_poses(context))
    manipulability = measure_arm_manipulability(context)
    resolved_envelopes = envelopes if envelopes is not None else context.get("workspace", {})
    arms: dict[str, ArmSideMoveReport] = {}
    for side in context["active_sides"]:
        position_error, orientation_error = deltas[side]
        tracked = position_error <= position_tolerance and orientation_error <= orientation_tolerance
        envelope_check = _test_target_against_envelope(
            context, side, resolved_envelopes.get(side), final_targets[side][0], float(envelope_drift_tolerance)
        )
        joints_at_limit = _read_joints_at_limit(context, side, float(joint_limit_margin))
        min_singular_value = manipulability[side]
        arms[side] = {
            "status": _classify_arm_move(
                tracked=tracked,
                envelope_check=envelope_check,
                min_singular_value=min_singular_value,
                singular_value_floor=float(singular_value_floor),
                joints_at_limit=joints_at_limit,
            ),
            "position_error": position_error,
            "orientation_error": orientation_error,
            "commanded_distance": commanded[side],
            "solver": context["controller"].get_solver_type(side).value,
            "arm_dof_names": list(context["validation"][side].arm_dof_names),
            "arm_dof_indices": context["controller"].get_arm_dof_indices(side),
            "diagnostics": {
                "solver_reachable": bool(context["controller"].is_reachable(side)),
                "min_singular_value": min_singular_value,
                "singular_value_floor": float(singular_value_floor),
                "joints_at_limit": joints_at_limit,
                "joint_limit_margin": float(joint_limit_margin),
                "self_collisions_enabled": _read_self_collisions_enabled(context, side),
                "envelope": envelope_check
                or {"inside": None, "reason": context.get("workspace_issues", {}).get(side, "not measured")},
                "base_moved_since_measured": (envelope_check or {}).get("base_drift"),
                "residual_trace": list(traces[side]),
                "residual_trend": _residual_trend(traces[side], hold),
            },
        }

    # One arm arriving says nothing about another that did not, so the aggregate
    # verdict is the most upstream failure among them and `tracked` only when
    # every arm tracked.
    failures = {arm["status"] for arm in arms.values() if arm["status"] != "tracked"}
    status = next((candidate for candidate in ARM_MOVE_STATUSES if candidate in failures), "tracked")
    return {
        "status": status,
        "reached": status == "tracked",
        "position_error": max((arm["position_error"] for arm in arms.values()), default=0.0),
        "orientation_error": max((arm["orientation_error"] for arm in arms.values()), default=0.0),
        "commanded_distance": max(commanded.values(), default=0.0),
        "position_tolerance": float(position_tolerance),
        "orientation_tolerance": float(orientation_tolerance),
        "sample_count": int(sample_count),
        "completed_samples": int(traverse["completed_samples"]),
        "steps": int(traverse["total_steps"]) + hold,
        "settle_steps": hold,
        "arms": arms,
    }


def move_arm_tcp_targets(context: Mapping[str, Any], tcp_targets: PoseMap) -> dict[str, tuple]:
    """Convert tool-point targets into the end-effector targets IK is commanded with.

    IK drives the end-effector link, and a task is written in terms of the point
    between the jaws, so one of the two has to be walked back through the other.
    The offset was measured on the loaded rig, so it is correct whatever units
    the asset was authored in.

    Args:
        context: Context carrying a measured ``tool_to_tcp``, from
            :func:`setup_arm_controllers_async` for an arm with its own hand.
        tcp_targets: World tool-point pose per side, in the shared teleop tool
            convention.

    Returns:
        End-effector pose per side, ready for :func:`move_arms_to_targets_async`.

    Raises:
        KeyError: If a named side carries no measured tool-point offset, so it
            has no tool point to command.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import move_arm_tcp_targets

        >>> move_arm_tcp_targets(context, {"right": ((0.3, 0.0, 0.4), (1.0, 0.0, 0.0, 0.0))})  # doctest: +NO_CHECK
    """
    targets: dict[str, tuple] = {}
    for side, target in tcp_targets.items():
        position, orientation = make_pose(*target)
        rotation = transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()
        offset = rotation @ _tool_to_tcp(context, side)
        targets[side] = make_pose(np.asarray(position, dtype=np.float64) - offset, orientation)
    return targets


def read_arm_tcp_poses(context: Mapping[str, Any]) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """Read every configured tool point's world pose from the simulated bodies.

    Args:
        context: Context carrying a measured ``tool_to_tcp``.

    Returns:
        World position and tool-convention ``wxyz`` orientation per side.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import read_arm_tcp_poses

        >>> read_arm_tcp_poses(context)["right"][0]  # doctest: +NO_CHECK
    """
    poses: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for side, (position, orientation) in _read_end_effector_poses(context).items():
        if side not in context["tool_to_tcp"]:
            continue
        rotation = transform_utils.quaternion_to_rotation_matrix(orientation, dtype=wp.float64, device="cpu").numpy()
        poses[side] = (
            np.asarray(position, dtype=np.float64) + rotation @ _tool_to_tcp(context, side),
            np.asarray(orientation, dtype=np.float64),
        )
    return poses


async def move_arms_to_tcp_targets_async(context: ArmContext, tcp_targets: PoseMap, **kwargs: Any) -> ArmMoveReport:
    r"""Command arms so their tool points reach world poses.

    A thin wrapper over :func:`move_arms_to_targets_async` that converts
    tool-point targets with :func:`move_arm_tcp_targets` first. Every keyword
    that function takes is accepted and passed through, and the report it returns
    is unchanged, including the ``unreachable`` verdict that names a mis-placed
    object rather than a broken arm.

    Args:
        context: Context carrying a measured ``tool_to_tcp``.
        tcp_targets: World tool-point pose per side.
        **kwargs: Forwarded to :func:`move_arms_to_targets_async`.

    Returns:
        The move report, as documented by :func:`move_arms_to_targets_async`,
        with ``tcp_position_error`` added per side\\: the measured distance from
        the tool point to where it was asked to be.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import move_arms_to_tcp_targets_async

        >>> asyncio.ensure_future(
        ...     move_arms_to_tcp_targets_async(context, {"right": ((0.3, 0.0, 0.4), (1.0, 0.0, 0.0, 0.0))})
        ... )  # doctest: +NO_CHECK
    """
    report = await move_arms_to_targets_async(context, move_arm_tcp_targets(context, tcp_targets), **kwargs)
    measured = read_arm_tcp_poses(context)
    for side, target in tcp_targets.items():
        position, _orientation = make_pose(*target)
        error = float(np.linalg.norm(measured[side][0] - np.asarray(position, dtype=np.float64)))
        report["arms"][side]["tcp_position_error"] = error
    report["tcp_position_error"] = max(
        (report["arms"][side]["tcp_position_error"] for side in tcp_targets), default=0.0
    )
    return report


def _tool_to_tcp(context: Mapping[str, Any], side: str) -> np.ndarray:
    """Return one side's measured end-effector-to-tool-point offset.

    Args:
        context: Context carrying a measured ``tool_to_tcp``.
        side: Controller side.

    Returns:
        Offset vector in the shared teleop tool convention.

    Raises:
        KeyError: If that side carries no tool point.
    """
    offsets = context.get("tool_to_tcp") or {}
    if side not in offsets:
        raise KeyError(
            f"Side '{side}' carries no measured tool-point offset. An arm has a tool point when its definition "
            "declares a 'tcp' block."
        )
    return np.asarray(offsets[side], dtype=np.float64)


async def set_arm_grasp_async(context: Mapping[str, Any], close: bool, *, settle_steps: int = 60) -> None:
    """Open or close every integrated hand and settle the simulation.

    The input is the same normalized trigger a VR controller sends, so ``True``
    closes whichever way the hand's joint map is geared. An arm whose definition
    declares no hand has nothing to command and is skipped.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        close: Close the hand rather than open it.
        settle_steps: Simulation steps taken after the targets change.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import set_arm_grasp_async

        >>> asyncio.ensure_future(set_arm_grasp_async(context, True))  # doctest: +NO_CHECK
    """
    for side in context.get("grasp_sides", ()):  # noqa: SIM118
        context["grasp"].set_input(side, 1.0 if close else 0.0)
    for _ in range(max(0, int(settle_steps))):
        await app_utils.update_app_async(steps=1)


def _resolve_settle_steps(context: Mapping[str, Any], settle_steps: int | None) -> int:
    """Choose how long a commanded target is held before the error is read.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.
        settle_steps: Caller override, or None to use the definitions' values.

    Returns:
        Number of frames to hold, never negative.
    """
    if settle_steps is not None:
        return max(0, int(settle_steps))
    declared = [value for value in context["settle_steps"].values() if value is not None]
    return max(declared) if declared else _DEFAULT_SETTLE_STEPS


def stop_arm_controllers(context: Mapping[str, Any]) -> None:
    """Stop arm IK tracking, and any integrated hand's grasp tracking, and release the solver resources.

    Args:
        context: Context returned by :func:`setup_arm_controllers_async`.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import stop_arm_controllers

        >>> stop_arm_controllers(context)  # doctest: +NO_CHECK
    """
    for side in context.get("grasp_sides", ()):  # noqa: SIM118
        context["grasp"].set_side_tracking_enabled(side, False)
    if "grasp" in context:
        context["grasp"].remove_all()
    for side in context["active_sides"]:
        context["controller"].destroy(side)
