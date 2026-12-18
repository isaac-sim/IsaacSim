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

"""Building a teleop session from the definitions a profile names.

A profile whose sides carry only prim paths describes a session on a stage that
already exists. A profile whose ``stage`` block names a floating-gripper or arm
definition describes a session that can be built from nothing, and
this module is what builds it: it resolves each name against its registry,
derives every prim path the controller blocks bind to, loads the assets, and
configures the same controllers the scripted layers configure.

**A definition reference decides, and a prim path recorded beside it does not.**
Every path a component occupies is a function of the definition name, the side,
and ``stage.teleop_root``, so a path recorded for a side that names a definition
is either equal to the derived one or contradicts it.
:func:`resolve_teleop_profile_stage` therefore overwrites it, which is also what
keeps the rest of the profile readable by everything that consumed prim paths
before this block existed. A side naming no definition keeps its recorded path
and nothing is loaded for it.

The one thing a definition cannot supply is where its component goes, so
``spawn_position`` is required on a side that names one. The pose is written on
the wrapper Xform each loader places the component under, which is where it is
read back from when a session is captured.
"""

from __future__ import annotations

import copy
from collections.abc import Mapping
from typing import Any

import carb
import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from isaacsim.core.experimental.prims import XformPrim

from ._definitions import ARM_IK_NUMERIC_SETTINGS
from .scripted_arm import (
    get_arm_paths,
    get_arm_spec,
    load_arms_async,
    setup_arm_controllers_async,
    stop_arm_controllers,
)
from .scripted_floating_gripper import (
    get_floating_gripper_paths,
    get_floating_gripper_spec,
    load_floating_grippers_async,
    setup_floating_gripper_controllers_async,
    stop_floating_gripper_controllers,
)
from .scripted_motion import make_pose, wait_for_controllers_running_async
from .teleop_profiles import (
    StageProfile,
    StageSideProfile,
    TeleopProfile,
    validate_teleop_profile_stage,
)

# Prim path the loaders build under when a profile declares none. An
# absent ``stage.teleop_root`` means this, so a profile that accepts it records
# nothing and a profile that moves the hierarchy records where it moved it to.
DEFAULT_TELEOP_ROOT = "/World/Teleop"

# Sides a profile can carry, in the order they are loaded and reported.
_SIDES = ("left", "right")

# How far a measured wrapper-Xform orientation may sit from identity and still
# count as undeclared. A wrapper Xform holds its transform in single precision,
# so this absorbs that quantization and nothing a caller would have meant: it is
# a ten-thousandth of a degree.
_IDENTITY_ORIENTATION_TOLERANCE = 1.0e-6

_IDENTITY_ORIENTATION = (1.0, 0.0, 0.0, 0.0)


def _read_stage_sides(profile: TeleopProfile) -> dict[str, StageSideProfile]:
    """Return the sides of a profile that name a definition, in load order."""
    if profile.stage is None:
        return {}
    return {side: getattr(profile.stage, side) for side in _SIDES if getattr(profile.stage, side) is not None}


def _read_teleop_root(profile: TeleopProfile) -> str:
    """Return the prim path a profile builds its hierarchy under."""
    if profile.stage is None or not (profile.stage.teleop_root or "").strip():
        return DEFAULT_TELEOP_ROOT
    return str(profile.stage.teleop_root).strip()


def _read_ik_settings(arm_spec: Mapping[str, Any], robot_path: str) -> dict[str, Any]:
    """Express one arm definition's solver selection as IK profile settings.

    Args:
        arm_spec: Normalized arm definition, including its ``end_effector`` block.
        robot_path: Articulation prim path the solver binds to.

    Returns:
        Settings for one side of a profile's ``ik`` block.
    """
    ik = arm_spec["ik"]
    end_effector = arm_spec["end_effector"]
    settings: dict[str, Any] = {
        "robot_path": robot_path,
        "ee_link": end_effector["link_name"],
        "solver": ik["solver"],
    }
    for field in ("method", "pink_qp_solver"):
        if field in ik:
            settings[field] = ik[field]
    for field, _setter in ARM_IK_NUMERIC_SETTINGS:
        if field in ik:
            settings[field] = float(ik[field])
    rotation = end_effector["rotation_offset_degrees"]
    for axis, value in zip("xyz", rotation, strict=True):
        settings[f"ee_rot_{axis}_deg"] = float(value)
    return settings


def _derive_floating_gripper_bindings(name: str | Mapping[str, Any], teleop_root: str, side: str) -> dict[str, Any]:
    """Derive one side's bindings from a floating-gripper definition."""
    spec = get_floating_gripper_spec(name)
    paths = get_floating_gripper_paths(teleop_root, side, spec)
    controller = spec["floating_controller"]
    rotation = controller["rotation_offset_degrees"]
    floating = {
        "prim_path": paths["rigid_root"],
        "pos_kp": float(controller["position_kp"]),
        "pos_kd": float(controller["position_kd"]),
        "orient_kp": float(controller["orientation_kp"]),
        "orient_kd": float(controller["orientation_kd"]),
    }
    for axis, value in zip("xyz", rotation, strict=True):
        floating[f"target_rot_{axis}_deg"] = float(value)
    return {
        "paths": paths,
        "floating": floating,
        "ik": None,
        "grasp": {"prim_path": paths["gripper"], "config_path": spec["grasp_controller"]["config_path"]},
        "tcp": paths["tcp"],
    }


def _derive_arm_bindings(name: str | Mapping[str, Any], teleop_root: str, side: str) -> dict[str, Any]:
    """Derive one side's bindings from an arm definition."""
    spec = get_arm_spec(name)
    paths = get_arm_paths(teleop_root, side, spec)
    grasp = spec.get("grasp_controller")
    return {
        "paths": paths,
        "floating": None,
        "ik": _read_ik_settings(spec, paths.get("articulation_root") or paths["arm"]),
        "grasp": {"prim_path": paths["arm"], "config_path": grasp["config_path"]} if grasp else None,
        "tcp": None,
    }


_BINDING_DERIVERS = {
    "floating_gripper": _derive_floating_gripper_bindings,
    "arm": _derive_arm_bindings,
}


def _write_side_bindings(profile: TeleopProfile, side: str, bindings: Mapping[str, Any]) -> None:
    r"""Overwrite one side's controller bindings with the ones a definition derives.

    Settings the definition does not own are left as authored. The grasp block's
    ``drive_mode``, ``retargeter_kind``, and ``joint_aliases`` are the notable
    ones\\: how an input maps onto the jaws is a choice about the session and not
    a property of the gripper.

    Args:
        profile: Profile being resolved, modified in place.
        side: Controller side.
        bindings: Result of one of the binding derivers.
    """
    floating_side = getattr(profile.floating, side)
    ik_side = getattr(profile.ik, side)
    if bindings["floating"] is not None:
        floating_side.enabled = True
        floating_side.settings = {**floating_side.settings, **bindings["floating"]}
        ik_side.enabled = False
    if bindings["ik"] is not None:
        ik_side.enabled = True
        ik_side.settings = {**ik_side.settings, **bindings["ik"]}
        floating_side.enabled = False
    grasp_side = getattr(profile.grasp, side)
    grasp = bindings["grasp"]
    grasp_side.enabled = grasp is not None
    grasp_side.prim_path = grasp["prim_path"] if grasp else ""
    grasp_side.config_path = grasp["config_path"] if grasp else ""
    if bindings["tcp"] is not None:
        getattr(profile.visual_cues, side).prim_path = bindings["tcp"]


def resolve_teleop_profile_stage(profile: TeleopProfile) -> TeleopProfile:
    """Return a copy of a profile with every definition-named side's bindings derived.

    This is the precedence rule made executable, and it needs no stage. Each side
    that names a definition has its prim paths and its controller settings
    written from that definition, overwriting whatever was recorded for it. A
    side that names none is returned untouched, which is why a profile carrying
    no ``stage`` block is returned unchanged.

    Args:
        profile: Profile to resolve.

    Returns:
        An independent copy with the derived bindings applied.

    Raises:
        ValueError: If the ``stage`` block is malformed, or names a definition
            that is not defined, or the teleop root already exists.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import (
        ...     StageProfile,
        ...     StageSideProfile,
        ...     TeleopProfile,
        ...     resolve_teleop_profile_stage,
        ... )

        >>> profile = TeleopProfile(
        ...     stage=StageProfile(
        ...         right=StageSideProfile(floating_gripper="xarm", spawn_position=[0.3, 0.0, 0.5])
        ...     )
        ... )
        >>> resolve_teleop_profile_stage(profile).grasp.right.config_path  # doctest: +NO_CHECK
        'builtin://xarm_grasp'
    """
    issues = validate_teleop_profile_stage(profile)
    if issues:
        raise ValueError(f"Teleop profile stage block is invalid: {'; '.join(issues)}")

    resolved = copy.deepcopy(profile)
    teleop_root = _read_teleop_root(profile)
    for side, side_profile in _read_stage_sides(profile).items():
        kind, name = side_profile.resolve_definition()
        _write_side_bindings(resolved, side, _BINDING_DERIVERS[kind](name, teleop_root, side))
    return resolved


def _read_spawn_pose(side_profile: StageSideProfile) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Return one side's declared spawn pose, unrotated when no orientation is declared."""
    orientation = side_profile.spawn_orientation or _IDENTITY_ORIENTATION
    return make_pose(side_profile.spawn_position, orientation)


def _report_discarded_fields(kind: str, side: str, side_profile: StageSideProfile) -> list[str]:
    """Name the declared values the loader for one definition kind does not apply.

    A floating gripper hangs off a wrapper Xform the loader deliberately keeps
    unrotated, so that the marker orientation and the definition's tool-frame
    offset are each applied exactly once. A declared spawn orientation therefore
    has nothing to act on, and saying so is better than appearing to honour it.
    """
    if kind == "floating_gripper" and side_profile.spawn_orientation is not None:
        return [
            f"stage.{side}.spawn_orientation is not applied to a floating gripper: its wrapper Xform is "
            "held unrotated so the tool-frame offset in the definition is the only rotation on the tool"
        ]
    return []


async def build_teleop_profile_stage_async(
    profile: TeleopProfile,
    *,
    repair: bool = False,
    home: bool = True,
    measure_workspace: bool = True,
) -> dict[str, Any]:
    """Load the definitions a profile names and configure their controllers.

    The result is a driveable session built from nothing but the profile, which
    is what a profile naming definitions is for. Every asset is referenced and
    placed before any controller is configured, so nothing is added to a stage
    that is already simulating.

    The timeline is taken over. It is stopped before controller configuration
    and left playing. Floating controllers activate on the Play transition.

    Sides are grouped by definition kind and each kind is loaded once, so a
    bimanual profile naming the same kind on both sides produces one context
    rather than two. The root must be unused so cleanup can exclusively own the
    resulting hierarchy.

    A build that fails part way is cleared before the error is raised, as
    :func:`clear_teleop_profile_stage_async` would clear a built session, so the
    same root can be built into again.

    Args:
        profile: Profile to build. A profile with no ``stage`` block loads
            nothing and reports no sides.
        repair: Author the missing physics schemas described in
            :func:`~isaacsim.replicator.teleop.repair_floating_gripper_asset`
            for every floating gripper named.
        home: Apply each arm definition's declared starting posture.
        measure_workspace: Measure each arm's workspace envelope at configure
            time.

    Returns:
        ``profile``, the resolved profile whose bindings the session was built
        from; ``teleop_root``; ``sides``, holding each side's definition
        ``kind`` and ``name``, its resolved ``paths``, and its spawn pose;
        ``contexts``, the opaque scripted context per definition kind, accepted
        by that kind's own helpers; ``repair_reports`` for floating-gripper
        repairs; and ``discarded``,
        naming any declared value its loader does not apply.

    Raises:
        ValueError: If the ``stage`` block is malformed or names a definition
            that is not defined.
        RuntimeError: If an asset does not resolve or load, or a controller
            cannot be configured.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import build_teleop_profile_stage_async, load_teleop_profile

        >>> profile, _errors = load_teleop_profile("/data/profiles/xarm_bench.yaml")  # doctest: +NO_CHECK
        >>> asyncio.ensure_future(build_teleop_profile_stage_async(profile))  # doctest: +NO_CHECK
    """
    resolved = resolve_teleop_profile_stage(profile)
    teleop_root = _read_teleop_root(resolved)
    stage_id = None
    if _read_stage_sides(resolved):
        stage = stage_utils.get_current_stage(backend="usd")
        if stage.GetPrimAtPath(teleop_root).IsValid():
            raise ValueError(f"Teleop root '{teleop_root}' already exists; choose an unused path for this session")
        stage_id = stage_utils.get_stage_id(stage)
    session: dict[str, Any] = {
        "profile": resolved,
        "teleop_root": teleop_root,
        "stage_id": stage_id,
        "sides": {},
        "contexts": {},
        "repair_reports": {},
        "discarded": [],
    }

    assignments: dict[str, dict[str, str]] = {kind: {} for kind in _BINDING_DERIVERS}
    spawn_poses: dict[str, dict[str, Any]] = {kind: {} for kind in _BINDING_DERIVERS}
    for side, side_profile in _read_stage_sides(resolved).items():
        kind, name = side_profile.resolve_definition()
        position, orientation = _read_spawn_pose(side_profile)
        assignments[kind][side] = name
        spawn_poses[kind][side] = (position, orientation)
        session["sides"][side] = {
            "kind": kind,
            "name": name,
            "spawn_position": position,
            "spawn_orientation": orientation,
        }
        session["discarded"] += _report_discarded_fields(kind, side, side_profile)

    if not session["sides"]:
        return session

    try:
        await _build_sides_async(
            session,
            assignments,
            spawn_poses,
            repair=repair,
            home=home,
            measure_workspace=measure_workspace,
        )
    except BaseException:
        # The caller never receives a session to clear, and the root check
        # refuses a retry while the partial hierarchy exists, so undo it here.
        try:
            await clear_teleop_profile_stage_async(session)
        except Exception as exc:  # noqa: BLE001
            carb.log_warn(f"Clearing teleop root '{teleop_root}' after a failed build raised: {exc}")
        raise
    return session


async def _build_sides_async(
    session: dict[str, Any],
    assignments: Mapping[str, dict[str, str]],
    spawn_poses: Mapping[str, dict[str, Any]],
    *,
    repair: bool,
    home: bool,
    measure_workspace: bool,
) -> None:
    """Load every side's assets and configure its controllers.

    Args:
        session: Session being built, filled in place.
        assignments: Definition name per side, grouped by kind.
        spawn_poses: Spawn pose per side, grouped by kind.
        repair: Author missing physics schemas on floating grippers.
        home: Apply each arm definition's declared starting posture.
        measure_workspace: Measure each arm's workspace envelope.

    Raises:
        RuntimeError: If an asset does not resolve or load, or a controller
            cannot be configured.
    """
    resolved = session["profile"]
    teleop_root = session["teleop_root"]
    loaded_paths: dict[str, dict[str, str]] = {}
    if assignments["arm"]:
        loaded_paths.update(await load_arms_async(assignments["arm"], spawn_poses["arm"], teleop_root=teleop_root))
    if assignments["floating_gripper"]:
        loaded_paths.update(
            await load_floating_grippers_async(
                assignments["floating_gripper"],
                spawn_poses["floating_gripper"],
                teleop_root=teleop_root,
                repair=repair,
                repair_reports=session["repair_reports"],
            )
        )

    for side, paths in loaded_paths.items():
        session["sides"][side]["paths"] = paths
        if "tcp" in paths:
            getattr(resolved.visual_cues, side).prim_path = paths["tcp"]

    # Configure floating sides while stopped; the arm setup starts playback
    # and re-enables floating controllers on the Play transition.
    if assignments["floating_gripper"]:
        sides = assignments["floating_gripper"]
        app_utils.stop()
        await app_utils.update_app_async()
        session["contexts"]["floating_gripper"] = await setup_floating_gripper_controllers_async(
            sides,
            {side: session["sides"][side]["paths"] for side in sides},
            # The wrapper Xform is unrotated, so the tool's initial orientation
            # comes from the definition's tool-frame offset alone.
            {side: (spawn_poses["floating_gripper"][side][0], _IDENTITY_ORIENTATION) for side in sides},
            marker_scale=float(resolved.session.marker_scale),
            visual_cues=any(getattr(resolved.visual_cues, side).enabled for side in sides),
            visual_cue_reference_z=float(resolved.visual_cues.reference_z),
        )
    if assignments["arm"]:
        app_utils.stop()
        await app_utils.update_app_async()
        session["contexts"]["arm"] = await setup_arm_controllers_async(
            assignments["arm"],
            {side: session["sides"][side]["paths"] for side in assignments["arm"]},
            home=home,
            measure_workspace=measure_workspace,
        )
    await _wait_for_floating_sides_async(session, assignments)


async def _wait_for_floating_sides_async(session: dict[str, Any], assignments: Mapping[str, dict[str, str]]) -> None:
    """Confirm every floating side is driving again after an arm started playback.

    Stopping before arm configuration disables the floating
    sides, and the play that follows it is what brings them back. A side that
    did not come back would look like a configured controller that silently
    ignores its targets.

    Args:
        session: Session being built.
        assignments: Definition name per side, grouped by kind.

    Raises:
        RuntimeError: If a floating side is not driving.
    """
    if not assignments["floating_gripper"] or not assignments["arm"]:
        return
    controller = session["contexts"]["floating_gripper"]["floating"]
    if not await wait_for_controllers_running_async(
        dict.fromkeys(assignments["floating_gripper"], controller),
        app_utils.update_app_async,
    ):
        raise RuntimeError("Floating controllers did not resume after the arm started the timeline")


def _read_root_xform_pose(prim_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read the authored world pose of a component's wrapper Xform.

    The wrapper is a plain Xform above the simulated bodies, so physics never
    moves it and the authored transform is the pose the component was spawned
    at for the whole session.

    Args:
        prim_path: Wrapper Xform to read.

    Returns:
        World position and ``wxyz`` orientation.
    """
    positions, orientations = XformPrim(prim_path).get_world_poses()
    return (
        np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0],
        np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0],
    )


def _is_identity_orientation(orientation: np.ndarray) -> bool:
    """Return whether a measured ``wxyz`` orientation is the unrotated one."""
    direct = float(np.linalg.norm(orientation - np.asarray(_IDENTITY_ORIENTATION, dtype=np.float64)))
    flipped = float(np.linalg.norm(orientation + np.asarray(_IDENTITY_ORIENTATION, dtype=np.float64)))
    return min(direct, flipped) <= _IDENTITY_ORIENTATION_TOLERANCE


def capture_teleop_profile_stage(session: Mapping[str, Any], *, base: TeleopProfile | None = None) -> TeleopProfile:
    """Capture a built session as a profile that reproduces it.

    The definitions and the sides they sit on come from the session, and every
    spawn pose is measured off the stage rather than copied from the profile the
    session was built from, so the result describes the session that exists
    rather than the one that was asked for. An orientation that measures as
    unrotated is left undeclared, because that is what its absence means.

    A pose is read out of a single-precision transform, so a capture of a
    declared pose agrees with it to about a part in ten million. A capture of an
    already captured pose is exact, which is what makes the result stable under
    repeated round trips rather than drifting on each one.

    What the stage cannot report - the coordinate system, the XR anchor, the
    locomotion target, and how an input maps onto the jaws - is carried from
    `base`, or left at its default when there is none.

    Args:
        session: Session returned by :func:`build_teleop_profile_stage_async`.
        base: Profile the session-level settings are taken from.

    Returns:
        A profile whose ``stage`` block names the same definitions at the same
        measured poses, with every binding re-derived so it is self-consistent.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import capture_teleop_profile_stage

        >>> captured = capture_teleop_profile_stage(session)  # doctest: +NO_CHECK
        >>> captured.stage.right.floating_gripper  # doctest: +NO_CHECK
        'xarm'
    """
    captured = TeleopProfile() if base is None else copy.deepcopy(base)
    teleop_root = str(session["teleop_root"])
    stage = StageProfile(teleop_root=None if teleop_root == DEFAULT_TELEOP_ROOT else teleop_root)

    for side, record in session["sides"].items():
        position, orientation = _read_root_xform_pose(record["paths"]["root_xform"])
        side_profile = StageSideProfile(spawn_position=[float(value) for value in position])
        setattr(side_profile, record["kind"], record["name"])
        if not _is_identity_orientation(orientation):
            side_profile.spawn_orientation = [float(value) for value in orientation]
        setattr(stage, side, side_profile)

    captured.stage = stage
    return resolve_teleop_profile_stage(captured)


def stop_teleop_profile_stage(session: Mapping[str, Any]) -> None:
    """Stop every controller a built session configured and release its resources.

    Args:
        session: Session returned by :func:`build_teleop_profile_stage_async`.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import stop_teleop_profile_stage

        >>> stop_teleop_profile_stage(session)  # doctest: +NO_CHECK
    """
    for kind, stop in (
        ("floating_gripper", stop_floating_gripper_controllers),
        ("arm", stop_arm_controllers),
    ):
        context = session["contexts"].get(kind)
        if context is not None:
            stop(context)


async def clear_teleop_profile_stage_async(session: Mapping[str, Any]) -> None:
    """Remove the exclusively owned prim hierarchy on the session's original stage.

    The timeline is stopped first and the controllers are released with it.
    Deleting a simulating articulation leaves PhysX holding views on prims that
    no longer exist, so the stop is part of the removal rather than something to
    remember to do beforehand.

    Args:
        session: Session returned by :func:`build_teleop_profile_stage_async`.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import clear_teleop_profile_stage_async

        >>> asyncio.ensure_future(clear_teleop_profile_stage_async(session))  # doctest: +NO_CHECK
    """
    stop_teleop_profile_stage(session)
    app_utils.stop()
    await app_utils.update_app_async(steps=2)
    if not session["sides"]:
        return
    try:
        stage = stage_utils.get_current_stage(backend="usd")
    except ValueError:
        return
    teleop_root = str(session["teleop_root"])
    if stage_utils.get_stage_id(stage) == session["stage_id"] and stage.GetPrimAtPath(teleop_root).IsValid():
        stage_utils.delete_prim(teleop_root)
        await app_utils.update_app_async()
