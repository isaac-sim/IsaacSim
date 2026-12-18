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

"""Readiness checks and scripted repositioning for a bring-your-own mobile base.

A base is not configured the way a gripper or an arm is. It has no definition
file, because a locomotion target is one prim and everything a caller has to
decide about it is readable from that prim: what it is, which drive modes it can
honour, and whether the things above it come with it. So this layer inspects and
verifies rather than loading.

:data:`LOCOMOTION_MODE_VALIDITY` states what each shipped drive mode is and is
not valid for, and every claim in it is pinned by a test. The short version is
that neither mode simulates traversal:

* **Teleport** places the base. It carries the whole USD subtree, including a
  fixed-base articulation, it resets the body's velocity so nothing arrives
  carrying momentum, and it is exactly repeatable. It has no dynamics at all -
  what it produces at a contact is a depenetration push, not a collision.
* **Velocity** nudges the base with real contacts, but it overwrites the body's
  velocity every frame. That destroys the base's own angular momentum, so a
  base driven into an obstacle still tips - it just tips through a rate-erased
  integration rather than through its own dynamics. The commanded speed is a
  request the solver may not grant.

**Wheel actuation is out of scope for teleop.** Driving wheel joints is what
makes traversal dynamics simulable, and it is already covered end to end by
``isaacsim.replicator.experimental.mobility_gen``, which pairs a
``DifferentialController`` with trajectory recording and replay rendering. The
boundary is that teleop offers *repositioning* - move the workspace to the work -
and MobilityGen offers *traversal* - the drive itself as the phenomenon under
study. A dataset about slip, suspension, or terrain belongs to the second.
:func:`inspect_mobile_base` reports a base's drive joints so the choice is
visible, and never drives them.
"""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from typing import Any

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.prim as prim_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from isaacsim.core.experimental.prims import RigidPrim, XformPrim
from pxr import Usd, UsdPhysics

from ._backend import teleop_backend_ctx
from .controllers import LocomotionController, LocomotionDriveMode, classify_locomotion_target

# What each shipped drive mode is and is not valid for, stated as measured
# behaviour rather than as intent. A caller recording a dataset branches on
# these: a phenomenon in `invalid_for` is one the mode cannot produce, so data
# collected for it would be describing the controller and not the robot.
LOCOMOTION_MODE_VALIDITY: dict[str, dict[str, Any]] = {
    LocomotionDriveMode.TELEPORT.value: {
        "mechanism": "world-pose write through XformPrim.set_world_poses",
        "physics": "none; the pose is authored and PhysX resolves the result",
        "valid_for": (
            "repeatable placement of a base, an arm, or a whole rig between takes",
            "carrying an entire USD subtree, including a fixed-base articulation",
            "resetting to a known state, because the write also zeroes body velocity",
        ),
        "invalid_for": (
            "any dataset where the base's own dynamics are the phenomenon",
            "collision response, because a contact resolves as depenetration rather than an impulse",
            "momentum, which the pose write destroys every frame",
        ),
        "caveats": (
            "exactly repeatable on a plain Xform or a kinematic body; on a dynamic rigid body the "
            "solver integrates between writes, so the base trails the command while its parented "
            "children do not, and the two separate",
        ),
    },
    LocomotionDriveMode.VELOCITY.value: {
        "mechanism": "body velocity written through RigidPrim.set_velocities",
        "physics": "PhysX integrates the motion, so contacts and collisions are real",
        "valid_for": (
            "collision-respecting repositioning, where the base must not pass through the scene",
            "pushing and being blocked by scene objects",
        ),
        "invalid_for": (
            "traversal dynamics - slip, suspension, wheel-ground interaction",
            "tipping dynamics, because the angular rate is overwritten every frame",
            "anything above the base that is not physically jointed to it",
        ),
        "caveats": (
            "the commanded speed is a request: contact friction cost 8% of it on a flat floor and a "
            "heavy jointed payload cost almost all of it, and the shortfall is not reported",
            "zero stick input commands zero velocity, which pins the base against gravity to within "
            "one frame of free fall per frame",
            "a base driven into an obstacle still tips over, through an integration whose angular "
            "rate is erased each frame, so the tipping is not the base's own dynamics",
        ),
    },
}

# Gates :func:`verify_mobile_base_async` reports, cheapest first. The order is
# the same discipline the gripper and arm checks follow: a stage read
# before a simulated one, and a structural failure named before a behavioral
# one, so the most upstream problem is the one to fix first.
MOBILE_BASE_GATES = (
    "base_prim",
    "drive_modes",
    "ground_contact",
    "teleport_reset",
    "pose_feedback",
    "payload_follows",
)

# How far a released base may sink over the settle hold before it counts as not
# resting on anything, in stage linear units.
_DEFAULT_SETTLE_TOLERANCE = 1.0e-3

# Frames a base is held for while it settles onto the ground.
_DEFAULT_SETTLE_STEPS = 60

# Speed below which a settled base counts as at rest, in stage linear units per
# second.
_DEFAULT_REST_SPEED = 1.0e-2

# Velocity a base may still carry one frame after a teleport. A pose write that
# preserved momentum would leave the body moving at the speed it was pushed at,
# which is metres per second rather than millimetres.
_DEFAULT_RESIDUAL_SPEED = 5.0e-2

# Displacement used by the gates that have to move the base to observe it.
_DEFAULT_PROBE_DISTANCE = 0.25

# How far a payload may lag the base it is supposed to travel with, as a
# fraction of the base's own displacement. The two outcomes this separates are
# "travelled with the base" and "did not move at all", so the threshold only has
# to sit clear of settling and joint compliance.
_DEFAULT_PAYLOAD_TOLERANCE = 0.15

# Agreement required between the authored transform and the simulated body for
# pose feedback to be readable through either path.
_DEFAULT_FEEDBACK_TOLERANCE = 1.0e-3

# Proportional gain on the position error when a velocity-driven base is servoed
# toward a pose, in inverse seconds.
_VELOCITY_POSITION_GAIN = 4.0

# Proportional gain on the yaw error under the same servo, in inverse seconds.
_VELOCITY_YAW_GAIN = 4.0

# Floor on the commanded speed while the servo is still outside its tolerance,
# in stage linear units per second. A proportional command alone decays until
# ground friction cancels it, which leaves the base parked short of the target
# with the controller still asking it to move.
_VELOCITY_MIN_SPEED = 0.1


def _has_rigid_body(prim_path: str) -> bool:
    """Return whether a prim carries ``UsdPhysics.RigidBodyAPI``."""
    stage = stage_utils.get_current_stage()
    prim = stage.GetPrimAtPath(prim_path) if stage else None
    return bool(prim and prim.IsValid() and prim_utils.has_api(prim, UsdPhysics.RigidBodyAPI))


def _read_world_pose(prim_path: str) -> tuple[np.ndarray, np.ndarray]:
    """Read one prim's world pose, through the simulated body when it has one.

    Physics writes back to authored USD only when the stage is configured for it,
    so a rigid body is read through ``RigidPrim`` and everything else through
    ``XformPrim``. Reading a driven body the other way is how a caller ends up
    logging a constant.

    Args:
        prim_path: Prim to read.

    Returns:
        World position and ``wxyz`` orientation.
    """
    wrapper = (
        RigidPrim(prim_path, reset_xform_op_properties=False) if _has_rigid_body(prim_path) else XformPrim(prim_path)
    )
    with teleop_backend_ctx():
        positions, orientations = wrapper.get_world_poses()
    return (
        np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0],
        np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0],
    )


def _read_velocities(prim_path: str) -> tuple[np.ndarray, np.ndarray] | None:
    """Read a rigid body's linear and angular velocity, or None when it has neither."""
    if not _has_rigid_body(prim_path):
        return None
    try:
        with teleop_backend_ctx():
            linear, angular = RigidPrim(prim_path, reset_xform_op_properties=False).get_velocities()
    except (AssertionError, RuntimeError):
        return None
    return (
        np.asarray(linear.numpy(), dtype=np.float64).reshape(-1, 3)[0],
        np.asarray(angular.numpy(), dtype=np.float64).reshape(-1, 3)[0],
    )


def _yaw_from_quat(orientation_wxyz: Sequence[float]) -> float:
    """Return the world-Z yaw angle of a ``wxyz`` quaternion, in radians."""
    w, x, y, z = (float(value) for value in orientation_wxyz)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _ground_forward(orientation_wxyz: Sequence[float]) -> np.ndarray:
    """Return the prim's local +X projected onto the world ground plane."""
    w, x, y, z = (float(value) for value in orientation_wxyz)
    forward = np.asarray([1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + w * z), 0.0], dtype=np.float64)
    length = float(np.linalg.norm(forward))
    return forward / length if length > 1e-6 else np.asarray([1.0, 0.0, 0.0], dtype=np.float64)


def inspect_mobile_base(prim_path: str) -> dict[str, Any]:
    """Report what a candidate locomotion target is, before anything is enabled.

    Everything here is read from the stage with no simulation, which is what
    makes it the first thing to run: whether the prim can be velocity-driven at
    all, whether it can rest on anything, and whether it is a wheeled robot that
    belongs to MobilityGen rather than to teleop.

    Args:
        prim_path: Prim locomotion would be pointed at.

    Returns:
        The :func:`~isaacsim.replicator.teleop.classify_locomotion_target`
        reading under ``target``, the ``articulation_root`` found at or under the
        prim, the ``drive_joint_names`` that articulation actuates, how many
        ``collider_count`` prims the subtree carries, and ``issues`` naming
        anything that would make the prim a poor locomotion target.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop import inspect_mobile_base

        >>> inspect_mobile_base("/World/carter")["target"]["kind"]  # doctest: +NO_CHECK
        'dynamic_rigid_body'
    """
    target = classify_locomotion_target(prim_path)
    result: dict[str, Any] = {
        "prim_path": prim_path,
        "target": target,
        "articulation_root": None,
        "drive_joint_names": (),
        "collider_count": 0,
        "issues": [],
    }
    stage = stage_utils.get_current_stage()
    prim = stage.GetPrimAtPath(prim_path) if stage else None
    if target["kind"] == "missing" or prim is None or not prim.IsValid():
        result["issues"] = [target["reason"]]
        return result

    roots = [
        str(descendant.GetPath())
        for descendant in Usd.PrimRange(prim)
        if descendant.HasAPI(UsdPhysics.ArticulationRootAPI)
    ]
    result["articulation_root"] = roots[0] if roots else None
    result["drive_joint_names"] = tuple(
        descendant.GetName()
        for descendant in Usd.PrimRange(prim)
        if descendant.IsA(UsdPhysics.Joint) and descendant.HasAPI(UsdPhysics.DriveAPI)
    )
    result["collider_count"] = sum(
        1 for descendant in Usd.PrimRange(prim) if descendant.HasAPI(UsdPhysics.CollisionAPI)
    )

    issues: list[str] = []
    if target["kind"] == "dynamic_rigid_body" and result["collider_count"] == 0:
        issues.append(
            f"'{prim_path}' is a dynamic rigid body with no collider in its subtree, so it cannot rest on "
            "the ground and will fall for the whole run"
        )
    if len(roots) > 1:
        issues.append(f"'{prim_path}' spans {len(roots)} articulation roots: {roots}")
    result["issues"] = issues
    return result


def _resolve_drive_mode(
    prim_path: str, drive_mode: LocomotionDriveMode | str
) -> tuple[LocomotionController, bool, str, dict[str, Any]]:
    """Validate a locomotion target and resolve its drive mode through the controller.

    The controller owns the refusal, so a scripted caller and a VR session
    disagree about nothing.

    Args:
        prim_path: Locomotion target.
        drive_mode: Requested mode.

    Returns:
        The configured controller, whether validation passed, its message, and
        the drive-mode report.
    """
    controller = LocomotionController()
    controller.set_prim_path(prim_path)
    controller.set_drive_mode(drive_mode)
    ok, message = controller.validate()
    return controller, ok, message, controller.drive_mode_report


async def move_base_to_pose_async(
    prim_path: str,
    position: Sequence[float],
    orientation: Sequence[float] | None = None,
    *,
    drive_mode: LocomotionDriveMode | str = LocomotionDriveMode.AUTO,
    linear_speed: float = 1.0,
    angular_speed: float = 1.0,
    position_tolerance: float = 0.01,
    yaw_tolerance: float = 0.01,
    max_steps: int = 600,
    settle_steps: int = 30,
) -> dict[str, Any]:
    """Drive a base to a world pose and report what the chosen mode achieved.

    Teleport writes the pose once, so it arrives exactly. Velocity servos toward
    it and arrives wherever the solver allows, which is the honest difference
    between placing a base and driving one: only the second can be blocked, and
    only the second can fail to arrive without anything being wrong.

    A Velocity request the target cannot honour is refused here rather than
    silently performed as a pose write. See
    :func:`~isaacsim.replicator.teleop.classify_locomotion_target`.

    Args:
        prim_path: Base prim to move.
        position: Target world position.
        orientation: Target world orientation in ``wxyz`` order. The current
            orientation is held when omitted.
        drive_mode: Requested drive mode.
        linear_speed: Speed cap for the Velocity servo, in stage linear units
            per second.
        angular_speed: Yaw-rate cap for the Velocity servo, in radians per
            second.
        position_tolerance: Required position accuracy for the Velocity servo.
        yaw_tolerance: Required yaw accuracy in radians.
        max_steps: Frames the Velocity servo is given to converge.
        settle_steps: Frames stepped after the move, before the pose is read.

    Returns:
        ``status`` of ``moved``, ``stalled``, or ``refused``; the resolved
        ``drive_mode`` and its ``drive_mode_report``; the ``commanded_distance``
        and the measured ``position_error`` and ``yaw_error``; the ``steps``
        taken; the ``start_pose`` and ``final_pose``; and the
        ``residual_speed`` the base was still carrying.

    Raises:
        RuntimeError: If the timeline is not playing, since a base is observed
            through its simulated body.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import move_base_to_pose_async

        >>> asyncio.ensure_future(
        ...     move_base_to_pose_async("/World/base", (1.0, 0.0, 0.1))
        ... )  # doctest: +NO_CHECK
    """
    if not app_utils.is_playing():
        raise RuntimeError("Moving a base is observed through its simulated body, so the timeline has to be playing")

    controller, ok, message, report = _resolve_drive_mode(prim_path, drive_mode)
    start_position, start_orientation = _read_world_pose(prim_path)
    target_position = np.asarray(position, dtype=np.float64).reshape(3)
    target_orientation = (
        start_orientation if orientation is None else np.asarray(orientation, dtype=np.float64).reshape(4)
    )
    result: dict[str, Any] = {
        "prim_path": prim_path,
        "drive_mode": report.get("effective"),
        "drive_mode_report": report,
        "commanded_distance": float(np.linalg.norm(target_position - start_position)),
        "start_pose": (
            tuple(float(value) for value in start_position),
            tuple(float(value) for value in start_orientation),
        ),
    }
    if not ok:
        return {
            **result,
            "status": "refused",
            "message": message,
            "steps": 0,
            "position_error": float("nan"),
            "yaw_error": float("nan"),
            "final_pose": result["start_pose"],
            "residual_speed": float("nan"),
        }

    effective = controller.effective_drive_mode
    steps = 0
    if effective is LocomotionDriveMode.TELEPORT:
        with teleop_backend_ctx():
            XformPrim(prim_path, reset_xform_op_properties=False).set_world_poses(
                positions=np.asarray([target_position], dtype=np.float64),
                orientations=np.asarray([target_orientation], dtype=np.float64),
            )
        for _ in range(max(0, int(settle_steps))):
            await app_utils.update_app_async(steps=1)
            steps += 1
    else:
        steps = await _servo_base_velocity_async(
            prim_path,
            target_position,
            target_orientation,
            linear_speed=linear_speed,
            angular_speed=angular_speed,
            position_tolerance=position_tolerance,
            yaw_tolerance=yaw_tolerance,
            max_steps=max_steps,
        )
        for _ in range(max(0, int(settle_steps))):
            await app_utils.update_app_async(steps=1)
            steps += 1

    final_position, final_orientation = _read_world_pose(prim_path)
    velocities = _read_velocities(prim_path)
    position_error = float(np.linalg.norm(final_position - target_position))
    yaw_error = (_yaw_from_quat(target_orientation) - _yaw_from_quat(final_orientation) + math.pi) % (
        2.0 * math.pi
    ) - math.pi
    return {
        **result,
        "status": "moved" if position_error <= position_tolerance and abs(yaw_error) <= yaw_tolerance else "stalled",
        "steps": steps,
        "position_error": position_error,
        "yaw_error": float(yaw_error),
        "final_pose": (
            tuple(float(value) for value in final_position),
            tuple(float(value) for value in final_orientation),
        ),
        "residual_speed": float("nan") if velocities is None else float(np.linalg.norm(velocities[0])),
    }


async def _servo_base_velocity_async(
    prim_path: str,
    target_position: np.ndarray,
    target_orientation: np.ndarray,
    *,
    linear_speed: float,
    angular_speed: float,
    position_tolerance: float,
    yaw_tolerance: float,
    max_steps: int,
) -> int:
    """Servo a dynamic base toward a world pose with commanded body velocities.

    Args:
        prim_path: Base prim to drive.
        target_position: Target world position.
        target_orientation: Target world ``wxyz`` orientation.
        linear_speed: Speed cap in stage linear units per second.
        angular_speed: Yaw-rate cap in radians per second.
        position_tolerance: Required position accuracy.
        yaw_tolerance: Required yaw accuracy in radians.
        max_steps: Frames the servo is given.

    Returns:
        Frames stepped.
    """
    rigid_prim = RigidPrim(prim_path, reset_xform_op_properties=False)
    target_yaw = _yaw_from_quat(target_orientation)
    linear_buffer = np.zeros((1, 3), dtype=np.float32)
    angular_buffer = np.zeros((1, 3), dtype=np.float32)
    steps = 0
    try:
        for _ in range(max(1, int(max_steps))):
            with teleop_backend_ctx():
                positions, orientations = rigid_prim.get_world_poses()
            current_position = np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
            current_orientation = np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0]
            error = target_position - current_position
            distance = float(np.linalg.norm(error))
            yaw_error = (target_yaw - _yaw_from_quat(current_orientation) + math.pi) % (2.0 * math.pi) - math.pi
            if distance <= position_tolerance and abs(yaw_error) <= yaw_tolerance:
                break
            linear_buffer[0, :] = 0.0
            if distance > position_tolerance:
                command = error * _VELOCITY_POSITION_GAIN
                speed = float(np.linalg.norm(command))
                floor = min(_VELOCITY_MIN_SPEED, linear_speed)
                if speed > linear_speed:
                    command = command * (linear_speed / speed)
                elif speed < floor:
                    command = error * (floor / distance)
                linear_buffer[0, :] = command
            angular_buffer[0, 2] = float(np.clip(yaw_error * _VELOCITY_YAW_GAIN, -angular_speed, angular_speed))
            with teleop_backend_ctx():
                rigid_prim.set_velocities(linear_velocities=linear_buffer, angular_velocities=angular_buffer)
            await app_utils.update_app_async(steps=1)
            steps += 1
    finally:
        with teleop_backend_ctx():
            rigid_prim.set_velocities(
                linear_velocities=np.zeros((1, 3), dtype=np.float32),
                angular_velocities=np.zeros((1, 3), dtype=np.float32),
            )
    return steps


def _gate_base_prim(inspection: Mapping[str, Any]) -> dict[str, Any]:
    """Check that the locomotion target is a prim worth pointing locomotion at.

    A missing prim, or a rigid body with nothing to stand on, makes every later
    reading meaningless, so this runs before anything is simulated.
    """
    target = inspection["target"]
    return {
        "prim_path": inspection["prim_path"],
        "kind": target["kind"],
        "articulation_root": inspection["articulation_root"],
        "drive_joint_names": list(inspection["drive_joint_names"]),
        "collider_count": inspection["collider_count"],
        "issues": list(inspection["issues"]),
        "passed": not inspection["issues"],
    }


def _gate_drive_modes(
    inspection: Mapping[str, Any], requested: LocomotionDriveMode, report: Mapping[str, Any], message: str
) -> dict[str, Any]:
    """Check that the requested drive mode is one this base can honour.

    This is the gate that catches a caller recording physics-dependent data from
    a pose write. It reports the validity statement for the mode that will
    actually run, and names the wheel joints it is deliberately not driving.
    """
    effective = report.get("effective")
    return {
        "requested": requested.value,
        "effective": effective,
        "honored": report.get("honored"),
        "available_drive_modes": list(report.get("available_drive_modes", ())),
        "validity": LOCOMOTION_MODE_VALIDITY.get(effective, {}),
        "wheel_actuation": {
            "candidate_joints": list(inspection["drive_joint_names"]),
            "driven_by_teleop": False,
            "note": (
                "Teleop repositions a base and does not actuate its wheels. Traversal dynamics - slip, "
                "suspension, wheel-ground interaction - are covered by "
                "isaacsim.replicator.experimental.mobility_gen."
            ),
        },
        "message": message,
        "passed": bool(report.get("honored")),
    }


async def _gate_ground_contact(prim_path: str, steps: int, tolerance: float, rest_speed: float) -> dict[str, Any]:
    """Check that the base is resting on something and has stopped moving.

    A base still falling when the run starts contaminates every pose recorded
    after it, and a base with no ground under it never stops.
    """
    start_position, _ = _read_world_pose(prim_path)
    lowest = float(start_position[2])
    for _ in range(max(1, int(steps))):
        await app_utils.update_app_async(steps=1)
        lowest = min(lowest, float(_read_world_pose(prim_path)[0][2]))
    end_position, _ = _read_world_pose(prim_path)
    velocities = _read_velocities(prim_path)
    speed = 0.0 if velocities is None else float(np.linalg.norm(velocities[0]))
    drop = float(start_position[2] - end_position[2])
    return {
        "steps": int(steps),
        "vertical_drop": drop,
        "lowest_z": lowest,
        "final_z": float(end_position[2]),
        "rest_speed": speed,
        "tolerance": float(tolerance),
        "rest_speed_tolerance": float(rest_speed),
        "passed": abs(drop) <= tolerance and speed <= rest_speed,
    }


async def _gate_teleport_reset(prim_path: str, distance: float, residual_speed: float) -> dict[str, Any]:
    """Check what a teleport does to a base that is already moving, and to what it is bolted to.

    Two failures hide here and only a push before the teleport separates them. A
    pose write that preserved momentum would leave the base flying away from the
    pose just recorded for it. And a base with something physically jointed to it
    cannot be teleported at all: the write moves one body, the constraint yanks
    it back, and the base comes out spinning faster than it went in. Teleport the
    wrapper prim above the rig instead, which moves the whole subtree.
    """
    start_position, start_orientation = _read_world_pose(prim_path)
    velocities = _read_velocities(prim_path)
    if velocities is None:
        return {
            "checked": False,
            "reason": f"'{prim_path}' is not a rigid body, so it carries no velocity a teleport could preserve",
            "passed": True,
        }

    pushed = np.asarray([[2.0, 0.0, 0.0]], dtype=np.float32)
    spun = np.asarray([[0.0, 0.0, 2.0]], dtype=np.float32)
    with teleop_backend_ctx():
        RigidPrim(prim_path, reset_xform_op_properties=False).set_velocities(
            linear_velocities=pushed, angular_velocities=spun
        )
    await app_utils.update_app_async(steps=1)
    before = _read_velocities(prim_path)
    before_speed = 0.0 if before is None else float(np.linalg.norm(before[0]))
    before_spin = 0.0 if before is None else float(np.linalg.norm(before[1]))
    if before_speed <= residual_speed:
        return {
            "checked": False,
            "reason": (
                f"'{prim_path}' did not accept a commanded velocity, so a teleport has no momentum to carry "
                "into the pose it writes"
            ),
            "speed_before": before_speed,
            "passed": True,
        }

    target = start_position + _ground_forward(start_orientation) * distance
    with teleop_backend_ctx():
        XformPrim(prim_path, reset_xform_op_properties=False).set_world_poses(
            positions=np.asarray([target], dtype=np.float64),
            orientations=np.asarray([start_orientation], dtype=np.float64),
        )
    await app_utils.update_app_async(steps=1)
    after = _read_velocities(prim_path)
    after_speed = 0.0 if after is None else float(np.linalg.norm(after[0]))
    after_spin = 0.0 if after is None else float(np.linalg.norm(after[1]))
    landed, _ = _read_world_pose(prim_path)
    momentum_retained = after_speed / before_speed if before_speed > 0.0 else 0.0
    # A body left alone comes out of a pose write at rest. Coming out spinning
    # harder than it went in takes an external constraint, which means something
    # is jointed to this base and the write left it behind.
    constraint_reaction = after_spin > before_spin + residual_speed
    return {
        "checked": True,
        "distance": float(distance),
        "speed_before": before_speed,
        "speed_after": after_speed,
        "momentum_retained": momentum_retained,
        "spin_before": before_spin,
        "spin_after": after_spin,
        "constraint_reaction": constraint_reaction,
        "placement_error": float(np.linalg.norm(landed - target)),
        "residual_speed_tolerance": float(residual_speed),
        "passed": (after_speed <= max(residual_speed, 0.25 * before_speed)) and not constraint_reaction,
    }


async def _gate_pose_feedback(prim_path: str, distance: float, tolerance: float) -> dict[str, Any]:
    """Check that the base reports where it actually is, through both read paths.

    Physics writes back to authored USD only when the stage is configured for
    it. Where the two disagree, only the simulated read is the pose, and a
    caller logging the other one records a constant.
    """
    start_position, start_orientation = _read_world_pose(prim_path)
    target = start_position + _ground_forward(start_orientation) * distance
    with teleop_backend_ctx():
        XformPrim(prim_path, reset_xform_op_properties=False).set_world_poses(
            positions=np.asarray([target], dtype=np.float64),
            orientations=np.asarray([start_orientation], dtype=np.float64),
        )
    for _ in range(5):
        await app_utils.update_app_async(steps=1)

    simulated, _ = _read_world_pose(prim_path)
    with teleop_backend_ctx():
        authored_positions, _ = XformPrim(prim_path).get_world_poses()
    authored = np.asarray(authored_positions.numpy(), dtype=np.float64).reshape(-1, 3)[0]
    disagreement = float(np.linalg.norm(simulated - authored))
    observed = float(np.linalg.norm(simulated - start_position))
    return {
        "distance": float(distance),
        "simulated": tuple(float(value) for value in simulated),
        "authored": tuple(float(value) for value in authored),
        "read_paths_agree": disagreement <= tolerance,
        "disagreement": disagreement,
        "observed_displacement": observed,
        "command_error": float(np.linalg.norm(simulated - target)),
        "tolerance": float(tolerance),
        "passed": observed > 0.5 * abs(float(distance)),
    }


async def _gate_payload_follows(
    prim_path: str,
    payloads: Sequence[str],
    effective: LocomotionDriveMode,
    distance: float,
    tolerance: float,
    linear_speed: float,
) -> dict[str, Any]:
    """Check that everything the base is supposed to carry actually travels with it.

    This is the composition gate, and it is the one that separates the two modes
    in practice. Teleport moves a USD subtree, so a parented payload rides along.
    Velocity moves one body, so a payload follows only through a physics joint
    and a merely parented one is left exactly where it was.
    """
    if not payloads:
        return {"checked": False, "reason": "no payload prims were declared", "payloads": {}, "passed": True}

    base_start, base_orientation = _read_world_pose(prim_path)
    payload_start = {path: _read_world_pose(path)[0] for path in payloads}
    target = base_start + _ground_forward(base_orientation) * distance
    await move_base_to_pose_async(
        prim_path,
        target,
        drive_mode=effective,
        linear_speed=linear_speed,
        position_tolerance=max(1.0e-3, 0.05 * abs(distance)),
    )

    base_travel_vector = _read_world_pose(prim_path)[0] - base_start
    base_travel = float(np.linalg.norm(base_travel_vector))
    results: dict[str, Any] = {}
    for path in payloads:
        travel = _read_world_pose(path)[0] - payload_start[path]
        if base_travel <= 1e-9:
            results[path] = {
                "displacement": tuple(float(value) for value in travel),
                "transfer_ratio": float("nan"),
                "lag": float("nan"),
                "followed": False,
            }
            continue
        # The lag is the vector residual, which is what a rigid attachment has to
        # keep small. A magnitude ratio alone would pass a payload that travelled
        # the right distance in the wrong direction.
        lag = float(np.linalg.norm(travel - base_travel_vector)) / base_travel
        results[path] = {
            "displacement": tuple(float(value) for value in travel),
            "transfer_ratio": float(np.linalg.norm(travel)) / base_travel,
            "lag": lag,
            "followed": bool(lag <= tolerance),
        }
    return {
        "checked": True,
        "drive_mode": effective.value,
        "base_travel": base_travel,
        "tolerance": float(tolerance),
        "payloads": results,
        "passed": bool(base_travel > 1e-9 and all(entry["followed"] for entry in results.values())),
    }


async def verify_mobile_base_async(
    prim_path: str,
    *,
    drive_mode: LocomotionDriveMode | str = LocomotionDriveMode.AUTO,
    payloads: Sequence[str] = (),
    settle_steps: int = _DEFAULT_SETTLE_STEPS,
    settle_tolerance: float = _DEFAULT_SETTLE_TOLERANCE,
    rest_speed: float = _DEFAULT_REST_SPEED,
    probe_distance: float = _DEFAULT_PROBE_DISTANCE,
    residual_speed: float = _DEFAULT_RESIDUAL_SPEED,
    feedback_tolerance: float = _DEFAULT_FEEDBACK_TOLERANCE,
    payload_tolerance: float = _DEFAULT_PAYLOAD_TOLERANCE,
    linear_speed: float = 1.0,
) -> dict[str, Any]:
    """Run the mobile-base readiness gates and report every result.

    The gates run cheapest first and none of them stops the others, because a
    report naming one failure hides the rest and a base usually fails for one
    reason with visible consequences in several places. The order is which
    failure is most upstream, so the first failing gate names the problem to fix.

    ``base_prim`` and ``drive_modes`` read the stage. ``ground_contact``,
    ``teleport_reset``, ``pose_feedback``, and ``payload_follows`` need the
    timeline playing and each moves the base, so the base is returned to the pose
    it started at and left there.

    Args:
        prim_path: Prim locomotion would be pointed at.
        drive_mode: Drive mode the caller intends to use. A mode the base cannot
            honour fails ``drive_modes`` instead of being substituted.
        payloads: Prims the base is expected to carry, such as an arm's base link
            or a floating gripper's rigid root. Each one's displacement is
            measured against the base's.
        settle_steps: Frames the base is released for in ``ground_contact``.
        settle_tolerance: How far the base may sink over that hold.
        rest_speed: Speed below which the settled base counts as at rest.
        probe_distance: Displacement used by the gates that have to move the base.
        residual_speed: Velocity the base may still carry one frame after a
            teleport.
        feedback_tolerance: Agreement required between the authored transform and
            the simulated body.
        payload_tolerance: How far a payload may lag the base, as a fraction of
            the base's own displacement.
        linear_speed: Speed cap used when a payload probe drives the base.

    Returns:
        ``passed`` for the base as a whole, ``failed_gates`` in
        :data:`MOBILE_BASE_GATES` order, ``inspection`` from
        :func:`inspect_mobile_base`, and a ``gates`` mapping with the numbers
        behind every verdict.

    Raises:
        RuntimeError: If the timeline is not playing, since four of the gates
            observe simulated bodies.

    Example:

    .. code-block:: python

        >>> import asyncio
        >>> from isaacsim.replicator.teleop import verify_mobile_base_async

        >>> report = asyncio.ensure_future(
        ...     verify_mobile_base_async("/World/base", payloads=["/World/rig/arm/base_link"])
        ... )  # doctest: +NO_CHECK
    """
    if not app_utils.is_playing():
        raise RuntimeError("Mobile-base verification observes simulated bodies, so the timeline has to be playing")

    requested = LocomotionDriveMode(drive_mode)
    inspection = inspect_mobile_base(prim_path)
    _controller, _valid, message, report = _resolve_drive_mode(prim_path, requested)
    effective = LocomotionDriveMode(report["effective"]) if report.get("effective") else LocomotionDriveMode.TELEPORT

    gates: dict[str, Any] = {
        "base_prim": _gate_base_prim(inspection),
        "drive_modes": _gate_drive_modes(inspection, requested, report, message),
    }
    if gates["base_prim"]["passed"]:
        stage = stage_utils.get_current_stage()
        home_position, home_orientation = _read_world_pose(prim_path)
        try:
            gates["ground_contact"] = await _gate_ground_contact(prim_path, settle_steps, settle_tolerance, rest_speed)
            await _restore_base_pose_async(prim_path, home_position, home_orientation)
            gates["teleport_reset"] = await _gate_teleport_reset(prim_path, probe_distance, residual_speed)
            await _restore_base_pose_async(prim_path, home_position, home_orientation)
            gates["pose_feedback"] = await _gate_pose_feedback(prim_path, probe_distance, feedback_tolerance)
            await _restore_base_pose_async(prim_path, home_position, home_orientation)
            gates["payload_follows"] = await _gate_payload_follows(
                prim_path, list(payloads), effective, probe_distance, payload_tolerance, linear_speed
            )
        finally:
            # A stopped or replaced stage no longer owns the simulated pose.
            if app_utils.is_playing() and stage_utils.get_current_stage() == stage:
                await _restore_base_pose_async(prim_path, home_position, home_orientation)
    else:
        skipped = {"checked": False, "reason": "the base prim gate failed, so nothing was simulated", "passed": False}
        for name in ("ground_contact", "teleport_reset", "pose_feedback", "payload_follows"):
            gates[name] = dict(skipped)

    failed = [name for name in MOBILE_BASE_GATES if not gates[name]["passed"]]
    return {
        "prim_path": prim_path,
        "passed": not failed,
        "failed_gates": failed,
        "inspection": inspection,
        "gates": gates,
    }


async def _restore_base_pose_async(prim_path: str, position: np.ndarray, orientation: np.ndarray) -> None:
    """Return the base to a recorded pose so the next gate starts where the last one did.

    Args:
        prim_path: Base prim to restore.
        position: World position recorded before the gates ran.
        orientation: World ``wxyz`` orientation recorded with it.
    """
    with teleop_backend_ctx():
        XformPrim(prim_path, reset_xform_op_properties=False).set_world_poses(
            positions=np.asarray([position], dtype=np.float64),
            orientations=np.asarray([orientation], dtype=np.float64),
        )
    for _ in range(10):
        await app_utils.update_app_async(steps=1)
