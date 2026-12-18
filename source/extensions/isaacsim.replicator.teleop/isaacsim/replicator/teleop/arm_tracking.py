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

r"""Live arm tracking verdicts for the IK panel.

The teleop runtime classifies a scripted arm move into one of
:data:`~isaacsim.replicator.teleop.ARM_MOVE_STATUSES` and reports the evidence
behind it in a ``diagnostics`` mapping. This module makes the same verdict
available to an interactive panel, where a teleoperator's hand moves
continuously and the scripted path's settle hold does not exist.

The evidence and the verdict are produced by the runtime's own functions rather
than re-derived here. A second copy of the singular-value floor, the joint-limit
margin, the envelope test, or the priority order between verdicts would be free
to drift from the one the scripted path reports, and a panel that disagreed with
the runtime about which of two arms was at fault would be worse than a panel
that said nothing. What this module adds is the part that is genuinely different
live: when a verdict may be trusted.

Three of the four failure verdicts are properties of the present instant and
need no hold. ``unreachable`` compares a target position against a measured
workspace envelope. ``singular`` reads the minimum singular value of the
end-effector Jacobian at the current posture. ``limited`` reads which controlled
joints sit against a limit. ``untracked`` is the one that needs time: a
differential IK step covers a fraction of the remaining error, so an error
sampled while the target is moving measures lag, and lag is indistinguishable
from a genuine failure to arrive. That verdict is therefore withheld until the
target has been held still long enough for the residual's direction to mean
something, and reported as :data:`ARM_STATUS_UNKNOWN` until then. ``tracked`` is
safe instantaneously because the ambiguity is one-sided: a small error means
the tool is on target whatever it did to get there, and only a large error is
open to two readings.

A verdict is committed only after several consecutive evaluations agree on it,
and the numbers in the evidence are rounded to a display precision, so a stable
situation produces a stable line rather than a label that churns.

"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from isaacsim.replicator.teleop import (
    ARM_MOVE_STATUSES,
    IKValidationResult,
    RobotIKController,
    measure_arm_manipulability,
    measure_arm_workspace,
)
from isaacsim.replicator.teleop._controller_offsets import offset_target_position
from isaacsim.replicator.teleop.controllers._utils import (
    quat_mul_xyzw,
    read_arm_joint_limits,
    rotation_offset_quat_xyzw,
)
from isaacsim.replicator.teleop.scripted_arm import (
    _DEFAULT_ENVELOPE_DRIFT_TOLERANCE,
    _DEFAULT_JOINT_LIMIT_MARGIN,
    _DEFAULT_SINGULAR_VALUE_FLOOR,
    _classify_arm_move,
    _read_joints_at_limit,
    _read_self_collisions_enabled,
    _residual_trend,
    _test_target_against_envelope,
)

# Shown in place of a verdict the panel cannot support from what it can observe
# live. It is deliberately not a member of `ARM_MOVE_STATUSES`: it names the
# absence of a verdict rather than a sixth kind of failure.
ARM_STATUS_UNKNOWN = "unknown"

# Every verdict the live panel can display, in the runtime's own order with the
# refusal appended. A display driven by this shows a new runtime verdict as soon
# as the runtime reports one.
LIVE_ARM_STATUSES = (*ARM_MOVE_STATUSES, ARM_STATUS_UNKNOWN)

# Tolerances a live arm counts as on target within. These are the defaults
# :func:`~isaacsim.replicator.teleop.move_arms_to_targets_async` judges a
# scripted move by, so ``tracked`` means the same thing in the panel as it does
# in a report.
DEFAULT_POSITION_TOLERANCE = 0.01
DEFAULT_ORIENTATION_TOLERANCE = math.radians(5.0)

# App frames between evaluations. At 60 fps this samples at 5 Hz, which is fast
# enough to follow an operator and slow enough to read.
_EVALUATION_STRIDE = 12

# Evaluations kept in the rolling window the held-target test and the residual
# trend are read from. Five samples at the stride above span 48 frames, over the
# floor below which the runtime refuses to report a residual direction.
_TREND_WINDOW_SAMPLES = 5

# Consecutive evaluations that have to agree before a verdict is displayed. A
# differential solver crosses a tolerance repeatedly on the way to a target, so
# a bare threshold would flicker.
_VERDICT_AGREEMENT_SAMPLES = 3

# Joint configurations sampled for the envelope the ``unreachable`` verdict needs.
# Matches what the scripted setup measures, and costs tens of milliseconds once
# per Play rather than anything per frame.
_WORKSPACE_SAMPLES = 4096

# Decimal places the evidence line quantises to. Rounding is what stops a
# millimetre of solver dither from rewriting a label that has not changed.
_DISPLAY_DECIMALS = 3


def classify_live_arm(
    *,
    tracked: bool,
    envelope_check: Mapping[str, Any] | None,
    min_singular_value: float,
    singular_value_floor: float,
    joints_at_limit: Sequence[Mapping[str, Any]],
    residual_trend: str,
) -> str:
    """Choose the verdict a live panel can support from one instant's evidence.

    This is the runtime's own classifier plus exactly one gate. The priority
    order between verdicts, and in particular the separation of an out-of-reach
    target from an arm that failed to arrive, is inherited rather than restated,
    so the panel cannot come to a different conclusion than a scripted report
    would on the same evidence.

    The gate covers ``untracked``, which is the only verdict that needs time. A
    differential IK step covers a fraction of the remaining error, so an error
    sampled while the target is still moving measures lag, and lag looks exactly
    like a failure to arrive. Without a residual direction to separate them the
    verdict is withheld as :data:`ARM_STATUS_UNKNOWN`.

    Args:
        tracked: Whether both errors are inside their tolerances.
        envelope_check: Result of testing the target against the measured
            envelope, or None when there is no envelope. An ``inside`` of None
            means the test could not answer, which is not the same as the target
            being inside.
        min_singular_value: Smallest singular value of the end-effector Jacobian
            at the current posture, or ``nan`` when it could not be read.
        singular_value_floor: Value below which the posture counts as degenerate.
        joints_at_limit: Controlled joints sitting against a limit.
        residual_trend: ``decaying``, ``plateaued``, or ``unknown`` for a hold
            too short to read a direction from.

    Returns:
        One of :data:`LIVE_ARM_STATUSES`.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop.arm_tracking import classify_live_arm

        >>> classify_live_arm(
        ...     tracked=False,
        ...     envelope_check={"inside": True, "reason": None},
        ...     min_singular_value=0.048,
        ...     singular_value_floor=1e-3,
        ...     joints_at_limit=[],
        ...     residual_trend="plateaued",
        ... )
        'untracked'
    """
    status = _classify_arm_move(
        tracked=tracked,
        envelope_check=envelope_check,
        min_singular_value=min_singular_value,
        singular_value_floor=singular_value_floor,
        joints_at_limit=joints_at_limit,
    )
    if status == "untracked" and residual_trend == "unknown":
        return ARM_STATUS_UNKNOWN
    return status


@dataclass(frozen=True)
class ArmStatusReading:
    """One live verdict with the evidence behind it.

    Args:
        status: One of :data:`LIVE_ARM_STATUSES`.
        evidence: One-line summary naming the number the verdict rests on.
        diagnostics: Full evidence mapping, shaped like the ``diagnostics`` a
            scripted move report carries.
    """

    status: str
    evidence: str
    diagnostics: Mapping[str, Any] = field(default_factory=dict)


def format_arm_evidence(status: str, diagnostics: Mapping[str, Any]) -> str:
    r"""Summarise the evidence behind one verdict in a single line.

    Every line names a number the user can act on rather than restating the
    verdict: the target's distance against the envelope bound it failed, the
    minimum singular value against its floor, which joint is pinned and where,
    or the residual and its direction.

    Args:
        status: One of :data:`LIVE_ARM_STATUSES`.
        diagnostics: Evidence mapping, as carried by :class:`ArmStatusReading`.

    Returns:
        Evidence line, empty for a status with no evidence recorded.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop.arm_tracking import format_arm_evidence

        >>> format_arm_evidence("singular", {"min_singular_value": 0.0, "singular_value_floor": 1e-3})
        'min singular value 0.00000, under the 0.00100 floor'
    """
    position_error = diagnostics.get("position_error")
    envelope = diagnostics.get("envelope") or {}

    if status == "tracked":
        return f"on target to {_round(position_error)} m and " f"{_degrees(diagnostics.get('orientation_error'))} deg"

    if status == "unreachable":
        reason = envelope.get("reason") or "outside the measured envelope"
        return (
            f"target {_round(envelope.get('base_distance'))} m from the base is {reason} "
            f"({_round(envelope.get('reach_min'))}-{_round(envelope.get('reach_max'))} m); move the target"
        )

    if status == "singular":
        return (
            f"min singular value {_round(diagnostics.get('min_singular_value'), 5)}, "
            f"under the {_round(diagnostics.get('singular_value_floor'), 5)} floor"
        )

    if status == "limited":
        return f"{_describe_pinned_joints(diagnostics.get('joints_at_limit') or [])}{_reach_caveat(envelope)}"

    if status == "untracked":
        return (
            f"solved and commanded, tool {_round(position_error)} m short; residual "
            f"{diagnostics.get('residual_trend', 'unknown')} over "
            f"{diagnostics.get('residual_hold_steps', 0)} frames"
            f"{_untracked_advice(diagnostics.get('residual_trend'))}{_reach_caveat(envelope)}"
        )

    return f"{diagnostics.get('unknown_reason', 'not yet classified')}{_reach_caveat(envelope)}"


def format_arm_diagnostics(diagnostics: Mapping[str, Any]) -> str:
    """Lay the whole evidence mapping out for a tooltip.

    ``solver_reachable`` appears here labelled for what it is. It is the
    backend's command-validity flag. It is evidence about the solver, not proof
    that the target is reachable or the robot reached it.

    Args:
        diagnostics: Evidence mapping, as carried by :class:`ArmStatusReading`.

    Returns:
        Multi-line summary, empty when there is no evidence to show.

    Example:

    .. code-block:: python

        >>> from isaacsim.replicator.teleop.arm_tracking import format_arm_diagnostics

        >>> format_arm_diagnostics({"solver_reachable": True})  # doctest: +NO_CHECK
    """
    if not diagnostics:
        return ""
    envelope = diagnostics.get("envelope") or {}
    pinned = diagnostics.get("joints_at_limit") or []
    lines = [
        f"Position error: {_round(diagnostics.get('position_error'))} m "
        f"(tolerance {_round(diagnostics.get('position_tolerance'))} m)",
        f"Orientation error: {_degrees(diagnostics.get('orientation_error'))} deg "
        f"(tolerance {_degrees(diagnostics.get('orientation_tolerance'))} deg)",
        f"Min singular value: {_round(diagnostics.get('min_singular_value'), 5)} "
        f"(floor {_round(diagnostics.get('singular_value_floor'), 5)})",
        f"Joints at limit: {_describe_pinned_joints(pinned) if pinned else 'none'}",
        f"Self-collisions enabled: {diagnostics.get('self_collisions_enabled')}",
        f"Reach test: inside={envelope.get('inside')} reason={envelope.get('reason')}",
        f"Base moved since measured: {_round(diagnostics.get('base_moved_since_measured'))} m",
        f"Residual trend: {diagnostics.get('residual_trend', 'unknown')} "
        f"over {diagnostics.get('residual_hold_steps', 0)} frames",
        f"Target held: {diagnostics.get('target_held')}",
        "Solver flag (solver_reachable): "
        f"{diagnostics.get('solver_reachable')} - command validity, so it is evidence and not a verdict",
    ]
    return "\n".join(lines)


class LiveArmDiagnostics:
    """Classify one arm's live tracking from the runtime's own evidence.

    Attach on Play, feed one commanded target per app frame, and read back the
    verdict to display. Evaluation is throttled and the verdict is latched, so
    calling :meth:`sample` every frame is cheap and the reading it returns is
    stable enough to put on a label.

    Args:
        controller: Controller driving the arm.
        side: Controller side this instance classifies.
        position_tolerance: Position accuracy ``tracked`` requires, in meters.
        orientation_tolerance: Orientation accuracy ``tracked`` requires, in radians.
        workspace_samples: Joint configurations sampled for the envelope.
        evaluation_stride: App frames between evaluations.
    """

    def __init__(
        self,
        controller: RobotIKController,
        side: str,
        *,
        position_tolerance: float = DEFAULT_POSITION_TOLERANCE,
        orientation_tolerance: float = DEFAULT_ORIENTATION_TOLERANCE,
        workspace_samples: int = _WORKSPACE_SAMPLES,
        evaluation_stride: int = _EVALUATION_STRIDE,
    ) -> None:
        self._controller = controller
        self._side = side
        self._position_tolerance = float(position_tolerance)
        self._orientation_tolerance = float(orientation_tolerance)
        self._workspace_samples = int(workspace_samples)
        self._evaluation_stride = max(1, int(evaluation_stride))

        self._context: dict[str, Any] | None = None
        self._robot: Articulation | None = None
        self._ee_link: RigidPrim | None = None
        self._ee_rotation_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._envelope: dict[str, Any] | None = None
        self._envelope_issue: str = ""
        self._frame_index = 0
        self._window: deque[tuple[tuple[float, float, float], float]] = deque(maxlen=_TREND_WINDOW_SAMPLES)
        self._target_orientations: deque[tuple[float, ...] | None] = deque(maxlen=_TREND_WINDOW_SAMPLES)
        self._agreement: deque[ArmStatusReading] = deque(maxlen=_VERDICT_AGREEMENT_SAMPLES)
        self._committed = ArmStatusReading(ARM_STATUS_UNKNOWN, "waiting for a target")
        self._revision = 0
        self._has_target = False
        self._attachment_workspace_key: tuple[Any, ...] | None = None
        self._workspace_cache_key: tuple[Any, ...] | None = None
        self._workspace_cache: dict[str, Any] | None = None

    @property
    def is_attached(self) -> bool:
        """Whether the arm's stage-bound resources have been resolved.

        Returns:
            True once :meth:`attach` has succeeded.
        """
        return self._context is not None

    @property
    def envelope(self) -> Mapping[str, Any] | None:
        """Return the measured workspace envelope, or None if there is none yet.

        Returns:
            Envelope from :func:`~isaacsim.replicator.teleop.measure_arm_workspace`,
            or None while it has not been measured or could not be.
        """
        return self._envelope

    @property
    def revision(self) -> int:
        """Return the committed-reading revision."""
        return self._revision

    def attach(self, validation: IKValidationResult, ee_link_name: str, ee_rotation_offset: Sequence[float]) -> bool:
        """Bind to a validated arm so it can be classified.

        The workspace envelope the ``unreachable`` verdict needs is measured
        lazily on the first evaluation the simulation can supply it, because the
        articulation's joint limits and Jacobian are only readable once physics
        is running.

        Args:
            validation: Result of :meth:`RobotIKController.validate` for this side.
            ee_link_name: End-effector link the panel selected.
            ee_rotation_offset: Local end-effector rotation offset in degrees,
                in the panel's ``X``, ``Y``, ``Z`` order.

        Returns:
            Whether the arm's stage-bound resources resolved.
        """
        if not validation.valid or not validation.articulation_path or not ee_link_name:
            self.detach()
            return False
        try:
            stage = stage_utils.get_current_stage()
            robot = Articulation(validation.articulation_path)
            ee_link_index = int(robot.get_link_indices(ee_link_name).numpy().item())
            # Physics writes the simulated body pose, which `RigidPrim` reads.
            # `XformPrim` reads authored USD and would report the spawn pose.
            ee_link = RigidPrim(str(robot.link_paths[0][ee_link_index]), reset_xform_op_properties=False)
        except (AssertionError, IndexError, RuntimeError, ValueError):
            self.detach()
            return False

        try:
            limits = tuple(
                tuple(float(value) for value in bound)
                for bound in read_arm_joint_limits(robot, np.asarray(validation.arm_dof_indices))
            )
        except RuntimeError:
            # Without readable limits the cached envelope cannot be proven current, so never match it.
            limits = (object(),)
        workspace_key = (
            stage.GetRootLayer().identifier,
            validation.articulation_path,
            ee_link_name,
            tuple(float(value) for value in ee_rotation_offset),
            tuple(validation.arm_dof_names),
            tuple(validation.arm_dof_indices),
            limits,
        )
        self.suspend()
        if workspace_key != self._workspace_cache_key:
            self._workspace_cache_key = workspace_key
            self._workspace_cache = None
        self._attachment_workspace_key = workspace_key
        self._robot = robot
        self._ee_link = ee_link
        self._ee_rotation_offset = tuple(float(value) for value in ee_rotation_offset)
        self._envelope = self._workspace_cache
        # The runtime's measurement and classification helpers all read one
        # opaque context. Adapting panel state into that shape is what lets the
        # panel call them instead of re-deriving what they report.
        self._context = {
            "active_sides": (self._side,),
            "assignments": {self._side: validation.articulation_path},
            "controller": self._controller,
            "specs": {self._side: {"end_effector": {"link_name": ee_link_name}}},
            "validation": {self._side: validation},
            "robots": {self._side: robot},
            "ee_links": {self._side: ee_link},
            "ee_link_indices": {self._side: ee_link_index},
            "ee_rotation_offsets": {self._side: self._ee_rotation_offset},
            "workspace": {},
            "workspace_issues": {},
        }
        return True

    def detach(self) -> None:
        """Release stage-bound resources and forget every measurement."""
        self._workspace_cache_key = None
        self._workspace_cache = None
        self.suspend()

    def suspend(self) -> None:
        """Release stage-bound resources while retaining a compatible workspace measurement."""
        self._context = None
        self._robot = None
        self._ee_link = None
        self._envelope = None
        self._envelope_issue = ""
        self._attachment_workspace_key = None
        self.reset()

    def reset(self) -> None:
        """Forget the rolling window and the latched verdict."""
        self._frame_index = 0
        self._window.clear()
        self._target_orientations.clear()
        self._agreement.clear()
        self._committed = ArmStatusReading(ARM_STATUS_UNKNOWN, "waiting for a target")
        self._has_target = False
        self._revision += 1

    def sample(
        self,
        target_position: Sequence[float] | None,
        target_orientation_xyzw: Sequence[float] | None,
    ) -> ArmStatusReading:
        """Advance one app frame and return the verdict to display.

        Args:
            target_position: Incoming world target position, before the
                controller's target position offset, or None when no target is
                being sent.
            target_orientation_xyzw: Commanded target orientation in ``xyzw``
                order, before the panel's end-effector rotation offset. Pass
                None for a position-only target.

        Returns:
            The latched reading, which only changes once several consecutive
            evaluations agree on a new verdict.

        Example:

        .. code-block:: python

            >>> diagnostics.sample((0.3, 0.2, 0.4), (0.0, 0.0, 0.0, 1.0))  # doctest: +NO_CHECK
        """
        if self._context is None:
            return self._committed
        if target_position is None:
            if self._has_target:
                self.reset()
            return self._committed

        self._has_target = True
        self._frame_index += 1
        if self._frame_index % self._evaluation_stride:
            return self._committed

        reading = self._evaluate(target_position, target_orientation_xyzw)
        if reading is None:
            return self._committed

        self._agreement.append(reading)
        agreed = len(self._agreement) == self._agreement.maxlen and all(
            entry.status == reading.status for entry in self._agreement
        )
        if agreed:
            self._committed = reading
            self._revision += 1
        return self._committed

    def _evaluate(
        self,
        target_position: Sequence[float],
        target_orientation_xyzw: Sequence[float] | None,
    ) -> ArmStatusReading | None:
        """Gather the evidence for one evaluation and classify it.

        Args:
            target_position: Incoming world target position, before the
                controller's target position offset.
            target_orientation_xyzw: Commanded target orientation in ``xyzw``
                order, or None.

        Returns:
            The reading for this instant, or None when the simulation cannot be
            read at all and there is nothing to classify.
        """
        measured = self._read_end_effector_pose()
        if measured is None:
            return None
        measured_position, measured_orientation = measured

        offset = self._controller.get_target_position_offset(self._side)
        target = np.asarray(
            offset_target_position(target_position, target_orientation_xyzw, offset), dtype=np.float64
        ).reshape(3)
        position_error = float(np.linalg.norm(measured_position - target))
        orientation_error = self._orientation_error(measured_orientation, target_orientation_xyzw)

        self._ensure_envelope()
        self._window.append((tuple(float(value) for value in target), position_error))
        self._target_orientations.append(
            tuple(float(value) for value in target_orientation_xyzw) if target_orientation_xyzw is not None else None
        )
        hold_steps = self._evaluation_stride * (len(self._window) - 1)
        target_held = self._is_target_held()
        trend = _residual_trend([error for _target, error in self._window], hold_steps) if target_held else "unknown"

        min_singular_value = measure_arm_manipulability(self._context)[self._side]
        joints_at_limit = _read_joints_at_limit(self._context, self._side, _DEFAULT_JOINT_LIMIT_MARGIN)
        envelope_check = _test_target_against_envelope(
            self._context, self._side, self._envelope, target, _DEFAULT_ENVELOPE_DRIFT_TOLERANCE
        ) or {"inside": None, "reason": self._envelope_issue or "not measured"}

        tracked = position_error <= self._position_tolerance and orientation_error <= self._orientation_tolerance
        status = classify_live_arm(
            tracked=tracked,
            envelope_check=envelope_check,
            min_singular_value=min_singular_value,
            singular_value_floor=_DEFAULT_SINGULAR_VALUE_FLOOR,
            joints_at_limit=joints_at_limit,
            residual_trend=trend,
        )
        unknown_reason = ""
        if status == ARM_STATUS_UNKNOWN:
            unknown_reason = (
                f"tool {_round(position_error)} m from a moving target; hold the target still to classify"
                if not target_held
                else f"tool {_round(position_error)} m from the target; settling"
            )

        diagnostics = {
            "solver_reachable": bool(self._controller.is_reachable(self._side)),
            "position_error": position_error,
            "position_tolerance": self._position_tolerance,
            "orientation_error": orientation_error,
            "orientation_tolerance": self._orientation_tolerance,
            "min_singular_value": min_singular_value,
            "singular_value_floor": _DEFAULT_SINGULAR_VALUE_FLOOR,
            "joints_at_limit": joints_at_limit,
            "joint_limit_margin": _DEFAULT_JOINT_LIMIT_MARGIN,
            "self_collisions_enabled": _read_self_collisions_enabled(self._context, self._side),
            "envelope": envelope_check,
            "base_moved_since_measured": envelope_check.get("base_drift"),
            "residual_trace": [error for _target, error in self._window],
            "residual_trend": trend,
            "residual_hold_steps": hold_steps,
            "target_held": target_held,
            "unknown_reason": unknown_reason,
        }
        return ArmStatusReading(status, format_arm_evidence(status, diagnostics), diagnostics)

    def _ensure_envelope(self) -> None:
        """Measure the workspace envelope once the simulation can supply it.

        A measurement needs the articulation's simulated joint limits and its
        Jacobian, so it is retried while those are unreadable and recorded once
        it either succeeds or fails for a reason that will not change.
        """
        if self._context is None or self._envelope is not None or self._envelope_issue:
            return
        if self._robot is None or not self._robot.is_physics_tensor_entity_valid():
            return
        try:
            self._envelope = measure_arm_workspace(self._context, samples=self._workspace_samples)[self._side]
            if self._attachment_workspace_key is not None:
                self._workspace_cache_key = self._attachment_workspace_key
                self._workspace_cache = self._envelope
        except (AssertionError, RuntimeError, ValueError) as exc:
            self._envelope_issue = str(exc)
            self._context["workspace_issues"][self._side] = self._envelope_issue

    def _is_target_held(self) -> bool:
        """Report whether the commanded target has stayed put across the window.

        A residual only separates an arm still converging from one that has
        stopped short while the target it is chasing is not itself moving.
        Position and orientation must both remain within the tolerances used to
        judge tracking. Rotating a target in place still asks the arm to move.

        Returns:
            Whether the window is full and every target in it sits within the
            position and orientation tolerances of the oldest.
        """
        if len(self._window) < self._window.maxlen or len(self._target_orientations) < self._target_orientations.maxlen:
            return False
        first_orientation = self._target_orientations[0]
        for orientation in self._target_orientations:
            if first_orientation is None or orientation is None:
                if first_orientation != orientation:
                    return False
            else:
                dot = float(np.clip(abs(np.dot(first_orientation, orientation)), 0.0, 1.0))
                if 2.0 * math.acos(dot) > self._orientation_tolerance:
                    return False
        first = np.asarray(self._window[0][0], dtype=np.float64)
        return all(
            float(np.linalg.norm(np.asarray(target, dtype=np.float64) - first)) <= self._position_tolerance
            for target, _error in self._window
        )

    def _read_end_effector_pose(self) -> tuple[np.ndarray, np.ndarray] | None:
        """Read the simulated end-effector link pose.

        Returns:
            World position and ``wxyz`` orientation of the link, or None while
            the simulation cannot be read.
        """
        if self._ee_link is None:
            return None
        try:
            positions, orientations = self._ee_link.get_world_poses()
        except (AssertionError, RuntimeError):
            return None
        return (
            np.asarray(positions.numpy(), dtype=np.float64).reshape(-1, 3)[0],
            np.asarray(orientations.numpy(), dtype=np.float64).reshape(-1, 4)[0],
        )

    def _orientation_error(
        self,
        measured_wxyz: np.ndarray,
        target_orientation_xyzw: Sequence[float] | None,
    ) -> float:
        """Return how far the link is from the orientation it was commanded to.

        ``RobotIKController.update_targets`` drives the link to
        ``q_target * q_offset``, so the offset has to be composed on before the
        commanded orientation is comparable with a measured link orientation.

        Args:
            measured_wxyz: Measured link orientation in ``wxyz`` order.
            target_orientation_xyzw: Commanded target orientation in ``xyzw``
                order, or None for a position-only target.

        Returns:
            Angular distance in radians, zero for a position-only target since
            no orientation was asked for.
        """
        if target_orientation_xyzw is None:
            return 0.0
        offset = rotation_offset_quat_xyzw(*self._ee_rotation_offset)
        x, y, z, w = quat_mul_xyzw(tuple(float(value) for value in target_orientation_xyzw), offset)
        dot = abs(float(np.dot(measured_wxyz, np.asarray([w, x, y, z], dtype=np.float64))))
        return 2.0 * math.acos(float(np.clip(dot, -1.0, 1.0)))


def _round(value: Any, decimals: int = _DISPLAY_DECIMALS) -> str:
    """Format one number at the display precision.

    Args:
        value: Number to format, or None when it was not measured.
        decimals: Decimal places to keep.

    Returns:
        Formatted number, or a dash for a value that is missing or not a number.
    """
    if value is None:
        return "-"
    number = float(value)
    return "-" if math.isnan(number) else f"{number:.{decimals}f}"


def _degrees(radians: Any) -> str:
    """Format an angle given in radians as degrees at the display precision.

    Args:
        radians: Angle in radians, or None when it was not measured.

    Returns:
        Formatted angle in degrees, or a dash for a missing value.
    """
    return "-" if radians is None else _round(math.degrees(float(radians)), 1)


def _describe_pinned_joints(joints: Sequence[Mapping[str, Any]]) -> str:
    """Name the joints sitting against a limit, with the bound one of them hit.

    Args:
        joints: Entries as reported in ``diagnostics.joints_at_limit``.

    Returns:
        Description of the pinned joints, empty when none are.
    """
    if not joints:
        return ""
    first = joints[0]
    position = float(first.get("position", 0.0))
    bound = min(
        (float(first.get("lower", 0.0)), float(first.get("upper", 0.0))),
        key=lambda limit: abs(position - limit),
    )
    text = f"{first.get('joint', '?')} at {_round(position)} against its {_round(bound)} limit"
    if len(joints) > 1:
        text += f", and {len(joints) - 1} more"
    return text


def _untracked_advice(trend: Any) -> str:
    """Turn a residual direction into the next thing to try.

    A decaying reading is not a promise of arrival. It is measured over one
    window, and an arm caught in a limit cycle around a pose it cannot hold
    produces a falling residual on every downswing, so the reading is reported
    with the hold it came from and the action is to keep holding rather than to
    wait a stated length of time.

    Args:
        trend: Value of ``diagnostics.residual_trend``.

    Returns:
        Short suffix naming the action, empty when the trend supports none.
    """
    if trend == "decaying":
        return "; keep holding, it may still arrive"
    if trend == "plateaued":
        return "; the target frame or the rotation offset is the usual cause"
    return ""


def _reach_caveat(envelope: Mapping[str, Any]) -> str:
    """Note that a verdict was reached without a usable reach test.

    Without one, ``unreachable`` cannot be reported at all, so any other verdict
    is incomplete rather than wrong, and saying so is the difference between a
    verdict and a guess.

    Args:
        envelope: Value of ``diagnostics.envelope``.

    Returns:
        Short suffix, empty when the reach test answered.
    """
    return "" if envelope.get("inside") is not None else "; reach test unavailable"
