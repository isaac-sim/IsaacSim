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

"""Position-based IK controller - differential IK with multiple solver methods.

Computes joint position deltas from the full task-space error each frame
using one of several numerical methods (DLS, pseudoinverse, transpose, SVD).

Drop-in compatible with ``VelocityBasedIKController`` - matches the same
three-method interface::

    set_target(position, orientation)
    compute(*, dt=None) -> np.ndarray | None
    reset()
"""

from __future__ import annotations

from collections.abc import Sequence

import carb
import numpy as np
from isaacsim.core.experimental.prims import Articulation, RigidPrim

from ._utils import (
    FloatingBaseArticulationError,
    clip_joint_targets,
    ema_blend,
    quat_error_wxyz,
    read_arm_joint_limits,
    read_link_origin_jacobian,
    validate_solver_parameter,
    xyzw_to_wxyz,
)
from .timing import IKTiming, resolve_control_dt

# ---------------------------------------------------------------------------
# Differential IK math
# ---------------------------------------------------------------------------


def _differential_ik(
    jacobian_ee: np.ndarray,
    current_pos: np.ndarray,
    current_orient: np.ndarray,
    goal_pos: np.ndarray,
    goal_orient: np.ndarray | None = None,
    method: str = "damped-least-squares",
    scale: float = 1.0,
    damping: float = 0.05,
    min_singular_value: float = 1e-5,
) -> np.ndarray:
    """Compute delta-DOF positions via differential IK.

    Args:
        jacobian_ee: End-effector Jacobian (N, 6, arm_dofs).
        current_pos: Current EE position (N, 3).
        current_orient: Current EE orientation wxyz (N, 4).
        goal_pos: Goal EE position (N, 3).
        goal_orient: Goal EE orientation wxyz (N, 4), or None (position only).
        method: IK method name.
        scale: Step scale factor.
        damping: Damping factor for DLS.
        min_singular_value: Threshold for SVD method.

    Returns:
        The requested value.
    """
    if goal_orient is None:
        jacobian_ee = jacobian_ee[:, :3, :]
        error = (goal_pos - current_pos)[..., None]
    else:
        angular = quat_error_wxyz(goal_orient, current_orient)
        error = np.concatenate([goal_pos - current_pos, angular], axis=-1)[..., None]

    if method == "singular-value-decomposition":
        U, S, Vh = np.linalg.svd(jacobian_ee)
        # Filtered singular values are dropped rather than inverted. A degenerate
        # configuration puts exact zeros in `S`, and inverting the whole array
        # before selecting would divide by them.
        inv_s = np.divide(1.0, S, out=np.zeros_like(S), where=np.greater(S, min_singular_value))
        inv_s_diag = np.zeros((*inv_s.shape, inv_s.shape[-1]), dtype=inv_s.dtype)
        np.einsum("...ii->...i", inv_s_diag)[...] = inv_s
        K = inv_s.shape[-1]
        pseudoinverse = np.swapaxes(Vh, 1, 2)[:, :, :K] @ inv_s_diag @ np.swapaxes(U, 1, 2)[:, :K, :]
        return (scale * pseudoinverse @ error).squeeze(-1)
    elif method == "pseudoinverse":
        pseudoinverse = np.linalg.pinv(jacobian_ee)
        return (scale * pseudoinverse @ error).squeeze(-1)
    elif method == "transpose":
        transpose = np.swapaxes(jacobian_ee, 1, 2)
        return (scale * transpose @ error).squeeze(-1)
    elif method == "damped-least-squares":
        transpose = np.swapaxes(jacobian_ee, 1, 2)
        lmbda = np.eye(jacobian_ee.shape[1]) * (damping**2)
        try:
            return (scale * transpose @ np.linalg.solve(jacobian_ee @ transpose + lmbda, error)).squeeze(-1)
        except np.linalg.LinAlgError:
            return (scale * transpose @ error).squeeze(-1)
    else:
        raise ValueError(f"Unknown IK method: {method}")


# ---------------------------------------------------------------------------
# Per-arm IK solver
# ---------------------------------------------------------------------------


class PositionBasedIKController:
    """Per-arm position-based IK solver (Jacobian with multiple methods).

    Computes joint position deltas from the full task-space error each frame.
    Minimal interface - any alternative IK backend can be swapped in by
    matching these three methods::

        set_target(position, orientation)
        compute(*, dt=None) -> np.ndarray | None
        reset()

    Built-in safeguards for VR teleop:
    - **VR target filtering**: EMA low-pass filter on the raw VR target
      (``timing.smoothing_time`` in seconds; zero disables filtering).
    - **Joint-step clamp**: caps max joint change per step
      (``timing.max_joint_speed`` in radians/s or linear units/s).
    - **Manipulability check**: if the Jacobian's minimum singular value
      drops below ``min_manipulability``, the arm is near a singularity or
      workspace boundary - the solver freezes instead of shaking.
    - **Error-proportional scaling**: when EE-to-target distance exceeds
      ``error_scale_distance``, the step is scaled down proportionally so
      the arm slows to a stop at its reachable limit.

    The articulation must have a fixed base: the Jacobian is indexed for the
    fixed-base layout ``(num_links - 1, 6, num_dofs)``.

    Args:
        timing: Smoothing time, joint-target speed limit, and PINK response in physical units.
        robot: Value for robot.
        ee_link: Value for ee link.
        ee_link_index: Value for ee link index.
        num_arm_dofs: Number of controlled joints. Without explicit indices, controls the first N DOFs.
        arm_dof_indices: Optional articulation DOF indices of the controlled arm joints,
            in ascending order.
        method: Value for method.
        scale: Value for scale.
        damping: Value for damping.
        min_manipulability: Value for min manipulability.
        error_scale_distance: Value for error scale distance.

    Raises:
        ValueError: If ``arm_dof_indices`` is empty.
    """

    def __init__(
        self,
        robot: Articulation,
        ee_link: RigidPrim,
        ee_link_index: int,
        num_arm_dofs: int,
        method: str = "damped-least-squares",
        scale: float = 1.0,
        damping: float = 0.05,
        min_manipulability: float = 0.001,
        error_scale_distance: float = 0.5,
        *,
        arm_dof_indices: Sequence[int] | None = None,
        timing: IKTiming | None = None,
    ) -> None:
        self.timing = timing.copy() if timing is not None else IKTiming()
        if arm_dof_indices is None:
            arm_dof_indices = range(num_arm_dofs)
        if len(arm_dof_indices) != num_arm_dofs:
            raise ValueError("num_arm_dofs must match the number of arm_dof_indices")
        if len(arm_dof_indices) == 0:
            raise ValueError("arm_dof_indices must name at least one articulation DOF")
        self._robot = robot
        self._ee_link = ee_link
        self._ee_link_index = ee_link_index
        self._arm_dof_indices = np.asarray(arm_dof_indices, dtype=np.int64)
        self._num_arm_dofs = len(self._arm_dof_indices)
        self.method = method
        self.scale = scale
        self.damping = damping
        self._min_manipulability = max(0.0, min_manipulability)
        self._error_scale_distance = max(0.01, error_scale_distance)

        self._raw_position: np.ndarray | None = None
        self._raw_orientation: np.ndarray | None = None  # wxyz (1,4)
        self._filtered_position: np.ndarray | None = None
        self._filtered_orientation: np.ndarray | None = None
        self._reachable: bool = False
        self._joint_limits = None
        self._ee_com_offset = None
        self._read_error_reported = False
        self._floating_base_reported: bool = False

    @property
    def solution_valid(self) -> bool:
        """Whether the last call produced a finite, bounded joint command."""
        return self._reachable

    @property
    def reachable(self) -> bool:
        """Legacy command-validity flag; does not prove target reachability.

        Returns:
            The requested value.
        """
        return self._reachable

    @property
    def scale(self) -> float:
        """Differential joint-step scale, applied on the next call."""
        return self._scale

    @scale.setter
    def scale(self, value: float) -> None:
        self._scale = validate_solver_parameter(value, "scale")

    @property
    def damping(self) -> float:
        """DLS regularization strength; inactive for the other inversion methods."""
        return self._damping

    @damping.setter
    def damping(self, value: float) -> None:
        self._damping = max(1e-6, validate_solver_parameter(value, "damping"))

    @property
    def method(self) -> str:
        """Return the differential IK method name.

        Returns:
            The requested value.
        """
        return self._method

    @method.setter
    def method(self, value: str) -> None:
        """Set the differential IK method by name.

        Args:
            value: Value for value.
        """
        allowed = {
            "damped-least-squares",
            "pseudoinverse",
            "transpose",
            "singular-value-decomposition",
        }
        if value not in allowed:
            raise ValueError(f"Unknown IK method: {value}")
        self._method = value

    def set_target(
        self,
        position: tuple[float, float, float],
        orientation: tuple[float, float, float, float] | None,
        *,
        dt: float | None = None,
    ) -> None:
        """Set the 6DOF goal pose (sim coordinates, xyzw quaternion).

        Args:
            position: Value for position.
            orientation: Value for orientation.
            dt: Simulation time represented by this target update.
        """
        filter_strength = self.timing.retention(dt)
        self._raw_position = np.array([list(position)], dtype=np.float64)
        if orientation is not None:
            self._raw_orientation = xyzw_to_wxyz(orientation)
        else:
            self._raw_orientation = None

        self._filtered_position = ema_blend(
            self._filtered_position,
            self._raw_position,
            filter_strength,
        )
        self._filtered_orientation = (
            ema_blend(
                self._filtered_orientation,
                self._raw_orientation,
                filter_strength,
                normalize=True,
            )
            if self._raw_orientation is not None
            else None
        )

    def compute(self, *, dt: float | None = None) -> np.ndarray | None:
        """Compute one differential IK step.

        Args:
            dt: Physics timestep in seconds; omitted values use the active physics scene.

        Returns:
            The requested value.
        """
        self._reachable = False
        dt = resolve_control_dt(dt)
        max_step = self.timing.max_joint_speed * dt
        if self._filtered_position is None:
            return None

        try:
            current_dofs = self._robot.get_dof_positions().numpy()
            ee_pos_np, ee_orient_np = (arr.numpy() for arr in self._ee_link.get_world_poses())
            jacobian_ee, self._ee_com_offset = read_link_origin_jacobian(
                self._robot, self._ee_link_index, self._arm_dof_indices, ee_orient_np, com_offset=self._ee_com_offset
            )
            if self._joint_limits is None:
                self._joint_limits = read_arm_joint_limits(self._robot, self._arm_dof_indices)
        except FloatingBaseArticulationError as exc:
            self._report_floating_base(exc)
            return None
        except (AssertionError, RuntimeError) as exc:
            if not self._read_error_reported:
                carb.log_warn(f"[Teleop][IK] Cannot read solver state or joint limits: {exc}")
                self._read_error_reported = True
            return None

        if not all(
            np.all(np.isfinite(value))
            for value in (current_dofs, ee_pos_np, ee_orient_np, jacobian_ee, self._filtered_position)
        ):
            return None
        active_jacobian = jacobian_ee if self._filtered_orientation is not None else jacobian_ee[:, :3, :]
        # Soft manipulability scaling - reduce step near singularities
        singular_values = np.linalg.svd(active_jacobian[0], compute_uv=False)
        min_sv = float(singular_values[-1])
        if min_sv < self._min_manipulability:
            manip_scale = min_sv / self._min_manipulability
        else:
            manip_scale = 1.0

        # Error-proportional scaling - reduce step when target is far away
        pos_error = float(np.linalg.norm(self._filtered_position - ee_pos_np))
        if pos_error > self._error_scale_distance:
            error_scale = self._error_scale_distance / pos_error
        else:
            error_scale = 1.0

        combined_scale = self._scale * error_scale * manip_scale

        try:
            delta = _differential_ik(
                jacobian_ee=jacobian_ee,
                current_pos=ee_pos_np,
                current_orient=ee_orient_np,
                goal_pos=self._filtered_position,
                goal_orient=self._filtered_orientation,
                method=self._method,
                scale=combined_scale,
                damping=self._damping,
            )
        except (ValueError, np.linalg.LinAlgError) as exc:
            carb.log_warn(f"[Teleop][IK] Differential solve refused: {exc}")
            return None

        new_positions = current_dofs[:, self._arm_dof_indices] + delta

        try:
            command = clip_joint_targets(
                new_positions.squeeze(0),
                current_dofs[0, self._arm_dof_indices],
                *self._joint_limits,
                max_step,
            )
        except RuntimeError as exc:
            if not self._read_error_reported:
                carb.log_warn(f"[Teleop][IK] {exc}")
                self._read_error_reported = True
            return None
        self._reachable = True
        return command

    def reset(self) -> None:
        """Clear the target pose, filter state, and reachability flag."""
        self._raw_position = None
        self._raw_orientation = None
        self._filtered_position = None
        self._filtered_orientation = None
        self._joint_limits = None
        self._ee_com_offset = None
        self._read_error_reported = False
        self._reachable = False

    def _report_floating_base(self, error: FloatingBaseArticulationError) -> None:
        """Report a refused floating-base articulation once per solver.

        Args:
            error: The refusal raised while slicing the Jacobian.
        """
        self._reachable = False
        if self._floating_base_reported:
            return
        self._floating_base_reported = True
        carb.log_warn(f"[Teleop][IK] {error}")
