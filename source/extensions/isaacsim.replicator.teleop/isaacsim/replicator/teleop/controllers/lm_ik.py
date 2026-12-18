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

"""Bounded nonlinear Levenberg-Marquardt IK using authored-chain forward kinematics.

Each trial evaluates a new end-effector pose and Jacobian without writing joint
state to the simulation. Only residual-reducing trials are accepted. The final
command respects both the actual joint limits and the per-call step limit.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from typing import TYPE_CHECKING

import carb
import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp
from isaacsim.core.experimental.prims import Articulation, RigidPrim

from ._utils import (
    FloatingBaseArticulationError,
    ema_blend,
    quat_error_wxyz,
    read_arm_joint_limits,
    read_link_origin_jacobian,
    validate_solver_parameter,
    xyzw_to_wxyz,
)
from .timing import IKTiming, resolve_control_dt

if TYPE_CHECKING:
    from ..arm_workspace import ArmKinematics

# World position, world rotation matrix, and linear-first geometric Jacobian,
# with joint columns in the same order as the controlled articulation DOFs.
ForwardKinematics = Callable[[np.ndarray], tuple[np.ndarray, np.ndarray, np.ndarray]]
_MODEL_POSITION_TOLERANCE = 1e-3
_MODEL_ANGLE_TOLERANCE = 1e-3


def _linearize_pose_error(error: np.ndarray, geometric_jacobian: np.ndarray) -> np.ndarray:
    """Linearize a world-frame position/rotation-vector IK residual.

    The angular Jacobian needs the inverse right Jacobian of the rotation log;
    using the geometric angular rows directly is only accurate near zero error.
    """
    vector = error[3:]
    angle = float(np.linalg.norm(vector))
    x, y, z = vector
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    coefficient = (
        1.0 / 12.0 + angle * angle / 720.0
        if angle < 1e-4
        else (1.0 - 0.5 * angle / np.tan(0.5 * angle)) / (angle * angle)
    )
    result = geometric_jacobian.copy()
    result[3:] = (np.eye(3) + 0.5 * cross + coefficient * (cross @ cross)) @ result[3:]
    return result


class LMIKController:
    """Per-arm nonlinear LM solver for fixed-base, authored kinematic chains.

    The chain is built lazily and checked against the live PhysX pose and
    Jacobian before it is used. A mismatch refuses the command. Unavailable
    joint limits never fall back to invented bounds. ``reachable`` is a legacy
    alias for command validity; ``converged`` separately describes the returned
    command's modeled pose error, not proof of global target feasibility.

    Args:
        timing: Smoothing time, joint-target speed limit, and PINK response in physical units.
        robot: Articulation supplying joint state, limits, and the measured Jacobian.
        ee_link: End-effector link supplying the measured world pose.
        ee_link_index: Link index for the fixed-base PhysX Jacobian.
        num_arm_dofs: Number of controlled DOFs; defaults to the first N indices.
        damping: Initial regularization strength; the normal equations use its square.
        max_iters: Maximum candidate evaluations per compute call, including rejected trials.
        convergence_threshold: Position tolerance in metres and rotation tolerance in radians.
        arm_dof_indices: Optional explicit controlled articulation DOF indices.
        scale: Nonnegative trial-step multiplier.
        forward_kinematics: Optional world-space kinematics callback for a custom model.
            Returns position, rotation matrix, and geometric Jacobian in controlled DOF order.
    """

    def __init__(
        self,
        robot: Articulation,
        ee_link: RigidPrim,
        ee_link_index: int,
        num_arm_dofs: int,
        damping: float = 1e-2,
        max_iters: int = 20,
        convergence_threshold: float = 1e-4,
        *,
        arm_dof_indices: Sequence[int] | None = None,
        timing: IKTiming | None = None,
        scale: float = 1.0,
        forward_kinematics: ForwardKinematics | None = None,
    ) -> None:
        self.timing = timing.copy() if timing is not None else IKTiming()
        if arm_dof_indices is None:
            arm_dof_indices = range(num_arm_dofs)
        if len(arm_dof_indices) != num_arm_dofs or len(arm_dof_indices) == 0:
            raise ValueError("num_arm_dofs must match a nonempty arm_dof_indices sequence")
        self._robot, self._ee_link = robot, ee_link
        self._ee_link_index = ee_link_index
        self._arm_dof_indices = np.asarray(arm_dof_indices, dtype=np.int64)
        if np.any(self._arm_dof_indices < 0) or len(set(self._arm_dof_indices)) != num_arm_dofs:
            raise ValueError("Controlled DOF indices must be distinct and nonnegative")
        self._num_arm_dofs = num_arm_dofs
        self.damping = damping
        self.scale = scale
        self._max_iters = max(1, int(max_iters))
        self._convergence_threshold = max(
            1e-8, validate_solver_parameter(convergence_threshold, "convergence threshold")
        )
        self._lo = self._hi = None
        self._ee_com_offset = None
        try:
            self._lo, self._hi = read_arm_joint_limits(robot, self._arm_dof_indices)
        except RuntimeError:
            # Configuration can precede Play. Retry on compute before commanding motion.
            pass
        self._forward_kinematics = forward_kinematics
        self._chain: ArmKinematics | None = None
        self._base_link: RigidPrim | None = None
        self._base_position = np.zeros(3)
        self._base_rotation = np.eye(3)
        self._chain_to_arm: np.ndarray | None = None
        self._arm_to_chain: np.ndarray | None = None
        self._raw_position = self._raw_orientation = None
        self._filtered_position = self._filtered_orientation = None
        self._reachable = False
        self._converged = False
        self._residual_norm = float("inf")
        self._iterations = 0
        self._last_error = ""

    @property
    def solution_valid(self) -> bool:
        """Whether the last call produced a finite, bounded command."""
        return self._reachable

    @property
    def reachable(self) -> bool:
        """Legacy alias for solution_valid; does not establish target feasibility."""
        return self.solution_valid

    @property
    def converged(self) -> bool:
        """Whether the returned command meets both modeled pose tolerances."""
        return self._converged

    @property
    def residual_norm(self) -> float:
        """Combined modeled residual at the returned command, after all clipping."""
        return self._residual_norm

    @property
    def iterations(self) -> int:
        """Candidate evaluations used by the last call."""
        return self._iterations

    @property
    def damping(self) -> float:
        """Initial LM damping; updated values apply to the next solve."""
        return self._damping

    @damping.setter
    def damping(self, value: float) -> None:
        self._damping = max(1e-6, validate_solver_parameter(value, "damping"))

    @property
    def scale(self) -> float:
        """Trial-step multiplier, independent of damping and joint-step limits."""
        return self._scale

    @scale.setter
    def scale(self, value: float) -> None:
        self._scale = validate_solver_parameter(value, "scale")

    def set_target(self, position: tuple, orientation: tuple | None, *, dt: float | None = None) -> None:
        """Set a world-space target with an optional xyzw orientation."""
        filter_strength = self.timing.retention(dt)
        self._raw_position = np.asarray(position, dtype=np.float64).reshape(1, 3)
        self._raw_orientation = xyzw_to_wxyz(orientation) if orientation is not None else None
        self._filtered_position = ema_blend(self._filtered_position, self._raw_position, filter_strength)
        self._filtered_orientation = (
            ema_blend(self._filtered_orientation, self._raw_orientation, filter_strength, normalize=True)
            if self._raw_orientation is not None
            else None
        )

    def compute(self, *, dt: float | None = None) -> np.ndarray | None:
        """Solve on the kinematic model and return only the bounded final joint command.

        Args:
            dt: Physics timestep in seconds; omitted values use the active physics scene.
        """
        self._reachable = self._converged = False
        dt = resolve_control_dt(dt)
        max_step = self.timing.max_joint_speed * dt
        self._iterations = 0
        self._residual_norm = float("inf")
        if self._filtered_position is None:
            return None
        try:
            initial = self._robot.get_dof_positions().numpy()[0, self._arm_dof_indices].astype(np.float64)
            position, orientation = (value.numpy() for value in self._ee_link.get_world_poses())
            jacobian, self._ee_com_offset = read_link_origin_jacobian(
                self._robot, self._ee_link_index, self._arm_dof_indices, orientation, com_offset=self._ee_com_offset
            )
            physical_jacobian = jacobian[0]
            if not all(
                np.all(np.isfinite(v))
                for v in (initial, position, orientation, physical_jacobian, self._filtered_position)
            ):
                raise RuntimeError("Non-finite joint state, target, or measured kinematics")
            if self._lo is None:
                self._lo, self._hi = read_arm_joint_limits(self._robot, self._arm_dof_indices)
            if self._forward_kinematics is None:
                self._prepare_chain()
            evaluate = self._forward_kinematics or self._evaluate_chain
            measured_position, measured_rotation, measured_jacobian = evaluate(initial)
            modeled_quat = (
                transform_utils.rotation_matrix_to_quaternion(measured_rotation, dtype=wp.float64, device="cpu")
                .numpy()
                .reshape(1, 4)
            )
            position_disagreement = float(np.linalg.norm(measured_position - position.reshape(3)))
            angle_disagreement = float(np.linalg.norm(quat_error_wxyz(modeled_quat, orientation.reshape(1, 4))))
            jacobian_disagreement = float(np.max(np.abs(measured_jacobian - physical_jacobian)))
            if (
                position_disagreement > _MODEL_POSITION_TOLERANCE
                or angle_disagreement > _MODEL_ANGLE_TOLERANCE
                or not np.allclose(measured_jacobian, physical_jacobian, atol=5e-3, rtol=5e-3)
            ):
                raise RuntimeError(
                    "Authored-chain FK/Jacobian disagrees with PhysX; LM refuses this model "
                    f"(position={position_disagreement:.6g}m, angle={angle_disagreement:.6g}rad, "
                    f"Jacobian max difference={jacobian_disagreement:.6g})"
                )
            lower, upper = self._lo.copy(), self._hi.copy()
            if max_step > 0:
                lower = np.maximum(lower, initial - max_step)
                upper = np.minimum(upper, initial + max_step)
            if np.any(lower > upper):
                raise RuntimeError("Joint limits and maximum step have no feasible intersection")
            q = np.clip(initial, lower, upper)
            error, jacobian = self._evaluate_residual(q, evaluate)
            damping = self._damping**2
            multiplier = 2.0
            for iteration in range(self._max_iters):
                if self._is_converged(error):
                    break
                linear = _linearize_pose_error(error, jacobian)
                if self._filtered_orientation is None:
                    linear[3:] = 0.0
                delta = np.linalg.solve(linear.T @ linear + damping * np.eye(self._num_arm_dofs), linear.T @ error)
                candidate = np.clip(q + self._scale * delta, lower, upper)
                actual_delta = candidate - q
                if np.linalg.norm(actual_delta) < 1e-12:
                    break
                trial_error, trial_jacobian = self._evaluate_residual(candidate, evaluate)
                self._iterations = iteration + 1
                reduction = float(error @ error - trial_error @ trial_error)
                predicted = float(error @ error - (error - linear @ actual_delta) @ (error - linear @ actual_delta))
                if reduction > 0.0 and predicted > 0.0:
                    ratio = reduction / predicted
                    q, error, jacobian = candidate, trial_error, trial_jacobian
                    damping = max(1e-12, damping * max(1 / 3, 1 - (2 * ratio - 1) ** 3))
                    multiplier = 2.0
                else:
                    damping = min(1e12, damping * multiplier)
                    multiplier = min(1e6, multiplier * 2)
            self._residual_norm = float(np.linalg.norm(error))
            self._converged = self._is_converged(error)
            self._reachable = bool(np.all(np.isfinite(q)))
            self._last_error = ""
            return q if self._reachable else None
        except (FloatingBaseArticulationError, RuntimeError, AssertionError, ValueError, np.linalg.LinAlgError) as exc:
            message = str(exc)
            # Measured values in parentheses change every step; repeat only for a different failure.
            if message.split(" (", 1)[0] != self._last_error.split(" (", 1)[0]:
                carb.log_warn(f"[Teleop][IK][LM] {message}")
            self._last_error = message
            return None

    def reset(self) -> None:
        """Clear targets, diagnostics, and caches tied to a physics lifecycle."""
        self._lo = self._hi = None
        self._ee_com_offset = None
        self._chain = self._base_link = None
        self._last_error = ""
        self._raw_position = self._raw_orientation = None
        self._filtered_position = self._filtered_orientation = None
        self._reachable = self._converged = False
        self._residual_norm = float("inf")
        self._iterations = 0

    def _is_converged(self, error: np.ndarray) -> bool:
        return bool(
            np.linalg.norm(error[:3]) <= self._convergence_threshold
            and np.linalg.norm(error[3:]) <= self._convergence_threshold
        )

    def _evaluate_residual(self, q: np.ndarray, evaluate: ForwardKinematics) -> tuple[np.ndarray, np.ndarray]:
        position, rotation, jacobian = evaluate(q)
        if not all(np.all(np.isfinite(value)) for value in (position, rotation, jacobian)):
            raise RuntimeError("Non-finite kinematic model result")
        angular = np.zeros(3)
        if self._filtered_orientation is not None:
            quat = transform_utils.rotation_matrix_to_quaternion(rotation, dtype=wp.float64, device="cpu").numpy()
            angular = quat_error_wxyz(self._filtered_orientation, quat.reshape(1, 4))[0]
        return np.concatenate([self._filtered_position[0] - position, angular]), jacobian

    def _prepare_chain(self) -> None:
        if self._chain is None:
            from ..arm_workspace import build_arm_kinematics

            arm_names = [str(self._robot.dof_paths[0][i]).rsplit("/", 1)[-1] for i in self._arm_dof_indices]
            chain = build_arm_kinematics(
                self._robot.paths[0],
                str(self._ee_link.paths[0]),
                dof_limits={name: (float(lo), float(hi)) for name, lo, hi in zip(arm_names, self._lo, self._hi)},
            )
            if set(chain.dof_names) != set(arm_names) or len(chain.dof_names) != len(arm_names):
                raise RuntimeError("LM chain joints do not match the controlled articulation DOFs")
            self._chain_to_arm = np.asarray([arm_names.index(name) for name in chain.dof_names])
            self._arm_to_chain = np.argsort(self._chain_to_arm)
            self._base_link = RigidPrim(str(self._robot.link_paths[0][0]), reset_xform_op_properties=False)
            self._chain = chain
        positions, orientations = self._base_link.get_world_poses()
        self._base_position = positions.numpy().reshape(3)
        self._base_rotation = (
            transform_utils.quaternion_to_rotation_matrix(
                orientations.numpy().reshape(4), dtype=wp.float64, device="cpu"
            )
            .numpy()
            .reshape(3, 3)
        )

    def _evaluate_chain(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        positions, rotations, jacobians = self._chain.compute_poses_and_jacobians(q[self._chain_to_arm][None, :])
        jacobian = jacobians[0][:, self._arm_to_chain]
        world_jacobian = np.vstack((self._base_rotation @ jacobian[:3], self._base_rotation @ jacobian[3:]))
        return (
            self._base_position + self._base_rotation @ positions[0],
            self._base_rotation @ rotations[0],
            world_jacobian,
        )
