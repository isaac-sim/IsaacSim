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

"""Target and quaternion helpers shared across teleop controllers.

Kept NumPy-local: teleop runs these on batch-size-1 inputs (often per IK iteration)
"""

from __future__ import annotations

import math
from functools import lru_cache
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from isaacsim.core.experimental.prims import Articulation

import isaacsim.core.experimental.utils.transform as transform_utils
import numpy as np
import warp as wp

DEFAULT_ROTATION_OFFSET_DEG = 0

FLOATING_BASE_MESSAGE = (
    "Jacobian-based IK requires a fixed-base articulation, and {context} reports a floating base. "
    "A floating base prepends six root columns to the Jacobian and shifts its link rows, which this "
    "solver does not account for, so it would command wrong joints. Apply the articulation root to a "
    "fixed joint anchoring the base to the world, or drive this robot with the floating controllers."
)


class FloatingBaseArticulationError(RuntimeError):
    """Raised when an articulation Jacobian has the floating-base layout."""


def slice_ee_jacobian(
    jacobians: np.ndarray,
    num_dofs: int,
    ee_link_index: int,
    arm_dof_indices: np.ndarray,
) -> np.ndarray:
    """Slice the controlled-arm columns out of an articulation Jacobian.

    ``Articulation.get_jacobian_matrices`` returns ``(N, num_links - 1, 6, num_dofs)``
    for a fixed base and ``(N, num_links, 6, num_dofs + 6)`` for a floating base.
    The column count is what tells the two apart, and it is the only signal that
    does so: a world-anchoring joint in USD leaves the base floating unless the
    articulation root is applied to that joint.

    Args:
        jacobians: Jacobian matrices read from the articulation.
        num_dofs: Number of articulation DOFs.
        ee_link_index: Link index of the end-effector link.
        arm_dof_indices: Articulation DOF indices of the controlled arm joints.

    Returns:
        End-effector Jacobian restricted to the controlled arm DOFs, shape
        ``(N, 6, arm_dofs)``.

    Raises:
        FloatingBaseArticulationError: If the Jacobian has the floating-base layout.
    """
    if jacobians.shape[-1] != num_dofs:
        raise FloatingBaseArticulationError(
            FLOATING_BASE_MESSAGE.format(context=f"a Jacobian of {jacobians.shape[-1]} columns for {num_dofs} DOFs")
        )
    return jacobians[:, ee_link_index - 1][..., arm_dof_indices]


def quat_mul_wxyz(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """Hamilton product of batched quaternions in ``wxyz`` convention.

    Args:
        a: Value for a.
        b: Value for b.

    Returns:
        The requested value.
    """
    w1, x1, y1, z1 = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
    w2, x2, y2, z2 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    ww = (z1 + x1) * (x2 + y2)
    yy = (w1 - y1) * (w2 + z2)
    zz = (w1 + y1) * (w2 - z2)
    xx = ww + yy + zz
    qq = 0.5 * (xx + (z1 - x1) * (x2 - y2))
    w = qq - ww + (z1 - y1) * (y2 - z2)
    x = qq - xx + (x1 + w1) * (x2 + w2)
    y = qq - yy + (w1 - x1) * (y2 + z2)
    z = qq - zz + (z1 + y1) * (w2 - x2)
    return np.stack([w, x, y, z], axis=-1)


def quat_conjugate_wxyz(q: np.ndarray) -> np.ndarray:
    """Quaternion conjugate for batched ``wxyz`` arrays.

    Args:
        q: Value for q.

    Returns:
        The requested value.
    """
    return np.concatenate((q[:, :1], -q[:, 1:]), axis=-1)


def quat_error_wxyz(goal_wxyz: np.ndarray, current_wxyz: np.ndarray) -> np.ndarray:
    """Shortest world-frame rotation vector in radians for batched ``wxyz`` quaternions.

    Args:
        goal_wxyz: Value for goal wxyz.
        current_wxyz: Value for current wxyz.

    Returns:
        The requested value.
    """
    q_err = quat_mul_wxyz(goal_wxyz, quat_conjugate_wxyz(current_wxyz))
    norm = np.linalg.norm(q_err, axis=-1, keepdims=True)
    if not np.all(np.isfinite(norm)) or np.any(norm < 1e-12):
        raise ValueError("IK orientations must be finite, nonzero quaternions")
    q_err = q_err / norm
    # At exactly pi, choose a deterministic axis so q and -q remain equivalent.
    axis = np.argmax(np.abs(q_err[:, 1:]), axis=-1)
    tie_sign = q_err[np.arange(len(q_err)), axis + 1]
    flip = (q_err[:, 0] < 0) | ((np.abs(q_err[:, 0]) < 1e-15) & (tie_sign < 0))
    q_err = np.where(flip[:, None], -q_err, q_err)
    vector_norm = np.linalg.norm(q_err[:, 1:], axis=-1, keepdims=True)
    angle = 2.0 * np.arctan2(vector_norm, np.abs(q_err[:, :1]))
    factor = np.divide(angle, vector_norm, out=np.full_like(vector_norm, 2.0), where=vector_norm > 1e-12)
    return q_err[:, 1:] * factor


def xyzw_to_wxyz(q: tuple[float, float, float, float]) -> np.ndarray:
    """Convert an ``xyzw`` tuple to a batched ``wxyz`` array.

    Args:
        q: Value for q.

    Returns:
        The requested value.
    """
    return np.array([[q[3], q[0], q[1], q[2]]], dtype=np.float64)


def quat_mul_xyzw(
    a: tuple[float, float, float, float], b: tuple[float, float, float, float]
) -> tuple[float, float, float, float]:
    """Hamilton product for scalar-last quaternions.

    Args:
        a: Value for a.
        b: Value for b.

    Returns:
        The requested value.
    """
    ax, ay, az, aw = float(a[0]), float(a[1]), float(a[2]), float(a[3])
    bx, by, bz, bw = float(b[0]), float(b[1]), float(b[2]), float(b[3])
    x = aw * bx + ax * bw + ay * bz - az * by
    y = aw * by - ax * bz + ay * bw + az * bx
    z = aw * bz + ax * by - ay * bx + az * bw
    w = aw * bw - ax * bx - ay * by - az * bz
    return (x, y, z, w)


@lru_cache(maxsize=128)
def rotation_offset_quat_xyzw(
    x_deg: float = 0.0,
    y_deg: float = 0.0,
    z_deg: float = 0.0,
) -> tuple[float, float, float, float]:
    """Quaternion for local-frame XYZ rotation offsets in degrees.

    Offsets compose in local ``X -> Y -> Z`` order (``qx * qy * qz``) so each
    dropdown reads independently against the viewport gizmo.

    Args:
        x_deg: Value for x deg.
        y_deg: Value for y deg.
        z_deg: Value for z deg.

    Returns:
        The requested value.
    """

    def _axis_quat(axis_idx: int, deg: float) -> tuple[float, float, float, float]:
        half = 0.5 * math.radians(float(deg))
        s = math.sin(half)
        c = math.cos(half)
        q = [0.0, 0.0, 0.0, c]
        q[axis_idx] = s
        return (q[0], q[1], q[2], q[3])

    q = quat_mul_xyzw(quat_mul_xyzw(_axis_quat(0, x_deg), _axis_quat(1, y_deg)), _axis_quat(2, z_deg))
    n = math.sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
    if n > 0.0:
        return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)
    return q


def rotation_matrix_to_intrinsic_xyz_degrees(matrix: np.ndarray) -> tuple[float, float, float]:
    """Decompose a column-vector rotation matrix into intrinsic X, Y, Z degrees.

    Inverse of :func:`rotation_offset_quat_xyzw`: the matrix is ``Rx @ Ry @ Rz``, so
    ``R[0, 2] = sin(y)``. This stays NumPy-local like the rest of the module and is
    deliberately tied to that function's composition order rather than to a generic
    Euler decomposition. At gimbal lock the free terms are folded into X.

    Args:
        matrix: 3x3 (or larger, upper-left block used) rotation matrix.

    Returns:
        Intrinsic X, Y, and Z angles in degrees.
    """
    values = np.asarray(matrix, dtype=np.float64)
    beta = math.asin(float(np.clip(values[0, 2], -1.0, 1.0)))
    if abs(math.cos(beta)) > 1e-8:
        alpha = math.atan2(-values[1, 2], values[2, 2])
        gamma = math.atan2(-values[0, 1], values[0, 0])
    else:
        alpha = math.atan2(values[2, 1], values[1, 1])
        gamma = 0.0
    return (math.degrees(alpha), math.degrees(beta), math.degrees(gamma))


def ema_blend(
    previous: np.ndarray | None,
    current: np.ndarray,
    filter_strength: float,
    *,
    normalize: bool = False,
) -> np.ndarray:
    """Blend a new sample into an EMA state.

    Args:
        previous: Value for previous.
        current: Value for current.
        filter_strength: Value for filter strength.
        normalize: Value for normalize.

    Returns:
        The requested value.
    """
    # Nominal settings are capped at 0.99 before time scaling. A short physics
    # step can legitimately produce a retention factor closer to one.
    alpha = 1.0 - np.clip(filter_strength, 0.0, 1.0)
    if previous is None:
        blended = np.array(current, dtype=np.float64, copy=True)
    else:
        if normalize:
            current = np.where(np.sum(previous * current, axis=-1, keepdims=True) < 0, -current, current)
        blended = previous + alpha * (current - previous)

    if not normalize:
        return blended

    norm = np.linalg.norm(blended, axis=-1, keepdims=True)
    return np.divide(blended, norm, out=np.array(current, dtype=np.float64, copy=True), where=norm > 1e-8)


def read_arm_joint_limits(robot: Articulation, indices: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Read actual controlled-DOF limits; unavailable or invalid limits are errors."""
    try:
        lower, upper = (np.asarray(value.numpy(), dtype=np.float64).reshape(-1) for value in robot.get_dof_limits())
        lower, upper = lower[indices], upper[indices]
    except (AssertionError, RuntimeError, TypeError, ValueError, IndexError) as exc:
        raise RuntimeError("Cannot read controlled joint limits from the articulation") from exc
    if np.any(np.isnan(lower)) or np.any(np.isnan(upper)) or np.any(lower > upper):
        raise RuntimeError("Articulation reported invalid controlled joint limits")
    return lower, upper


def validate_solver_parameter(value: float, name: str, *, minimum: float = 0.0) -> float:
    """Validate finite solver tuning before storing or applying it."""
    value = float(value)
    if not np.isfinite(value) or value < minimum:
        raise ValueError(f"{name} must be finite and at least {minimum}")
    return value


def clip_joint_targets(
    target: np.ndarray, current: np.ndarray, lower: np.ndarray, upper: np.ndarray, max_step: float
) -> np.ndarray:
    """Enforce actual joint bounds and the per-call joint-step cap together."""
    if not np.all(np.isfinite(target)):
        raise RuntimeError("IK produced non-finite joint targets")
    if max_step > 0.0:
        lower = np.maximum(lower, current - max_step)
        upper = np.minimum(upper, current + max_step)
    if np.any(lower > upper):
        raise RuntimeError("Joint limits and maximum step have no feasible intersection")
    return np.clip(target, lower, upper)


def read_link_origin_jacobian(
    robot: Articulation,
    ee_link_index: int,
    arm_dof_indices: np.ndarray,
    orientation_wxyz: np.ndarray,
    *,
    com_offset: np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Read a PhysX Jacobian at the link origin instead of its center of mass.

    PhysX linear rows describe COM velocity, while IK targets use the link's
    prim-frame origin. For the world-space origin-to-COM vector r,
    v_origin = v_com + r cross omega. Cache only the local COM offset; its
    world direction changes with the measured link orientation every frame.
    """
    jacobian = slice_ee_jacobian(
        robot.get_jacobian_matrices().numpy(), robot.num_dofs, ee_link_index, arm_dof_indices
    ).copy()
    if com_offset is None:
        com_offset = robot.get_link_coms(link_indices=[ee_link_index])[0].numpy().reshape(-1, 3).copy()
    rotation = transform_utils.quaternion_to_rotation_matrix(
        np.asarray(orientation_wxyz, dtype=np.float64).reshape(-1, 4), dtype=wp.float64, device="cpu"
    ).numpy()
    offset_world = np.einsum("nij,nj->ni", rotation, com_offset)
    jacobian[:, :3, :] += np.cross(offset_world[:, :, None], jacobian[:, 3:, :], axisa=1, axisb=1, axisc=1)
    return jacobian, com_offset
