# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Convert and apply rigid transforms on CPU and CUDA arrays."""

from __future__ import annotations

from typing import Any

import numpy as np
import warp as wp
from isaacsim.common.profiling import ovpc

from .pose_arrays import _launch_pose_kernel, _read_pose, _write_pose
from .rotation import _as_real_array, _prepare_arrays, _read_vector

__all__ = ["pose_from_matrix", "pose_to_matrix", "transform_point"]


@wp.kernel
def _pose_to_matrix_kernel(
    positions: wp.array2d(dtype=Any),
    orientations: wp.array2d(dtype=Any),
    out: wp.array3d(dtype=wp.float64),
) -> None:
    """Write column-vector homogeneous transforms for each pose.

    Args:
        positions: Broadcast position rows.
        orientations: Broadcast XYZW quaternion rows.
        out: Destination homogeneous matrices.
    """
    i = wp.tid()
    p, q = _read_pose(positions, orientations, i)
    rotation = wp.quat_to_matrix(q)
    valid = wp.isfinite(p) and wp.isfinite(q)
    for row in range(4):
        for column in range(4):
            value = wp.float64(wp.nan)
            if valid:
                if row < 3 and column < 3:
                    value = rotation[row, column]
                elif row < 3:
                    value = p[row]
                elif column == 3:
                    value = wp.float64(1)
                else:
                    value = wp.float64(0)
            out[i, row, column] = value


@wp.kernel
def _pose_from_matrix_kernel(
    matrices: wp.array3d(dtype=Any),
    positions: wp.array2d(dtype=wp.float64),
    orientations: wp.array2d(dtype=wp.float64),
) -> None:
    """Extract poses from a batch of 4x4 matrices.

    Args:
        matrices: Homogeneous matrices with shape (N, 4, 4).
        positions: Destination translation rows.
        orientations: Destination quaternion rows.
    """
    i = wp.tid()
    rotation = wp.mat33d()
    for row in range(3):
        for column in range(3):
            rotation[row, column] = wp.float64(matrices[i, row, column])
    tolerance = wp.float64(1e-6)
    one = wp.float64(1)
    zero = wp.float64(0)
    gram = wp.transpose(rotation) * rotation
    valid = wp.isfinite(rotation) and wp.abs(wp.determinant(rotation) - one) <= tolerance
    for row in range(3):
        for column in range(3):
            identity = one if row == column else zero
            valid = valid and wp.abs(gram[row, column] - identity) <= tolerance
    for column in range(4):
        identity = one if column == 3 else zero
        valid = valid and wp.abs(wp.float64(matrices[i, 3, column]) - identity) <= tolerance
    p = wp.vec3d(wp.float64(matrices[i, 0, 3]), wp.float64(matrices[i, 1, 3]), wp.float64(matrices[i, 2, 3]))
    nan = wp.float64(wp.nan)
    q = wp.quat_from_matrix(rotation) if valid else wp.quatd(nan, nan, nan, nan)
    _write_pose(positions, orientations, i, p, q)


@wp.kernel
def _transform_point_kernel(
    positions: wp.array2d(dtype=Any),
    orientations: wp.array2d(dtype=Any),
    points: wp.array2d(dtype=Any),
    out: wp.array2d(dtype=wp.float64),
) -> None:
    """Transform points by broadcast rigid transforms.

    Args:
        positions: Translation rows.
        orientations: XYZW quaternion rows.
        points: Point rows in local coordinates.
        out: Destination point rows.
    """
    i = wp.tid()
    p, q = _read_pose(positions, orientations, i)
    result = p + wp.quat_rotate(q, _read_vector(points, i))
    if not wp.isfinite(result):
        nan = wp.float64(wp.nan)
        result = wp.vec3d(nan, nan, nan)
    for component in range(3):
        out[i, component] = result[component]


@ovpc.profile(name="transforms.pose_to_matrix", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def pose_to_matrix(position: list | np.ndarray | wp.array, orientation_xyzw: list | np.ndarray | wp.array) -> wp.array:
    """Convert poses to rigid homogeneous matrices acting on column vectors.

    Inputs share a device and single rows broadcast. Host inputs use CPU.
    Normalize nonzero quaternions and treat zero as identity.

    Args:
        position: Translation shaped (3,) or (N, 3).
        orientation_xyzw: XYZW rotation shaped (4,) or (N, 4).

    Returns:
        Float64 Warp matrices on the input device, shaped (4, 4) or (N, 4, 4)
        with translation in the last column. Invalid rows give NaN matrices.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Input shapes, devices, or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import pose_to_matrix

            >>> pose_to_matrix([1, 2, 3], [0, 0, 0, 1]).numpy()[:3, 3].tolist()
            [1.0, 2.0, 3.0]
    """
    operands, count, batched = _prepare_arrays((position, 3), (orientation_xyzw, 4))
    device = operands[0].device
    out = wp.empty((count, 4, 4), dtype=wp.float64, device=device)
    if count:
        wp.launch(_pose_to_matrix_kernel, dim=count, inputs=list(operands), outputs=[out], device=device)
    return out if batched else out.reshape((4, 4))


@ovpc.profile(name="transforms.pose_from_matrix", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def pose_from_matrix(matrix: list | np.ndarray | wp.array) -> tuple[wp.array, wp.array]:
    """Extract poses from rigid homogeneous matrices acting on column vectors.

    Matrix data with shear, scale, reflection, perspective, or nonfinite values
    produces NaN poses. Rigidity uses an absolute tolerance of 1e-6.

    Args:
        matrix: Matrix or batch shaped (4, 4) or (N, 4, 4). Host inputs use CPU.

    Returns:
        Float64 Warp positions and XYZW orientations on the input device.
        An explicit batch axis is retained.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape is invalid.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> from isaacsim.common.math import pose_from_matrix

            >>> position, orientation = pose_from_matrix(np.eye(4))
            >>> orientation.numpy().tolist()
            [0.0, 0.0, 0.0, 1.0]
    """
    values = _as_real_array(matrix)
    if values.ndim not in (2, 3) or values.shape[-2:] != (4, 4):
        raise ValueError("Expected matrix shape (4, 4) or (N, 4, 4).")
    batched = values.ndim == 3
    count = values.shape[0] if batched else 1
    matrices = values if batched else values.contiguous().reshape((1, 4, 4))
    return _launch_pose_kernel(_pose_from_matrix_kernel, [matrices], values.device, count, batched)


@ovpc.profile(name="transforms.transform_point", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def transform_point(
    position: list | np.ndarray | wp.array,
    orientation_xyzw: list | np.ndarray | wp.array,
    point: list | np.ndarray | wp.array,
) -> wp.array:
    """Rotate and translate local points into the parent frame.

    Inputs share a device and single rows broadcast. Host inputs use CPU.
    Normalize nonzero quaternions and treat zero as identity.

    Args:
        position: Translation shaped (3,) or (N, 3).
        orientation_xyzw: Rotation shaped (4,) or (N, 4).
        point: Local point shaped (3,) or (N, 3).

    Returns:
        Float64 Warp points on the input device. Invalid results produce NaN rows.
        An explicit batch axis is retained.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Input shapes, devices, or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import transform_point

            >>> transform_point([2, 0, 0], [0, 0, 0, 1], [1, 0, 0]).numpy().tolist()
            [3.0, 0.0, 0.0]
    """
    operands, count, batched = _prepare_arrays((position, 3), (orientation_xyzw, 4), (point, 3))
    device = operands[0].device
    out = wp.empty((count, 3), dtype=wp.float64, device=device)
    if count:
        wp.launch(_transform_point_kernel, dim=count, inputs=list(operands), outputs=[out], device=device)
    return out if batched else out.reshape((3,))
