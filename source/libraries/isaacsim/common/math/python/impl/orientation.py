# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Normalize, interpolate, and convert rotations on CPU and CUDA arrays."""

from __future__ import annotations

from math import prod
from numbers import Real
from typing import Any

import numpy as np
import warp as wp
from isaacsim.common.profiling import ovpc

from .rotation import (
    _as_real_array,
    _is_wxyz,
    _normalize,
    _prepare,
    _prepare_arrays,
    _quaternion_scale,
    _read_quaternion,
    _read_vector,
    _write_quaternion,
)

__all__ = [
    "interpolate_quaternions",
    "inverse_quaternion",
    "normalize_quaternion",
    "quaternion_from_rotation_vector",
    "quaternion_from_rpy",
    "quaternion_to_rotation_matrix",
    "quaternion_to_rotation_vector",
    "quaternion_to_rpy",
]


@wp.func
def _shortest_rotation_vector(q: wp.quatd) -> wp.vec3d:
    """Convert a unit quaternion to its shortest rotation vector.

    Args:
        q: Unit XYZW quaternion.

    Returns:
        Rotation axis scaled by the angle in radians. At a half-turn, the
        first nonzero axis component is positive.
    """
    x, y, z, w = q[0], q[1], q[2], q[3]
    axis = wp.vec3d(x, y, z)
    zero = wp.float64(0)
    if w < zero or (w == zero and (x < zero or (x == zero and (y < zero or (y == zero and z < zero))))):
        axis, w = -axis, -w
    length = wp.length(axis)
    if length <= wp.float64(1e-12):
        return wp.float64(2) * axis
    return (wp.float64(2) * wp.atan2(length, w) / length) * axis


@wp.func
def _interpolate_rotation(a: wp.quatd, b: wp.quatd, fraction: wp.float64) -> wp.quatd:
    """Interpolate normalized rotations along the shortest arc.

    Args:
        a: Start quaternion in XYZW order.
        b: End quaternion in XYZW order.
        fraction: Interpolation fraction in [0, 1].

    Returns:
        Unit interpolation result or NaNs for invalid inputs.
    """
    if not (wp.isfinite(a) and wp.isfinite(b)):
        nan = wp.float64(wp.nan)
        return wp.quatd(nan, nan, nan, nan)
    return _normalize(wp.quat_slerp(a, b, fraction))


def _fraction(value: float) -> float:
    """Validate the fraction shared across a batch.

    Args:
        value: Interpolation fraction.

    Returns:
        Fraction as a Python float.

    Raises:
        ValueError: The fraction is a boolean or lies outside the real interval [0, 1].
    """
    if isinstance(value, bool) or not isinstance(value, Real) or not 0 <= value <= 1:
        raise ValueError("Interpolation fraction must be a real number in [0, 1].")
    return float(value)


@wp.func
def _inverse(q: wp.quatd) -> wp.quatd:
    """Return the algebraic inverse, or identity for the zero quaternion.

    Args:
        q: Quaternion in XYZW order.

    Returns:
        Conjugate divided by squared magnitude, or NaNs for nonfinite input or output.
    """
    if not wp.isfinite(q):
        return q * wp.float64(wp.nan)
    scale = _quaternion_scale(q)
    if scale == wp.float64(0):
        return _normalize(q)
    scaled = q / scale
    result = (wp.quat_inverse(scaled) / wp.dot(scaled, scaled)) / scale
    if not wp.isfinite(result):
        return result * wp.float64(wp.nan)
    return result


@wp.kernel
def _normalize_kernel(
    values: wp.array2d(dtype=Any), inverse: bool, wxyz: bool, out: wp.array2d(dtype=wp.float64)
) -> None:
    """Normalize or algebraically invert each quaternion.

    Args:
        values: Input quaternion rows.
        inverse: Whether to compute the algebraic inverse.
        wxyz: Whether quaternion input and output use scalar-first order.
        out: Destination quaternion rows.
    """
    i = wp.tid()
    q = _read_quaternion(values, i, wxyz)
    _write_quaternion(out, i, _inverse(q) if inverse else _normalize(q), wxyz)


@wp.kernel
def _to_quaternion_kernel(
    values: wp.array2d(dtype=Any), rpy: bool, wxyz: bool, out: wp.array2d(dtype=wp.float64)
) -> None:
    """Convert rotation vectors or fixed-axis angles to quaternions.

    Args:
        values: Input three-component rows in radians.
        rpy: Interpret values as fixed-axis roll, pitch, and yaw.
        wxyz: Whether destination quaternions are scalar-first.
        out: Destination quaternion rows.
    """
    i = wp.tid()
    vector = _read_vector(values, i)
    zero = wp.float64(0)
    one = wp.float64(1)
    nan = wp.float64(wp.nan)
    q = wp.quatd(nan, nan, nan, nan)
    if wp.isfinite(vector):
        if rpy:
            q = wp.quat_rpy(vector[0], vector[1], vector[2])
        else:
            scale = wp.max(wp.abs(vector[0]), wp.max(wp.abs(vector[1]), wp.abs(vector[2])))
            if scale == zero:
                q = wp.quatd(zero, zero, zero, one)
            else:
                scaled = vector / scale
                length = wp.length(scaled)
                angle = scale * length
                if wp.isfinite(angle):
                    q = wp.quat_from_axis_angle(scaled / length, angle)
    _write_quaternion(out, i, _normalize(q), wxyz)


@wp.kernel
def _from_quaternion_kernel(
    values: wp.array2d(dtype=Any), rpy: bool, wxyz: bool, out: wp.array2d(dtype=wp.float64)
) -> None:
    """Convert unit quaternions to rotation vectors or fixed-axis angles.

    Args:
        values: Input quaternion rows.
        rpy: Return fixed-axis roll, pitch, and yaw.
        wxyz: Whether input quaternions are scalar-first.
        out: Destination three-component rows in radians.
    """
    i = wp.tid()
    q = _normalize(_read_quaternion(values, i, wxyz))
    nan = wp.float64(wp.nan)
    result = wp.vec3d(nan, nan, nan)
    if wp.isfinite(q):
        if rpy:
            r = wp.quat_to_matrix(q)
            cosine = wp.length(wp.vec2d(r[0, 0], r[1, 0]))
            pitch = wp.atan2(-r[2, 0], cosine)
            if cosine < wp.float64(1e-8):
                result = wp.vec3d(wp.atan2(-r[1, 2], r[1, 1]), pitch, wp.float64(0))
            else:
                result = wp.vec3d(wp.atan2(r[2, 1], r[2, 2]), pitch, wp.atan2(r[1, 0], r[0, 0]))
        else:
            result = _shortest_rotation_vector(q)
    for component in range(3):
        out[i, component] = result[component]


@wp.kernel
def _interpolate_kernel(
    a: wp.array2d(dtype=Any),
    b: wp.array2d(dtype=Any),
    fraction: wp.float64,
    wxyz: bool,
    out: wp.array2d(dtype=wp.float64),
) -> None:
    """Interpolate broadcast quaternion rows.

    Args:
        a: Start quaternions.
        b: End quaternions.
        fraction: Shared interpolation fraction.
        wxyz: Whether input and output quaternions are scalar-first.
        out: Destination quaternion rows.
    """
    i = wp.tid()
    start = _normalize(_read_quaternion(a, wp.min(i, a.shape[0] - 1), wxyz))
    end = _normalize(_read_quaternion(b, wp.min(i, b.shape[0] - 1), wxyz))
    _write_quaternion(out, i, _interpolate_rotation(start, end, fraction), wxyz)


@wp.kernel
def _rotation_matrix_kernel(
    values: wp.array2d(dtype=Any), wxyz: bool, zero_as_identity: bool, out: wp.array3d(dtype=wp.float64)
) -> None:
    """Write a column-vector rotation matrix for each quaternion.

    Args:
        values: Input quaternion rows.
        wxyz: Whether input quaternions are scalar-first.
        zero_as_identity: Whether zero quaternions represent identity.
        out: Destination matrices.
    """
    i = wp.tid()
    q = _read_quaternion(values, i, wxyz)
    valid = wp.isfinite(q) and (zero_as_identity or _quaternion_scale(q) > wp.float64(0))
    matrix = wp.quat_to_matrix(_normalize(q))
    for row in range(3):
        for column in range(3):
            out[i, row, column] = matrix[row, column] if valid else wp.float64(wp.nan)


def _convert(
    kernel: Any, values: list | np.ndarray | wp.array, width: int, output_width: int, option: bool, rotation_format: str
) -> wp.array:
    """Prepare and dispatch a unary orientation operation.

    Args:
        kernel: Warp kernel for the conversion.
        values: Scalar-component array or batch.
        width: Input components per row.
        output_width: Output components per row.
        option: Kernel-specific conversion flag.
        rotation_format: Quaternion component order.

    Returns:
        Float64 Warp result with the input device and batch rank.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.
    """
    wxyz = _is_wxyz(rotation_format)
    source, batched = _prepare(values, width)
    count = source.shape[0]
    out = wp.empty((count, output_width), dtype=wp.float64, device=source.device)
    if count:
        wp.launch(kernel, dim=count, inputs=[source, option, wxyz], outputs=[out], device=source.device)
    return out if batched else out.reshape((output_width,))


@ovpc.profile(
    name="orientation.normalize_quaternion", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def normalize_quaternion(quaternions: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Normalize quaternion rows, using identity for zero rows and NaNs for nonfinite rows.

    Args:
        quaternions: Quaternion shaped (4,) or (N, 4).
        rotation_format: Component order for input and output, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp array with the input shape and device. Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import normalize_quaternion

            >>> normalize_quaternion([0, 0, 0, 2]).numpy().tolist()
            [0.0, 0.0, 0.0, 1.0]
    """
    return _convert(_normalize_kernel, quaternions, 4, 4, False, rotation_format)


@ovpc.profile(
    name="orientation.inverse_quaternion", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def inverse_quaternion(quaternions: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Compute the algebraic inverse, the conjugate divided by squared norm.

    Args:
        quaternions: Quaternion shaped (4,) or (N, 4).
        rotation_format: Component order for input and output, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp array with the input shape and device. Zero inputs yield identity,
        and nonfinite inputs or inverses yield NaNs. Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import inverse_quaternion

            >>> float(inverse_quaternion([0, 0, 2, 0]).numpy()[2])
            -0.5
    """
    return _convert(_normalize_kernel, quaternions, 4, 4, True, rotation_format)


@ovpc.profile(
    name="orientation.quaternion_from_rotation_vector",
    category="isaacsim.common.math",
    modes=ovpc.InstrumentationMode.NVTX,
)
def quaternion_from_rotation_vector(vector: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Convert rotation vectors in radians to quaternions.

    Args:
        vector: Rotation axes scaled by angle, shaped (3,) or (N, 3).
        rotation_format: Output quaternion order, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp quaternions on the input device. Angles outside the finite range
        produce NaN rows. Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import quaternion_from_rotation_vector

            >>> quaternion_from_rotation_vector([0, 0, 0]).numpy().tolist()
            [0.0, 0.0, 0.0, 1.0]
    """
    return _convert(_to_quaternion_kernel, vector, 3, 4, False, rotation_format)


@ovpc.profile(
    name="orientation.quaternion_to_rotation_vector",
    category="isaacsim.common.math",
    modes=ovpc.InstrumentationMode.NVTX,
)
def quaternion_to_rotation_vector(
    quaternions: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw"
) -> wp.array:
    """Convert quaternions to shortest-arc rotation vectors in radians.

    Normalize nonzero quaternions and interpret zero as identity. At a half-turn,
    the first nonzero component of the axis is positive.

    Args:
        quaternions: Rotation shaped (4,) or (N, 4).
        rotation_format: Input quaternion order, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp vectors on the input device. Nonfinite input produces NaN rows.
        Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import quaternion_to_rotation_vector

            >>> round(float(quaternion_to_rotation_vector([0, 0, 1, 0]).numpy()[2]), 6)
            3.141593
    """
    return _convert(_from_quaternion_kernel, quaternions, 4, 3, False, rotation_format)


@ovpc.profile(
    name="orientation.quaternion_from_rpy", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def quaternion_from_rpy(rpy: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Convert fixed-axis X/Y/Z angles in radians as Rz(yaw) Ry(pitch) Rx(roll).

    Args:
        rpy: Roll, pitch, and yaw shaped (3,) or (N, 3).
        rotation_format: Output quaternion order, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp quaternions on the input device. Nonfinite input produces
        NaN rows. Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import quaternion_from_rpy

            >>> quaternion_from_rpy([0, 0, 0]).numpy().tolist()
            [0.0, 0.0, 0.0, 1.0]
    """
    return _convert(_to_quaternion_kernel, rpy, 3, 4, True, rotation_format)


@ovpc.profile(
    name="orientation.quaternion_to_rpy", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def quaternion_to_rpy(quaternions: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Recover fixed-axis X/Y/Z roll, pitch, and yaw in radians.

    Normalize nonzero quaternions and interpret zero as identity. At gimbal lock,
    yaw is zero and roll carries the remaining rotation.

    Args:
        quaternions: Rotation shaped (4,) or (N, 4).
        rotation_format: Input quaternion order, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp vectors on the input device. Nonfinite input produces NaN rows.
        Host inputs use CPU.

    Raises:
        TypeError: The input dtype is not real numeric.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import quaternion_to_rpy

            >>> round(float(quaternion_to_rpy([0, 0, 1, 0]).numpy()[2]), 6)
            3.141593
    """
    return _convert(_from_quaternion_kernel, quaternions, 4, 3, True, rotation_format)


@ovpc.profile(
    name="orientation.interpolate_quaternions", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def interpolate_quaternions(
    start: list | np.ndarray | wp.array,
    end: list | np.ndarray | wp.array,
    fraction: float,
    *,
    rotation_format: str = "xyzw",
) -> wp.array:
    """Interpolate quaternions along their shortest arc.

    Normalize nonzero inputs and interpret zero as identity. Single rows broadcast.
    Both operands must be on the same device. Host inputs use CPU.

    Args:
        start: Start rotation shaped (4,) or (N, 4).
        end: End rotation shaped (4,) or (N, 4).
        fraction: Shared interpolation fraction in [0, 1].
        rotation_format: Component order for input and output, ``xyzw`` or ``wxyz``.

    Returns:
        Float64 Warp quaternion array on the input device. Nonfinite input produces
        NaN rows. An explicit batch axis in either input is retained.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: The fraction, shapes, devices, batch dimensions, or component order are invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import interpolate_quaternions

            >>> round(float(interpolate_quaternions([0, 0, 0, 1], [0, 0, 1, 0], 0.5).numpy()[2]), 6)
            0.707107
    """
    fraction = _fraction(fraction)
    wxyz = _is_wxyz(rotation_format)
    operands, count, batched = _prepare_arrays((start, 4), (end, 4))
    device = operands[0].device
    out = wp.empty((count, 4), dtype=wp.float64, device=device)
    if count:
        wp.launch(
            _interpolate_kernel, dim=count, inputs=[*operands, wp.float64(fraction), wxyz], outputs=[out], device=device
        )
    return out if batched else out.reshape((4,))


@ovpc.profile(
    name="orientation.quaternion_to_rotation_matrix",
    category="isaacsim.common.math",
    modes=ovpc.InstrumentationMode.NVTX,
)
def quaternion_to_rotation_matrix(
    quaternions: list | np.ndarray | wp.array,
    *,
    rotation_format: str = "xyzw",
    zero_as_identity: bool = True,
) -> wp.array:
    """Convert quaternions to 3x3 rotation matrices acting on column vectors.

    Args:
        quaternions: Quaternion or batch shaped (..., 4), with up to two batch axes.
            Nonzero quaternions are normalized.
        rotation_format: Input component order, ``xyzw`` or ``wxyz``.
        zero_as_identity: Use identity for zero quaternions. When false, zero rows yield NaNs.

    Returns:
        Float64 Warp matrices shaped (..., 3, 3) on the input device. Host inputs
        use CPU. Nonfinite quaternion rows yield NaN matrices.

    Raises:
        TypeError: The input dtype is not real numeric or zero_as_identity is not a boolean.
        ValueError: The input shape or quaternion component order is invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import quaternion_to_rotation_matrix

            >>> float(quaternion_to_rotation_matrix([0, 0, 1, 0]).numpy()[0, 0])
            -1.0
    """
    wxyz = _is_wxyz(rotation_format)
    if not isinstance(zero_as_identity, (bool, np.bool_)):
        raise TypeError("zero_as_identity must be a boolean.")
    # Matrix output adds a dimension to the input. Warp supports at most four.
    values = _as_real_array(quaternions, max_dimensions=3)
    if not values.ndim or values.shape[-1] != 4:
        raise ValueError(f"Expected shape (..., 4), got {values.shape}.")
    leading = values.shape[:-1]
    count = prod(leading)
    rows = values if values.ndim == 2 else values.contiguous().reshape((count, 4))
    out = wp.empty((count, 3, 3), dtype=wp.float64, device=values.device)
    if count:
        wp.launch(
            _rotation_matrix_kernel,
            dim=count,
            inputs=[rows, wxyz, bool(zero_as_identity)],
            outputs=[out],
            device=values.device,
        )
    return out if values.ndim == 2 else out.reshape((*leading, 3, 3))
