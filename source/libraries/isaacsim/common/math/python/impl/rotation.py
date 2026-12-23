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

"""Quaternion operations on CPU and CUDA arrays.

Operations accept scalar-component arrays of shape (4,) or (N, 4), and vectors
of shape (3,) or (N, 3). Results use float64, matching the C++ math contract.
Warp inputs stay on their device; Python sequences and NumPy inputs use CPU.
Binary operations require matching devices and broadcast single rows.
"""

from __future__ import annotations

from typing import Any

import numpy as np
import warp as wp
from isaacsim.common.profiling import ovpc

__all__ = ["conjugate_quaternion", "multiply_quaternions", "rotate_by_quaternion", "rotate_by_quaternion_inverse"]


@wp.func
def _read_quaternion(values: wp.array2d(dtype=Any), row: int, wxyz: bool) -> wp.quatd:
    """Read a scalar-component row in Warp's xyzw order.

    Args:
        values: Input quaternion rows.
        row: Row to read.
        wxyz: Whether the input uses scalar-first ordering.

    Returns:
        The quaternion in xyzw order.
    """
    if wxyz:
        return wp.quatd(
            wp.float64(values[row, 1]),
            wp.float64(values[row, 2]),
            wp.float64(values[row, 3]),
            wp.float64(values[row, 0]),
        )
    return wp.quatd(
        wp.float64(values[row, 0]), wp.float64(values[row, 1]), wp.float64(values[row, 2]), wp.float64(values[row, 3])
    )


@wp.func
def _write_quaternion(values: wp.array2d(dtype=wp.float64), row: int, q: wp.quatd, wxyz: bool) -> None:
    """Write a quaternion in the requested component order.

    Args:
        values: Destination quaternion rows.
        row: Row to write.
        q: Quaternion in xyzw order.
        wxyz: Whether to write scalar-first ordering.
    """
    if wxyz:
        values[row, 0] = q[3]
        values[row, 1] = q[0]
        values[row, 2] = q[1]
        values[row, 3] = q[2]
    else:
        for j in range(4):
            values[row, j] = q[j]


@wp.func
def _read_vector(values: wp.array2d(dtype=Any), row: int) -> wp.vec3d:
    """Read a three-component row, broadcasting a single row.

    Args:
        values: Vector rows.
        row: Requested row index.

    Returns:
        The XYZ vector in float64.
    """
    i = wp.min(row, values.shape[0] - 1)
    return wp.vec3d(wp.float64(values[i, 0]), wp.float64(values[i, 1]), wp.float64(values[i, 2]))


@wp.func
def _quaternion_scale(q: wp.quatd) -> wp.float64:
    """Return the largest component magnitude for overflow-safe quaternion arithmetic."""
    return wp.max(wp.max(wp.abs(q[0]), wp.abs(q[1])), wp.max(wp.abs(q[2]), wp.abs(q[3])))


@wp.func
def _normalize(q: wp.quatd) -> wp.quatd:
    """Normalize a rotation, interpreting zero as identity like C++ math.

    Args:
        q: Quaternion to normalize.

    Returns:
        A unit quaternion, identity for zero input, or NaNs for nonfinite input.
    """
    if not wp.isfinite(q):
        nan = wp.float64(wp.nan)
        return wp.quatd(nan, nan, nan, nan)
    # Scaling first keeps extreme finite inputs in range.
    scale = _quaternion_scale(q)
    if scale == wp.float64(0.0):
        return wp.quatd(wp.float64(0.0), wp.float64(0.0), wp.float64(0.0), wp.float64(1.0))
    q = q / scale
    return q / wp.length(q)


@wp.kernel
def _conjugate_kernel(q: wp.array2d(dtype=Any), wxyz: bool, out: wp.array2d(dtype=wp.float64)) -> None:
    """Conjugate each row without normalizing it.

    Args:
        q: Input quaternion rows.
        wxyz: Whether components are scalar-first.
        out: Destination quaternion rows.
    """
    i = wp.tid()
    value = _read_quaternion(q, i, wxyz)
    _write_quaternion(out, i, wp.quatd(-value[0], -value[1], -value[2], value[3]), wxyz)


@wp.kernel
def _multiply_kernel(
    a: wp.array2d(dtype=Any), b: wp.array2d(dtype=Any), wxyz: bool, out: wp.array2d(dtype=wp.float64)
) -> None:
    """Compose rotations, broadcasting a single row.

    Args:
        a: Left quaternion rows.
        b: Right quaternion rows.
        wxyz: Whether components are scalar-first.
        out: Destination quaternion rows.
    """
    i = wp.tid()
    left = _read_quaternion(a, wp.min(i, a.shape[0] - 1), wxyz)
    right = _read_quaternion(b, wp.min(i, b.shape[0] - 1), wxyz)
    _write_quaternion(out, i, left * right, wxyz)


@wp.kernel
def _rotate_kernel(
    q: wp.array2d(dtype=Any), v: wp.array2d(dtype=Any), wxyz: bool, inverse: bool, out: wp.array2d(dtype=wp.float64)
) -> None:
    """Rotate vectors on their device using normalized quaternion rows.

    Args:
        q: Quaternion rows.
        v: Vector rows.
        wxyz: Whether quaternions are scalar-first.
        inverse: Whether to apply the inverse rotation.
        out: Destination vector rows.
    """
    i = wp.tid()
    rotation = _normalize(_read_quaternion(q, wp.min(i, q.shape[0] - 1), wxyz))
    vector = _read_vector(v, i)
    if inverse:
        rotation = wp.quatd(-rotation[0], -rotation[1], -rotation[2], rotation[3])
    result = wp.quat_rotate(rotation, vector)
    for k in range(3):
        out[i, k] = result[k]


def _as_real_array(value: list | np.ndarray | wp.array, *, max_dimensions: int = 4) -> wp.array:
    """Accept real scalar arrays and wrap host input on the CPU.

    Args:
        value: Array-like input.
        max_dimensions: Maximum number of dimensions to accept before wrapping the input.

    Returns:
        Warp array on the input device, with host input converted to float64.

    Raises:
        TypeError: Elements are not real numeric scalars.
        ValueError: The input has too many dimensions or a host input cannot be converted to an array.
    """
    if not isinstance(value, wp.array):
        host = np.asarray(value)
        if host.dtype.kind not in "iuf":
            raise TypeError("Rotation inputs must contain real numeric scalars.")
        if host.ndim > max_dimensions:
            raise ValueError(f"Expected at most {max_dimensions} dimensions, got shape {host.shape}.")
        return wp.array(np.ascontiguousarray(host, dtype=np.float64), device="cpu")
    if value.dtype not in (
        wp.float16,
        wp.float32,
        wp.float64,
        wp.int8,
        wp.int16,
        wp.int32,
        wp.int64,
        wp.uint8,
        wp.uint16,
        wp.uint32,
        wp.uint64,
    ):
        raise TypeError("Rotation inputs must contain real numeric scalars.")
    if value.ndim > max_dimensions:
        raise ValueError(f"Expected at most {max_dimensions} dimensions, got shape {value.shape}.")
    return value


def _prepare(value: list | np.ndarray | wp.array, components: int) -> tuple[wp.array, bool]:
    """Validate scalar-component input and return a two-dimensional array view.

    Args:
        value: Array-like input.
        components: Required components per row.

    Returns:
        A two-dimensional Warp array and whether the input had a batch axis.

    Raises:
        ValueError: The input shape is invalid.
        TypeError: Elements are not real numeric scalars.
    """
    values = _as_real_array(value)
    if values.ndim not in (1, 2) or values.shape[-1] != components:
        raise ValueError(f"Expected shape ({components},) or (N, {components}), got {values.shape}.")
    batched = values.ndim == 2
    return (values if batched else values.contiguous().reshape((1, components))), batched


def _prepare_arrays(
    *inputs: tuple[list | np.ndarray | wp.array, int],
) -> tuple[tuple[wp.array, ...], int, bool]:
    """Prepare scalar-component operands with independently broadcast rows.

    Args:
        *inputs: Operand and component count pairs, with at least one operand.

    Returns:
        Two-dimensional Warp views on one device, their broadcast row count,
        and whether any input specified a batch axis.

    Raises:
        TypeError: An operand has an unsupported dtype.
        ValueError: An operand has an invalid shape or devices or batch sizes are incompatible.
    """
    prepared = tuple(_prepare(value, size) for value, size in inputs)
    arrays = tuple(array for array, _ in prepared)
    if any(array.device != arrays[0].device for array in arrays[1:]):
        raise ValueError("Operands must be on the same device.")
    sizes = {array.shape[0] for array in arrays if array.shape[0] != 1}
    if len(sizes) > 1:
        raise ValueError("Operand batch sizes cannot broadcast.")
    return arrays, next(iter(sizes), 1), any(batched for _, batched in prepared)


def _is_wxyz(rotation_format: str) -> bool:
    """Validate the component order.

    Args:
        rotation_format: Requested quaternion component order.

    Returns:
        Whether the validated format is wxyz.

    Raises:
        ValueError: If the format is not xyzw or wxyz.
    """
    if rotation_format not in ("xyzw", "wxyz"):
        raise ValueError("rotation_format must be 'xyzw' or 'wxyz'.")
    return rotation_format == "wxyz"


@ovpc.profile(
    name="rotation.conjugate_quaternion", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def conjugate_quaternion(quaternions: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw") -> wp.array:
    """Conjugate quaternions by negating their vector components.

    Args:
        quaternions: Quaternion or batch of shape (4,) or (N, 4).
        rotation_format: Component order, ``xyzw`` or ``wxyz``.

    Returns:
        A float64 Warp array with the input shape and device. Host inputs use CPU.

    Raises:
        ValueError: If the shape or component order is invalid.
        TypeError: If inputs do not contain real numeric scalars.

    Example:
        .. code-block:: python

            >>> from isaacsim.common.math import conjugate_quaternion

            >>> conjugate_quaternion([1.0, 2.0, 3.0, 4.0]).numpy()
            array([-1., -2., -3.,  4.])
    """
    wxyz = _is_wxyz(rotation_format)
    q, batched = _prepare(quaternions, 4)
    out = wp.empty(q.shape, dtype=wp.float64, device=q.device)
    if q.shape[0]:
        wp.launch(_conjugate_kernel, dim=q.shape[0], inputs=[q, wxyz], outputs=[out], device=q.device)
    return out if batched else out.reshape((4,))


@ovpc.profile(
    name="rotation.multiply_quaternions", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def multiply_quaternions(
    a: list | np.ndarray | wp.array, b: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw"
) -> wp.array:
    """Compose rotations with the Hamilton product, applying b before a.

    Args:
        a: Quaternion or batch of shape (4,) or (N, 4).
        b: Quaternion or batch on the same device; a single row broadcasts.
        rotation_format: Component order, ``xyzw`` or ``wxyz``.

    Returns:
        A float64 Warp array on the input device, batched if either input is batched.

    Raises:
        ValueError: If shapes, devices, or component order are incompatible.
        TypeError: If inputs do not contain real numeric scalars.

    Example:
        .. code-block:: python

            >>> from isaacsim.common.math import multiply_quaternions

            >>> multiply_quaternions([0, 0, 0, 1], [1, 2, 3, 4]).numpy()
            array([1., 2., 3., 4.])
    """
    wxyz = _is_wxyz(rotation_format)
    operands, count, batched = _prepare_arrays((a, 4), (b, 4))
    left, right = operands
    out = wp.empty((count, 4), dtype=wp.float64, device=left.device)
    if count:
        wp.launch(_multiply_kernel, dim=count, inputs=[left, right, wxyz], outputs=[out], device=left.device)
    return out if batched else out.reshape((4,))


def _rotate(
    quaternions: list | np.ndarray | wp.array,
    vectors: list | np.ndarray | wp.array,
    rotation_format: str,
    inverse: bool,
) -> wp.array:
    """Apply forward or inverse rotation with shared validation and allocation.

    Args:
        quaternions: Rotation quaternion or batch.
        vectors: Vector or batch.
        rotation_format: Quaternion component order.
        inverse: Whether to apply the inverse rotation.

    Returns:
        Rotated vectors on the input device.
    """
    wxyz = _is_wxyz(rotation_format)
    operands, count, batched = _prepare_arrays((quaternions, 4), (vectors, 3))
    q, v = operands
    out = wp.empty((count, 3), dtype=wp.float64, device=q.device)
    if count:
        wp.launch(_rotate_kernel, dim=count, inputs=[q, v, wxyz, inverse], outputs=[out], device=q.device)
    return out if batched else out.reshape((3,))


@ovpc.profile(
    name="rotation.rotate_by_quaternion", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def rotate_by_quaternion(
    quaternions: list | np.ndarray | wp.array, vectors: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw"
) -> wp.array:
    """Rotate xyz vectors, normalizing quaternions and treating zero as identity.

    Args:
        quaternions: Quaternion or batch of shape (4,) or (N, 4).
        vectors: Vector or batch of shape (3,) or (N, 3) on the same device.
            A single quaternion or vector broadcasts against a batch.
        rotation_format: Component order, ``xyzw`` or ``wxyz``.

    Returns:
        A float64 Warp array on the input device, batched if either input is batched.

    Raises:
        ValueError: If shapes, devices, or component order are incompatible.
        TypeError: If inputs do not contain real numeric scalars.

    Example:
        .. code-block:: python

            >>> import numpy as np
            >>> from isaacsim.common.math import rotate_by_quaternion

            >>> bool(np.allclose(rotate_by_quaternion([0, 0, 1, 1], [1, 0, 0]).numpy(), [0., 1., 0.], atol=1e-14))
            True
    """
    return _rotate(quaternions, vectors, rotation_format, False)


@ovpc.profile(
    name="rotation.rotate_by_quaternion_inverse", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def rotate_by_quaternion_inverse(
    quaternions: list | np.ndarray | wp.array, vectors: list | np.ndarray | wp.array, *, rotation_format: str = "xyzw"
) -> wp.array:
    """Rotate xyz vectors into a quaternion frame, treating zero as identity.

    Args:
        quaternions: Quaternion or batch of shape (4,) or (N, 4), normalized before use.
        vectors: Vector or batch of shape (3,) or (N, 3) on the same device.
            A single quaternion or vector broadcasts against a batch.
        rotation_format: Component order, ``xyzw`` or ``wxyz``.

    Returns:
        A float64 Warp array on the input device, batched if either input is batched.

    Raises:
        ValueError: If shapes, devices, or component order are incompatible.
        TypeError: If inputs do not contain real numeric scalars.

    Example:
        .. code-block:: python

            >>> import numpy as np
            >>> from isaacsim.common.math import rotate_by_quaternion_inverse

            >>> rotated = rotate_by_quaternion_inverse([0, 0, 1, 1], [0, 1, 0]).numpy()
            >>> bool(np.allclose(rotated, [1., 0., 0.], atol=1e-14))
            True
    """
    return _rotate(quaternions, vectors, rotation_format, True)
