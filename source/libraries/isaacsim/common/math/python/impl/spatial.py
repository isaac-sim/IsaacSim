# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Transform geometric Jacobians, velocities, and wrenches on CPU and CUDA."""

from __future__ import annotations

from typing import Any, TypeAlias

import numpy as np
import warp as wp
from isaacsim.common.profiling import ovpc

from .rotation import _as_real_array, _normalize

__all__ = [
    "rotate_jacobian",
    "shift_jacobian",
    "transform_spatial_velocity",
    "transform_spatial_wrench",
]

_ArrayInput: TypeAlias = list | np.ndarray | wp.array


def _prepare_spatial_arrays(
    batch_axes: int, *inputs: tuple[_ArrayInput, tuple[int | None, ...]]
) -> tuple[list[wp.array], tuple[int, ...]]:
    """Validate spatial operands and align leading axes for Warp broadcasting.

    Args:
        batch_axes: Maximum number of leading batch axes.
        *inputs: Operands and required trailing shapes, with None for any column count.

    Returns:
        Warp operand views and the unpadded broadcast batch shape.

    Raises:
        TypeError: An operand has an unsupported dtype.
        ValueError: An operand has an invalid shape, or devices or batch shapes are incompatible.
    """
    prepared: list[wp.array] = []
    batch_shapes: list[tuple[int, ...]] = []
    for value, trailing in inputs:
        rank = batch_axes + len(trailing)
        array = _as_real_array(value, max_dimensions=rank)
        if array.ndim < len(trailing) or any(
            expected is not None and actual != expected
            for actual, expected in zip(array.shape[-len(trailing) :], trailing, strict=True)
        ):
            raise ValueError(f"Expected trailing shape {trailing}, got {array.shape}.")
        if prepared and array.device != prepared[0].device:
            raise ValueError("Operands must be on the same device.")
        batch_shapes.append(array.shape[: -len(trailing)])
        if array.ndim < rank:
            array = array.contiguous().reshape((1,) * (rank - array.ndim) + array.shape)
        prepared.append(array)
    return prepared, np.broadcast_shapes(*batch_shapes)


@wp.func
def _nan_vector() -> wp.vec3d:
    """Return a three-component vector marking an invalid spatial result."""
    nan = wp.float64(wp.nan)
    return wp.vec3d(nan, nan, nan)


@wp.kernel
def _transform_jacobian_kernel(
    jacobians: wp.array4d(dtype=Any),
    frame: wp.array3d(dtype=Any),
    rotate: bool,
    out: wp.array4d(dtype=wp.float64),
) -> None:
    """Shift or rotate a geometric Jacobian one column at a time.

    Args:
        jacobians: Broadcast Jacobians with linear rows followed by angular rows.
        frame: Broadcast old-to-new offsets or XYZW rotations.
        rotate: Whether to change axes instead of shifting the reference point.
        out: Destination Jacobians.
    """
    i, j, col = wp.tid()
    a = wp.min(i, jacobians.shape[0] - 1)
    b = wp.min(j, jacobians.shape[1] - 1)
    x = wp.min(i, frame.shape[0] - 1)
    y = wp.min(j, frame.shape[1] - 1)
    linear = wp.vec3d(
        wp.float64(jacobians[a, b, 0, col]), wp.float64(jacobians[a, b, 1, col]), wp.float64(jacobians[a, b, 2, col])
    )
    angular = wp.vec3d(
        wp.float64(jacobians[a, b, 3, col]), wp.float64(jacobians[a, b, 4, col]), wp.float64(jacobians[a, b, 5, col])
    )
    frame_xyz = wp.vec3d(wp.float64(frame[x, y, 0]), wp.float64(frame[x, y, 1]), wp.float64(frame[x, y, 2]))
    if rotate:
        rotation = _normalize(wp.quatd(frame_xyz[0], frame_xyz[1], frame_xyz[2], wp.float64(frame[x, y, 3])))
        linear = wp.quat_rotate(rotation, linear)
        angular = wp.quat_rotate(rotation, angular)
    else:
        linear = linear + wp.cross(angular, frame_xyz)
    if not (wp.isfinite(linear) and wp.isfinite(angular)):
        linear = _nan_vector()
        angular = linear
    for component in range(3):
        out[i, j, component, col] = linear[component]
        out[i, j, component + 3, col] = angular[component]


@wp.func
def _read_spatial_components(values: wp.array4d(dtype=Any), i: int, j: int, k: int, start: int) -> wp.vec3d:
    """Read three consecutive components, broadcasting leading axes.

    Args:
        values: Scalar-component data.
        i: First output batch index.
        j: Second output batch index.
        k: Third output batch index.
        start: First component to read.

    Returns:
        The three components in float64.
    """
    x = wp.min(i, values.shape[0] - 1)
    y = wp.min(j, values.shape[1] - 1)
    z = wp.min(k, values.shape[2] - 1)
    return wp.vec3d(
        wp.float64(values[x, y, z, start]),
        wp.float64(values[x, y, z, start + 1]),
        wp.float64(values[x, y, z, start + 2]),
    )


@wp.kernel
def _transform_spatial_vector_kernel(
    values: wp.array4d(dtype=Any),
    offsets: wp.array4d(dtype=Any),
    orientations: wp.array4d(dtype=Any),
    has_offset: bool,
    has_orientation: bool,
    wrench: bool,
    out: wp.array4d(dtype=wp.float64),
) -> None:
    """Shift and rotate spatial velocities or wrenches.

    Args:
        values: Broadcast spatial vector rows.
        offsets: Old-to-new offsets when has_offset is set.
        orientations: XYZW rotations when has_orientation is set.
        has_offset: Whether to shift the reference point.
        has_orientation: Whether to rotate the components.
        wrench: Whether rows contain force and torque instead of velocities.
        out: Destination spatial vectors.
    """
    i, j, k = wp.tid()
    linear = _read_spatial_components(values, i, j, k, 0)
    angular = _read_spatial_components(values, i, j, k, 3)
    if has_offset:
        offset = _read_spatial_components(offsets, i, j, k, 0)
        if wrench:
            angular = angular - wp.cross(offset, linear)
        else:
            linear = linear + wp.cross(angular, offset)
    if has_orientation:
        xyz = _read_spatial_components(orientations, i, j, k, 0)
        scalar = wp.float64(
            orientations[
                wp.min(i, orientations.shape[0] - 1),
                wp.min(j, orientations.shape[1] - 1),
                wp.min(k, orientations.shape[2] - 1),
                3,
            ]
        )
        rotation = _normalize(wp.quatd(xyz[0], xyz[1], xyz[2], scalar))
        linear = wp.quat_rotate(rotation, linear)
        angular = wp.quat_rotate(rotation, angular)
    if not (wp.isfinite(linear) and wp.isfinite(angular)):
        linear = _nan_vector()
        angular = linear
    for component in range(3):
        out[i, j, k, component] = linear[component]
        out[i, j, k, component + 3] = angular[component]


def _transform_jacobian(jacobian: _ArrayInput, frame: _ArrayInput, *, rotate: bool) -> wp.array:
    """Dispatch the spatial Jacobian operation.

    Args:
        jacobian: Geometric Jacobian or batch.
        frame: Old-to-new point displacement or XYZW rotation.
        rotate: Whether to rotate the axes instead of shifting the point.

    Returns:
        Transformed Jacobians on the input device.
    """
    (matrices, frames), batch = _prepare_spatial_arrays(2, (jacobian, (6, None)), (frame, (4 if rotate else 3,)))
    columns = matrices.shape[-1]
    padded = (1,) * (2 - len(batch)) + batch
    result = wp.empty(padded + (6, columns), dtype=wp.float64, device=matrices.device)
    if result.size:
        wp.launch(
            _transform_jacobian_kernel,
            dim=padded + (columns,),
            inputs=[matrices, frames, rotate],
            outputs=[result],
            device=matrices.device,
        )
    return result.reshape(batch + (6, columns))


def _transform_spatial_vector(
    values: _ArrayInput, offset: _ArrayInput | None, orientation_xyzw: _ArrayInput | None, *, wrench: bool
) -> wp.array:
    """Dispatch the spatial velocity or wrench operation.

    Args:
        values: Spatial vector or batch.
        offset: Optional old-to-new point displacement.
        orientation_xyzw: Optional input-to-output rotation.
        wrench: Whether values represent forces and torques.

    Returns:
        Transformed spatial vectors on the input device.
    """
    inputs = [(values, (6,))]
    if offset is not None:
        inputs.append((offset, (3,)))
    if orientation_xyzw is not None:
        inputs.append((orientation_xyzw, (4,)))
    arrays, batch = _prepare_spatial_arrays(3, *inputs)
    vectors = arrays[0]
    # Use the existing vector buffer for unused arguments so defaults require no device allocation.
    offsets = arrays[1] if offset is not None else vectors
    orientations = arrays[-1] if orientation_xyzw is not None else vectors
    padded = (1,) * (3 - len(batch)) + batch
    result = wp.empty(padded + (6,), dtype=wp.float64, device=vectors.device)
    if result.size:
        wp.launch(
            _transform_spatial_vector_kernel,
            dim=padded,
            inputs=[vectors, offsets, orientations, offset is not None, orientation_xyzw is not None, wrench],
            outputs=[result],
            device=vectors.device,
        )
    return result.reshape(batch + (6,))


@ovpc.profile(name="spatial.shift_jacobian", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def shift_jacobian(jacobian: list | np.ndarray | wp.array, offset: list | np.ndarray | wp.array) -> wp.array:
    """Move a geometric Jacobian's reference point without changing its axes.

    Args:
        jacobian: Values shaped (..., 6, DOFs) with up to two batch axes, ordered linear then angular.
        offset: Displacement from the old point to the new point in the input axes,
            shaped (..., 3). Leading axes broadcast.

    Returns:
        Float64 Warp Jacobian on the input device. Host inputs use CPU. The linear part
        is Jv + Jw cross offset and the angular part is preserved. Invalid columns yield NaNs.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Inputs have invalid or incompatible shapes or are on different devices.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> from isaacsim.common.math import shift_jacobian

            >>> float(shift_jacobian(np.eye(6), [0.1, 0, 0]).numpy()[1, 5])
            0.1
    """
    return _transform_jacobian(jacobian, offset, rotate=False)


@ovpc.profile(name="spatial.rotate_jacobian", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def rotate_jacobian(jacobian: list | np.ndarray | wp.array, orientation_xyzw: list | np.ndarray | wp.array) -> wp.array:
    """Re-express a geometric Jacobian at the same point in rotated axes.

    Args:
        jacobian: Values shaped (..., 6, DOFs) with up to two batch axes, ordered linear then angular.
        orientation_xyzw: XYZW quaternion mapping input axes to output axes, shaped (..., 4).
            Leading axes broadcast. Zero quaternions represent identity.

    Returns:
        Float64 Warp Jacobian on the input device with both blocks rotated. Host inputs
        use CPU. Invalid columns yield NaNs.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Inputs have invalid or incompatible shapes or are on different devices.

    Example:

        .. code-block:: python

            >>> import numpy as np
            >>> from isaacsim.common.math import rotate_jacobian

            >>> float(rotate_jacobian(np.eye(6), [0, 0, 1, 0]).numpy()[0, 0])
            -1.0
    """
    return _transform_jacobian(jacobian, orientation_xyzw, rotate=True)


@ovpc.profile(
    name="spatial.transform_spatial_velocity", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def transform_spatial_velocity(
    velocity: list | np.ndarray | wp.array,
    *,
    offset: list | np.ndarray | wp.array | None = None,
    orientation_xyzw: list | np.ndarray | wp.array | None = None,
) -> wp.array:
    """Shift a rigid-body velocity to another point, then rotate its axes.

    Args:
        velocity: Values shaped (..., 6) with up to three batch axes, ordered linear then angular.
        offset: Old-to-new displacement in the input axes, shaped (..., 3). Defaults to zero.
        orientation_xyzw: XYZW rotation from input axes to output axes, shaped (..., 4).
            Defaults to identity. Zero quaternions also represent identity. Leading axes broadcast.

    Returns:
        Float64 Warp velocity on the input device with linear part R(v + omega cross offset)
        and angular part R omega. Host inputs use CPU. Invalid rows yield NaNs.
        The computation excludes a moving reference frame's own velocity.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Inputs have invalid or incompatible shapes or are on different devices.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import transform_spatial_velocity

            >>> transform_spatial_velocity([0, 0, 0, 0, 0, 1], offset=[0.1, 0, 0]).numpy().tolist()
            [0.0, 0.1, 0.0, 0.0, 0.0, 1.0]
    """
    return _transform_spatial_vector(velocity, offset, orientation_xyzw, wrench=False)


@ovpc.profile(
    name="spatial.transform_spatial_wrench", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def transform_spatial_wrench(
    wrench: list | np.ndarray | wp.array,
    *,
    offset: list | np.ndarray | wp.array | None = None,
    orientation_xyzw: list | np.ndarray | wp.array | None = None,
) -> wp.array:
    """Shift the point about which torque is measured, then rotate the force and torque.

    Args:
        wrench: Values shaped (..., 6) with up to three batch axes, force followed by torque.
        offset: Old-to-new displacement in the input axes, shaped (..., 3). Defaults to zero.
        orientation_xyzw: XYZW rotation from input axes to output axes, shaped (..., 4).
            Defaults to identity. Zero quaternions also represent identity. Leading axes broadcast.

    Returns:
        Float64 Warp wrench on the input device with force RF and torque R(tau - offset cross F).
        Host inputs use CPU. Invalid rows yield NaNs. Use consistent length units for the offset
        and torque. A matching velocity transform preserves instantaneous mechanical power.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Inputs have invalid or incompatible shapes or are on different devices.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import transform_spatial_wrench

            >>> transform_spatial_wrench([0, 10, 0, 0, 0, 0], offset=[-0.1, 0, 0]).numpy().tolist()
            [0.0, 10.0, 0.0, 0.0, 0.0, 1.0]
    """
    return _transform_spatial_vector(wrench, offset, orientation_xyzw, wrench=True)
