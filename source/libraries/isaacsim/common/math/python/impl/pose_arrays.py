# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Compose and compare rigid transforms on CPU and CUDA arrays."""

from __future__ import annotations

from typing import Any

import numpy as np
import warp as wp
from isaacsim.common.profiling import ovpc

from .orientation import _fraction, _interpolate_rotation, _shortest_rotation_vector
from .rotation import _normalize, _prepare_arrays, _read_quaternion, _read_vector, _write_quaternion

__all__ = ["compose_poses", "compute_pose_error", "interpolate_poses", "invert_pose", "relative_pose"]


@wp.func
def _read_pose(
    positions: wp.array2d(dtype=Any), orientations: wp.array2d(dtype=Any), row: int
) -> tuple[wp.vec3d, wp.quatd]:
    """Read a pose row, broadcasting positions and orientations independently.

    Args:
        positions: Translation rows.
        orientations: XYZW quaternion rows.
        row: Requested row index.

    Returns:
        Translation and normalized orientation. Zero quaternions represent identity.
        Nonfinite quaternions produce an all-NaN orientation.
    """
    position = _read_vector(positions, row)
    q = _read_quaternion(orientations, wp.min(row, orientations.shape[0] - 1), False)
    return position, _normalize(q)


@wp.func
def _write_pose(
    positions: wp.array2d(dtype=wp.float64),
    orientations: wp.array2d(dtype=wp.float64),
    row: int,
    p: wp.vec3d,
    q: wp.quatd,
) -> None:
    """Write a pose row, replacing invalid results with NaNs.

    Args:
        positions: Destination position rows.
        orientations: Destination quaternion rows.
        row: Destination row.
        p: Result position.
        q: Result orientation.
    """
    if not (wp.isfinite(p) and wp.isfinite(q)):
        nan = wp.float64(wp.nan)
        p = wp.vec3d(nan, nan, nan)
        q = wp.quatd(nan, nan, nan, nan)
    for component in range(3):
        positions[row, component] = p[component]
    _write_quaternion(orientations, row, _normalize(q), False)


@wp.kernel
def _transform_kernel(
    a_position: wp.array2d(dtype=Any),
    a_orientation: wp.array2d(dtype=Any),
    b_position: wp.array2d(dtype=Any),
    b_orientation: wp.array2d(dtype=Any),
    relative: bool,
    positions: wp.array2d(dtype=wp.float64),
    orientations: wp.array2d(dtype=wp.float64),
) -> None:
    """Compose a pair of poses or express one relative to the other.

    Args:
        a_position: Parent or reference translation rows.
        a_orientation: Parent or reference quaternion rows.
        b_position: Local or shared-frame translation rows.
        b_orientation: Local or shared-frame quaternion rows.
        relative: Whether to express the second pose in the first pose's frame.
        positions: Destination translation rows.
        orientations: Destination quaternion rows.
    """
    i = wp.tid()
    a_p, a_q = _read_pose(a_position, a_orientation, i)
    b_p, b_q = _read_pose(b_position, b_orientation, i)
    if relative:
        a_q = wp.quat_inverse(a_q)
        result_p = wp.quat_rotate(a_q, b_p - a_p)
    else:
        result_p = a_p + wp.quat_rotate(a_q, b_p)
    result_q = a_q * b_q
    _write_pose(positions, orientations, i, result_p, result_q)


@wp.kernel
def _invert_kernel(
    source_positions: wp.array2d(dtype=Any),
    source_orientations: wp.array2d(dtype=Any),
    positions: wp.array2d(dtype=wp.float64),
    orientations: wp.array2d(dtype=wp.float64),
) -> None:
    """Invert broadcast poses.

    Args:
        source_positions: Input translation rows.
        source_orientations: Input XYZW quaternion rows.
        positions: Destination translations.
        orientations: Destination quaternions.
    """
    i = wp.tid()
    p, q = _read_pose(source_positions, source_orientations, i)
    inverse = wp.quat_inverse(q)
    _write_pose(positions, orientations, i, wp.quat_rotate(inverse, -p), inverse)


@wp.kernel
def _interpolate_pose_kernel(
    start_positions: wp.array2d(dtype=Any),
    start_orientations: wp.array2d(dtype=Any),
    end_positions: wp.array2d(dtype=Any),
    end_orientations: wp.array2d(dtype=Any),
    fraction: wp.float64,
    positions: wp.array2d(dtype=wp.float64),
    orientations: wp.array2d(dtype=wp.float64),
) -> None:
    """Interpolate broadcast poses at a shared fraction.

    Args:
        start_positions: Starting translation rows.
        start_orientations: Starting XYZW quaternion rows.
        end_positions: Ending translation rows.
        end_orientations: Ending XYZW quaternion rows.
        fraction: Shared interpolation fraction in [0, 1].
        positions: Destination translations.
        orientations: Destination quaternions.
    """
    i = wp.tid()
    start_p, start_q = _read_pose(start_positions, start_orientations, i)
    end_p, end_q = _read_pose(end_positions, end_orientations, i)
    position = (wp.float64(1) - fraction) * start_p + fraction * end_p
    _write_pose(positions, orientations, i, position, _interpolate_rotation(start_q, end_q, fraction))


@wp.kernel
def _pose_error_kernel(
    current_position: wp.array2d(dtype=Any),
    current_orientation: wp.array2d(dtype=Any),
    target_position: wp.array2d(dtype=Any),
    target_orientation: wp.array2d(dtype=Any),
    errors: wp.array2d(dtype=wp.float64),
) -> None:
    """Compute target-minus-current translation and shared-frame angular error.

    Args:
        current_position: Measured translation rows.
        current_orientation: Measured orientation rows.
        target_position: Desired translation rows.
        target_orientation: Desired orientation rows.
        errors: Destination linear-then-angular error rows.
    """
    i = wp.tid()
    current_p, current_q = _read_pose(current_position, current_orientation, i)
    target_p, target_q = _read_pose(target_position, target_orientation, i)
    linear = target_p - current_p
    delta_q = target_q * wp.quat_inverse(current_q)
    if wp.isfinite(linear) and wp.isfinite(delta_q):
        angular = _shortest_rotation_vector(delta_q)
        for component in range(3):
            errors[i, component] = linear[component]
            errors[i, component + 3] = angular[component]
    else:
        for component in range(6):
            errors[i, component] = wp.float64(wp.nan)


def _transform(
    a_position: list | np.ndarray | wp.array,
    a_orientation: list | np.ndarray | wp.array,
    b_position: list | np.ndarray | wp.array,
    b_orientation: list | np.ndarray | wp.array,
    *,
    relative: bool,
) -> tuple[wp.array, wp.array]:
    """Launch the pose composition or relative transform kernel.

    Args:
        a_position: First position operand.
        a_orientation: First quaternion operand.
        b_position: Second position operand.
        b_orientation: Second quaternion operand.
        relative: Whether to express the second pose in the first pose's frame.

    Returns:
        Position and orientation Warp arrays in the broadcast shape.

    Raises:
        TypeError: An input does not have a real numeric dtype.
        ValueError: An input shape is invalid or the devices or batch sizes are incompatible.
    """
    operands, count, batched = _prepare_arrays((a_position, 3), (a_orientation, 4), (b_position, 3), (b_orientation, 4))
    return _launch_pose_kernel(_transform_kernel, [*operands, relative], operands[0].device, count, batched)


def _launch_pose_kernel(kernel: Any, inputs: list, device: Any, count: int, batched: bool) -> tuple[wp.array, wp.array]:
    """Allocate pose outputs and launch a Warp kernel for the prepared operands.

    Args:
        kernel: Warp kernel that writes position and quaternion arrays.
        inputs: Prepared kernel inputs.
        device: Device shared by all operands.
        count: Broadcast pose count.
        batched: Whether to retain a batch axis.

    Returns:
        Position and orientation Warp arrays on the selected device.
    """
    positions = wp.empty((count, 3), dtype=wp.float64, device=device)
    orientations = wp.empty((count, 4), dtype=wp.float64, device=device)
    if count:
        wp.launch(kernel, dim=count, inputs=inputs, outputs=[positions, orientations], device=device)
    return (positions, orientations) if batched else (positions.reshape((3,)), orientations.reshape((4,)))


@ovpc.profile(name="pose_arrays.compose_poses", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def compose_poses(
    parent_position: list | np.ndarray | wp.array,
    parent_orientation_xyzw: list | np.ndarray | wp.array,
    local_position: list | np.ndarray | wp.array,
    local_orientation_xyzw: list | np.ndarray | wp.array,
) -> tuple[wp.array, wp.array]:
    """Compose parent-to-world and local-to-parent transforms.

    Inputs on the same device broadcast single rows. Lists and NumPy arrays use CPU.
    Quaternions are normalized and zero quaternions represent identity.

    Args:
        parent_position: Parent frame translation in world coordinates, shaped (3,) or (N, 3).
        parent_orientation_xyzw: Parent frame rotation, shaped (4,) or (N, 4).
        local_position: Translation in parent coordinates and the same units, shaped (3,) or (N, 3).
        local_orientation_xyzw: Rotation in parent coordinates, shaped (4,) or (N, 4).

    Returns:
        World position and orientation as float64 Warp arrays on the input device.
        Results keep a batch axis if any input has one. Nonfinite inputs or
        translations outside the finite range produce NaNs for the corresponding pose.

    Raises:
        TypeError: An input does not have a real numeric dtype.
        ValueError: An input shape is invalid or the devices or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import compose_poses

            >>> position, orientation = compose_poses([2, 0, 0], [0, 0, 0, 1], [0.5, 0, 0], [0, 0, 0, 1])
            >>> position.numpy().tolist()
            [2.5, 0.0, 0.0]
    """
    return _transform(parent_position, parent_orientation_xyzw, local_position, local_orientation_xyzw, relative=False)


@ovpc.profile(name="pose_arrays.relative_pose", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def relative_pose(
    reference_position: list | np.ndarray | wp.array,
    reference_orientation_xyzw: list | np.ndarray | wp.array,
    position: list | np.ndarray | wp.array,
    orientation_xyzw: list | np.ndarray | wp.array,
) -> tuple[wp.array, wp.array]:
    """Express a pose in the local coordinates of a reference frame.

    Inputs on the same device broadcast single rows. Lists and NumPy arrays use CPU.
    Quaternions are normalized and zero quaternions represent identity.

    Args:
        reference_position: Reference position in the shared frame, shaped (3,) or (N, 3).
        reference_orientation_xyzw: Reference rotation in the shared frame, shaped (4,) or (N, 4).
        position: Position in the same frame and units, shaped (3,) or (N, 3).
        orientation_xyzw: Rotation in the shared frame, shaped (4,) or (N, 4).

    Returns:
        Local position and orientation as float64 Warp arrays on the input device.
        Results keep a batch axis if any input has one. Nonfinite inputs or
        translations outside the finite range produce NaNs for the corresponding pose.

    Raises:
        TypeError: An input does not have a real numeric dtype.
        ValueError: An input shape is invalid or the devices or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import relative_pose

            >>> position, orientation = relative_pose([2, 0, 0], [0, 0, 0, 1], [2.5, 0, 0], [0, 0, 0, 1])
            >>> position.numpy().tolist()
            [0.5, 0.0, 0.0]
    """
    return _transform(reference_position, reference_orientation_xyzw, position, orientation_xyzw, relative=True)


@ovpc.profile(
    name="pose_arrays.compute_pose_error", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def compute_pose_error(
    current_position: list | np.ndarray | wp.array,
    current_orientation_xyzw: list | np.ndarray | wp.array,
    target_position: list | np.ndarray | wp.array,
    target_orientation_xyzw: list | np.ndarray | wp.array,
) -> wp.array:
    """Compute a geometric pose error in the shared reference frame.

    Inputs on the same device broadcast single rows. Lists and NumPy arrays use CPU.
    Quaternions are normalized and zero quaternions represent identity.

    Args:
        current_position: Measured position, shaped (3,) or (N, 3).
        current_orientation_xyzw: Measured rotation, shaped (4,) or (N, 4).
        target_position: Desired position in the same frame and units, shaped (3,) or (N, 3).
        target_orientation_xyzw: Desired rotation in the same frame, shaped (4,) or (N, 4).

    Returns:
        A float64 Warp array on the input device. The shape is (6,) for unbatched
        inputs and (N, 6) if any input has a batch axis. Translation precedes
        the shortest rotation vector in radians. Both are in the shared frame.
        Nonfinite inputs or differences outside the finite range produce NaN rows.

    Raises:
        TypeError: An input does not have a real numeric dtype.
        ValueError: An input shape is invalid or the devices or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import compute_pose_error

            >>> compute_pose_error([0, 0, 0], [0, 0, 0, 1], [0.5, 0, 0], [0, 0, 0, 1]).numpy().tolist()
            [0.5, 0.0, 0.0, 0.0, 0.0, 0.0]
    """
    operands, count, batched = _prepare_arrays(
        (current_position, 3), (current_orientation_xyzw, 4), (target_position, 3), (target_orientation_xyzw, 4)
    )
    device = operands[0].device
    errors = wp.empty((count, 6), dtype=wp.float64, device=device)
    if count:
        wp.launch(_pose_error_kernel, dim=count, inputs=list(operands), outputs=[errors], device=device)
    return errors if batched else errors.reshape((6,))


@ovpc.profile(name="pose_arrays.invert_pose", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX)
def invert_pose(
    position: list | np.ndarray | wp.array, orientation_xyzw: list | np.ndarray | wp.array
) -> tuple[wp.array, wp.array]:
    """Invert rigid transforms that map local coordinates into a parent frame.

    Single rows broadcast. Inputs must share a device. Host inputs use CPU.
    Quaternions are normalized and zero quaternions represent identity.

    Args:
        position: Translation shaped (3,) or (N, 3).
        orientation_xyzw: Rotation shaped (4,) or (N, 4).

    Returns:
        Inverse positions and XYZW orientations as float64 Warp arrays on the input
        device. An explicit batch axis is retained. Invalid rows produce NaNs.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: Input shapes, devices, or batch sizes are incompatible.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import invert_pose

            >>> position, orientation = invert_pose([2, 0, 0], [0, 0, 0, 1])
            >>> float(position.numpy()[0])
            -2.0
    """
    operands, count, batched = _prepare_arrays((position, 3), (orientation_xyzw, 4))
    return _launch_pose_kernel(_invert_kernel, list(operands), operands[0].device, count, batched)


@ovpc.profile(
    name="pose_arrays.interpolate_poses", category="isaacsim.common.math", modes=ovpc.InstrumentationMode.NVTX
)
def interpolate_poses(
    start_position: list | np.ndarray | wp.array,
    start_orientation_xyzw: list | np.ndarray | wp.array,
    end_position: list | np.ndarray | wp.array,
    end_orientation_xyzw: list | np.ndarray | wp.array,
    fraction: float,
) -> tuple[wp.array, wp.array]:
    """Interpolate positions linearly and orientations along the shortest arc.

    Single rows broadcast. Inputs must share a device. Host inputs use CPU.
    Quaternions are normalized and zero quaternions represent identity.

    Args:
        start_position: Starting position shaped (3,) or (N, 3).
        start_orientation_xyzw: Starting rotation shaped (4,) or (N, 4).
        end_position: Ending position in the same frame and units, shaped (3,) or (N, 3).
        end_orientation_xyzw: Ending rotation shaped (4,) or (N, 4).
        fraction: Shared interpolation fraction in [0, 1].

    Returns:
        Interpolated positions and XYZW orientations as float64 Warp arrays on the
        input device. An explicit batch axis is retained. Invalid rows produce NaNs.

    Raises:
        TypeError: An input dtype is not real numeric.
        ValueError: The fraction, shapes, devices, or batch sizes are invalid.

    Example:

        .. code-block:: python

            >>> from isaacsim.common.math import interpolate_poses

            >>> position, orientation = interpolate_poses([0, 0, 0], [0, 0, 0, 1], [2, 0, 0], [0, 0, 0, 1], 0.25)
            >>> position.numpy().tolist()
            [0.5, 0.0, 0.0]
    """
    fraction = _fraction(fraction)
    operands, count, batched = _prepare_arrays(
        (start_position, 3), (start_orientation_xyzw, 4), (end_position, 3), (end_orientation_xyzw, 4)
    )
    return _launch_pose_kernel(
        _interpolate_pose_kernel, [*operands, wp.float64(fraction)], operands[0].device, count, batched
    )
