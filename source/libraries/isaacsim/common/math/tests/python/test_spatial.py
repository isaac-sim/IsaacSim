# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check spatial transformations against independent rigid-point kinematics."""

from __future__ import annotations

import numpy as np
import pytest
import warp as wp
from isaacsim.common.math import (
    rotate_jacobian,
    shift_jacobian,
    transform_spatial_velocity,
    transform_spatial_wrench,
)
from scipy.spatial.transform import Rotation

_DEVICES = ("cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")))


@pytest.mark.parametrize("device", _DEVICES)
def test_spatial_jacobians_match_rigid_point_velocities(device: str) -> None:
    """Check broadcasting, signs, order, normalized rotations, and independent storage."""
    rng = np.random.default_rng(845)
    jacobians = rng.normal(size=(2, 5, 6, 7))
    offsets = rng.normal(size=(5, 3))
    rotations = Rotation.random(5, random_state=rng)
    rates = rng.normal(size=(2, 5, 7))
    original = jacobians.copy()
    source = wp.array(jacobians, device=device)
    shifted = shift_jacobian(source, wp.array(offsets, device=device))
    rotated = rotate_jacobian(shifted, wp.array(rotations.as_quat() * 3, device=device))
    assert shifted.device == rotated.device == source.device
    assert shifted.dtype == rotated.dtype == wp.float64
    assert source.ptr != shifted.ptr != rotated.ptr
    rotated_values = rotated.numpy()
    for batch in range(2):
        for index in range(5):
            velocity = jacobians[batch, index] @ rates[batch, index]
            expected_linear = rotations[index].apply(velocity[:3] + np.cross(velocity[3:], offsets[index]))
            expected_angular = rotations[index].apply(velocity[3:])
            expected = np.r_[expected_linear, expected_angular]
            np.testing.assert_allclose(rotated_values[batch, index] @ rates[batch, index], expected, atol=1e-14)
            np.testing.assert_allclose(
                transform_spatial_velocity(
                    velocity, offset=offsets[index], orientation_xyzw=rotations[index].as_quat()
                ).numpy(),
                expected,
                atol=1e-14,
            )
    np.testing.assert_array_equal(source.numpy(), original)


def test_velocity_batch_and_shift_inverse() -> None:
    """Broadcast a single velocity over frames and invert shifts and rotations."""
    velocity = np.array([1, 2, 3, 0.2, -0.3, 0.4])
    q = Rotation.from_euler("xyz", [[0.4, -0.2, 0.8], [-0.3, 0.2, 0.1]])
    r = np.array([[0.1, 0.2, -0.4], [0.3, -0.2, 0.5]])
    moved = transform_spatial_velocity(velocity, offset=r, orientation_xyzw=q.as_quat())
    returned = transform_spatial_velocity(moved, offset=-q.apply(r), orientation_xyzw=q.inv().as_quat())
    np.testing.assert_allclose(returned.numpy(), np.tile(velocity, (2, 1)), atol=1e-14)
    j = np.eye(6)
    np.testing.assert_allclose(shift_jacobian(shift_jacobian(j, r), -r).numpy(), np.tile(j, (2, 1, 1)))


def test_spatial_wrench_moves_torque_reference_point() -> None:
    """A ten-newton force along +Y at +0.1 m X creates positive Z torque about the origin."""
    wrench = transform_spatial_wrench([0, 10, 0, 0, 0, 0], offset=[-0.1, 0, 0])
    np.testing.assert_allclose(wrench.numpy(), [0, 10, 0, 0, 0, 1])


@pytest.mark.parametrize("device", _DEVICES)
def test_spatial_wrench_and_velocity_transform_preserves_power(device: str) -> None:
    """Broadcast forces and velocities over the same shifts and axis changes."""
    rng = np.random.default_rng(174)
    wrenches = rng.normal(size=(3, 6))
    velocities = rng.normal(size=(2, 1, 6))
    offsets = rng.normal(size=(3, 3))
    rotations = Rotation.random(2, random_state=rng).as_quat()[:, None, :]

    frame = {"offset": wp.array(offsets, device=device), "orientation_xyzw": wp.array(rotations, device=device)}
    shifted_wrenches = transform_spatial_wrench(wp.array(wrenches, device=device), **frame)
    shifted_velocities = transform_spatial_velocity(wp.array(velocities, device=device), **frame)
    assert shifted_wrenches.shape == (2, 3, 6)
    assert shifted_wrenches.dtype == wp.float64
    assert shifted_wrenches.device == shifted_velocities.device == frame["offset"].device
    np.testing.assert_allclose(
        np.sum(shifted_wrenches.numpy() * shifted_velocities.numpy(), axis=-1),
        np.sum(wrenches * velocities, axis=-1),
        atol=1e-14,
    )


@pytest.mark.parametrize(
    "function,args,kwargs,error",
    [
        (shift_jacobian, (np.zeros((5, 2)), [0, 0, 0]), {}, ValueError),
        (shift_jacobian, (np.eye(6, dtype=complex), [0, 0, 0]), {}, TypeError),
        (shift_jacobian, (np.eye(6), [[0, 0, 0], [0, 0]]), {}, ValueError),
        (rotate_jacobian, (np.eye(6), [0, 0, 1]), {}, ValueError),
        (transform_spatial_velocity, ([1, 2, 3],), {}, ValueError),
        (transform_spatial_velocity, (np.zeros(6, dtype=bool),), {}, TypeError),
        (transform_spatial_wrench, (np.ones((2, 6)),), {"offset": np.zeros((3, 3))}, ValueError),
        (shift_jacobian, (np.zeros((2, 6, 1)), np.zeros((3, 3))), {}, ValueError),
        (shift_jacobian, (np.zeros((1, 1, 1, 6, 2)), [0, 0, 0]), {}, ValueError),
    ],
)
def test_spatial_inputs_fail_clearly(function: object, args: tuple, kwargs: dict, error: type[Exception]) -> None:
    """Reject unsupported dtypes, malformed shapes, and incompatible batch axes."""
    with pytest.raises(error):
        function(*args, **kwargs)


@pytest.mark.parametrize("device", _DEVICES)
def test_spatial_invalid_rows_and_zero_rotation(device: str) -> None:
    """Keep valid samples and emit NaNs for invalid columns, invalid rows, or overflow."""
    jacobians = np.eye(6)
    jacobians[0, 1] = np.inf
    j = wp.array(jacobians, device=device)
    offsets = wp.array([[0, 0, 0], [0, np.nan, 0]], device=device)
    orientations = wp.array([[0, 0, 0, 0], [0, np.inf, 0, 1]], device=device)
    for result in (shift_jacobian(j, offsets), rotate_jacobian(j, orientations)):
        values = result.numpy()
        assert np.isnan(values[1]).all()
        assert np.isnan(values[0, :, 1]).all()
        columns = [0, 2, 3, 4, 5]
        np.testing.assert_array_equal(values[0][:, columns], np.eye(6)[:, columns])
    vectors = wp.array([[0, 1e308, 0, 0, 0, 1e308], [0, 0, 0, 0, np.inf, 0]], device=device)
    assert np.isnan(transform_spatial_velocity(vectors, offset=wp.array([2, 0, 0], device=device)).numpy()).all()
    assert np.isnan(transform_spatial_wrench(vectors, offset=wp.array([-2, 0, 0], device=device)).numpy()).all()


@pytest.mark.parametrize("device", _DEVICES)
def test_spatial_defaults_and_empty_batches(device: str) -> None:
    """Keep the device and shape for defaults, zero-DOF Jacobians, and empty batches."""
    vectors = wp.array([1, 2, 3, 4, 5, 6], dtype=wp.int16, device=device)
    for transform in (transform_spatial_velocity, transform_spatial_wrench):
        default = transform(vectors)
        assert default.device == vectors.device and default.dtype == wp.float64
        np.testing.assert_array_equal(default.numpy(), vectors.numpy())
        empty = wp.empty((2, 1, 0, 6), dtype=wp.float32, device=device)
        assert transform(empty).shape == (2, 1, 0, 6)
    offsets = wp.zeros(3, dtype=wp.float32, device=device)
    orientations = wp.zeros(4, dtype=wp.float32, device=device)
    jacobians = wp.empty((3, 6, 0), dtype=wp.float32, device=device)
    assert shift_jacobian(jacobians, offsets).shape == (3, 6, 0)
    jacobians = wp.empty((0, 6, 2), dtype=wp.float32, device=device)
    assert rotate_jacobian(jacobians, orientations).shape == (0, 6, 2)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")
def test_spatial_cuda_graph_with_strided_and_broadcast_inputs() -> None:
    """Capture and replay all four helpers without transferring results to the host."""
    jacobians = wp.array(np.tile(np.eye(6), (2, 1, 1, 1)), device="cuda:0").transpose((0, 1, 3, 2))
    velocity = wp.array([0, 0, 0, 0, 0, 1], dtype=wp.float64, device="cuda:0")
    wrench = wp.array([0, 10, 0, 0, 0, 0], dtype=wp.float64, device="cuda:0")
    offsets = wp.array([[0.1, 0, 0], [-0.1, 0, 0]], dtype=wp.float64, device="cuda:0")
    rotations = wp.array([0, 0, 1, 0], dtype=wp.float64, device="cuda:0")

    with pytest.raises(ValueError, match="same device"):
        shift_jacobian(jacobians, [0, 0, 0])

    def transform() -> tuple[wp.array, wp.array, wp.array]:
        """Chain the Jacobian shift and rotation alongside the two spatial vectors."""
        return (
            rotate_jacobian(shift_jacobian(jacobians, offsets), rotations),
            transform_spatial_velocity(velocity, offset=offsets, orientation_xyzw=rotations),
            transform_spatial_wrench(wrench, offset=offsets, orientation_xyzw=rotations),
        )

    transform()
    with wp.ScopedCapture(device="cuda:0") as capture:
        jacobian, velocities, wrenches = transform()
    wp.capture_launch(capture.graph)

    np.testing.assert_allclose(jacobian.numpy()[:, :, 1, 5], [[-0.1, 0.1], [-0.1, 0.1]])
    np.testing.assert_allclose(velocities.numpy()[:, 1], [-0.1, 0.1])
    np.testing.assert_allclose(wrenches.numpy()[:, 5], [-1, 1])
