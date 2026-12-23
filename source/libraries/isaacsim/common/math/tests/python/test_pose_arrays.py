# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify the scalar-component Warp pose APIs on CPU and CUDA."""

from __future__ import annotations

import math

import numpy as np
import pytest
import warp as wp
from isaacsim.common.math import compose_poses, compute_pose_error, relative_pose
from scipy.spatial.transform import Rotation

_DEVICES = ("cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")))


@pytest.mark.parametrize("device", _DEVICES)
def test_compose_and_relative_pose_broadcast_mixed_dtypes(device: str) -> None:
    """Round-trip a batch of local poses with independently broadcast position and orientation."""
    parent_position = wp.array([2, -3, 4], dtype=wp.int32, device=device)
    parent_rotations = Rotation.from_euler("z", [90, -90], degrees=True)
    parent_orientation = wp.array(parent_rotations.as_quat(), dtype=wp.float64, device=device)
    local_position = wp.array([[1, 0, 2], [0, 1, -2]], dtype=wp.float32, device=device)
    local_rotation = Rotation.from_euler("x", 90, degrees=True)
    local_orientation = wp.array(local_rotation.as_quat(), dtype=wp.float64, device=device)

    position, orientation = compose_poses(parent_position, parent_orientation, local_position, local_orientation)
    assert position.device == orientation.device == parent_position.device
    assert position.dtype == orientation.dtype == wp.float64
    np.testing.assert_allclose(
        position.numpy(), parent_rotations.apply(local_position.numpy()) + [2, -3, 4], atol=1e-14
    )
    np.testing.assert_allclose(orientation.numpy(), (parent_rotations * local_rotation).as_quat(), atol=1e-14)

    local, rotation = relative_pose(parent_position, parent_orientation, position, orientation)
    np.testing.assert_allclose(local.numpy(), local_position.numpy(), atol=1e-14)
    np.testing.assert_allclose(rotation.numpy(), np.broadcast_to(local_orientation.numpy(), (2, 4)), atol=1e-14)


@pytest.mark.parametrize("device", _DEVICES)
def test_pose_error_uses_shared_axes_and_canonical_half_turn(device: str) -> None:
    """Distinguish shared-frame error from local-frame error and handle quaternion sign."""
    current = wp.array([0, 0, 1, 1], dtype=wp.float64, device=device)
    targets = wp.array([[1, 0, 0, 1], [-1, 0, 0, -1]], dtype=wp.float64, device=device)
    origin = wp.zeros(3, dtype=wp.float64, device=device)
    translations = wp.array([1, 2, -2], dtype=wp.float64, device=device)
    errors = compute_pose_error(origin, current, translations, targets)
    component = 2 * math.pi / (3 * math.sqrt(3))
    expected = [1, 2, -2, component, component, -component]
    np.testing.assert_allclose(errors.numpy(), [expected, expected], atol=1e-14)
    assert errors.device == origin.device

    identity = wp.array([0, 0, 0, 1], dtype=wp.float64, device=device)
    half_turns = wp.array([[0, 0, 1, 0], [0, 0, -1, 0]], dtype=wp.float64, device=device)
    errors = compute_pose_error(origin, identity, origin, half_turns)
    np.testing.assert_allclose(errors.numpy(), [[0, 0, 0, 0, 0, math.pi]] * 2, atol=1e-14)


@pytest.mark.parametrize("device", _DEVICES)
def test_pose_normalization_and_invalid_rows(device: str) -> None:
    """Normalize extreme finite rotations and propagate invalid rows on the input device."""
    origin = wp.zeros(3, dtype=wp.float64, device=device)
    identity = wp.array([0, 0, 0, 1], dtype=wp.float64, device=device)
    rotations = wp.array(
        [[0, 0, 0, 0], [0, 0, 1e308, 1e308], [0, 0, 1e-320, 1e-320], [0, np.inf, 0, 1], [0, 0, 0, 1]],
        dtype=wp.float64,
        device=device,
    )
    positions = wp.array([[1, 0, 0]] * 4 + [[np.nan, 0, 0]], dtype=wp.float64, device=device)
    for transform in (compose_poses, relative_pose):
        position, orientation = transform(origin, rotations, positions, identity)
        sign = 1 if transform is compose_poses else -1
        np.testing.assert_allclose(position.numpy()[:3], [[1, 0, 0], [0, sign, 0], [0, sign, 0]], atol=1e-14)
        assert np.isnan(position.numpy()[3:]).all()
        assert np.isnan(orientation.numpy()[3:]).all()
    error = compute_pose_error(origin, identity, positions, rotations)
    np.testing.assert_allclose(error.numpy()[:3, -1], [0, math.pi / 2, math.pi / 2], atol=1e-14)
    assert np.isnan(error.numpy()[3:]).all()


def test_pose_arrays_accept_lists_numpy_and_empty_batches() -> None:
    """Keep the distinction between a one-row batch, a scalar pose, and an empty batch."""
    identity = [0, 0, 0, 1]
    position, orientation = compose_poses([2, 0, 0], np.array(identity), [1, 0, 0], identity)
    assert position.shape == (3,)
    assert orientation.shape == (4,)
    assert position.device.is_cpu
    np.testing.assert_equal(position.numpy(), [3, 0, 0])

    position, orientation = relative_pose([2, 0, 0], identity, [[3, 0, 0]], identity)
    assert position.shape == (1, 3)
    assert orientation.shape == (1, 4)
    np.testing.assert_equal(position.numpy(), [[1, 0, 0]])

    position, orientation = compose_poses([0, 0, 0], identity, np.empty((0, 3)), identity)
    assert position.shape == (0, 3)
    assert orientation.shape == (0, 4)
    assert compute_pose_error([0, 0, 0], identity, [0, 0, 0], np.empty((0, 4))).shape == (0, 6)


def test_pose_arrays_validate_operand_metadata() -> None:
    """Report bad shapes, nonnumeric dtype, and incompatible batch sizes synchronously."""
    identity = [0, 0, 0, 1]
    with pytest.raises(ValueError, match="Expected shape"):
        compose_poses([0, 0], identity, [0, 0, 0], identity)
    with pytest.raises(TypeError, match="real numeric"):
        relative_pose([0, 0, 0], identity, [0, 0, 0], [False] * 4)
    with pytest.raises(ValueError, match="cannot broadcast"):
        compute_pose_error(np.zeros((2, 3)), identity, [0, 0, 0], np.zeros((3, 4)))


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")
def test_pose_arrays_keep_strided_cuda_batches_on_device_during_capture() -> None:
    """Run the pose kernels within a CUDA graph without reading or copying inputs to the host."""
    with wp.ScopedDevice("cuda:0"):
        position = wp.array([[0, 0, 0], [10, 10, 10], [2, 0, 0]], dtype=wp.float64)[::2]
        identity = wp.array([0, 0, 0, 1], dtype=wp.float64)
        local = wp.array([1, 0, 0], dtype=wp.float64)
        with pytest.raises(ValueError, match="same device"):
            compose_poses(position, identity, [1, 0, 0], identity)

        posed, oriented = compose_poses(position, identity, local, identity)
        relative_pose(position, identity, posed, oriented)
        compute_pose_error(position, identity, posed, oriented)
        with wp.ScopedCapture() as capture:
            posed, oriented = compose_poses(position, identity, local, identity)
            recovered, orientation = relative_pose(position, identity, posed, oriented)
            error = compute_pose_error(position, identity, posed, oriented)
        wp.capture_launch(capture.graph)
        assert recovered.device == orientation.device == error.device == position.device
        np.testing.assert_equal(recovered.numpy(), [[1, 0, 0], [1, 0, 0]])
        np.testing.assert_equal(orientation.numpy(), [[0, 0, 0, 1]] * 2)
        np.testing.assert_equal(error.numpy(), [[1, 0, 0, 0, 0, 0]] * 2)
