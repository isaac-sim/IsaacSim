# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check Warp inverse, interpolation, and orientation conversions."""

from __future__ import annotations

import math

import numpy as np
import pytest
import warp as wp
from isaacsim.common import math as common_math
from isaacsim.common.math import (
    compose_poses,
    interpolate_poses,
    interpolate_quaternions,
    inverse_quaternion,
    invert_pose,
    normalize_quaternion,
    quaternion_from_rotation_vector,
    quaternion_from_rpy,
    quaternion_to_rotation_vector,
    quaternion_to_rpy,
    relative_pose,
)
from scipy.spatial.transform import Rotation

_DEVICES = ("cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")))
_IDENTITY = [0, 0, 0, 1]


def test_pose_api_exports_array_operations() -> None:
    """Expose the Warp operations without introducing a public scalar pose container."""
    assert not {
        "Pose",
        "multiply_scalar_quaternions",
        "rotate_vector",
        "transform_direction",
        "invert_quaternion",
    } & set(common_math.__all__)


@pytest.mark.parametrize("device", _DEVICES)
def test_inverse_pose_broadcasts_and_recovers_identity(device: str) -> None:
    """Invert one orientation across a batch and compose the results on the input device."""
    p = wp.array(np.array([[1, 2, 5], [0, 2, 4]], dtype=float), device=device)
    q = wp.array(Rotation.from_euler("xyz", [0.2, -0.4, 0.5]).as_quat(), device=device)
    inv_p, inv_q = invert_pose(p, q)
    position, quat = compose_poses(p, q, inv_p, inv_q)
    assert position.device == quat.device == p.device
    np.testing.assert_allclose(position.numpy(), np.zeros((2, 3)), atol=1e-14)
    np.testing.assert_allclose(quat.numpy(), [_IDENTITY] * 2, atol=1e-14)


def test_relative_pose_of_large_coincident_frames() -> None:
    """Subtract translations before rotating to preserve an exactly coincident frame."""
    q = [0, 0, 1, 1]
    p = [1e308, -1e308, 1e308]
    position, orientation = relative_pose(p, q, p, q)
    np.testing.assert_allclose(position.numpy(), [0, 0, 0])
    np.testing.assert_allclose(orientation.numpy(), _IDENTITY)


@pytest.mark.parametrize("device", _DEVICES)
def test_pose_interpolation_shortest_arc_and_large_positions(device: str) -> None:
    """Interpolate a pose batch on its device without overflowing the translation difference."""
    p = wp.array(np.array([-1e308, 0, 0]), device=device)
    other = wp.array(np.array([[1e308, 0, 0], [1e308, 2, 0]]), device=device)
    q = wp.array(np.array(_IDENTITY, dtype=float), device=device)
    orientations = wp.array(np.array([[0, 0, 1, 0], [0, 0, -1, 0]], dtype=float), device=device)
    position, orientation = interpolate_poses(p, q, other, orientations, 0.5)
    assert position.device == orientation.device == p.device
    np.testing.assert_equal(position.numpy(), [[0, 0, 0], [0, 1, 0]])
    actual = Rotation.from_quat(orientation.numpy()).apply([[1, 0, 0]] * 2)
    np.testing.assert_allclose(np.abs(actual), [[0, 1, 0]] * 2, atol=1e-14)
    first, _ = interpolate_poses(p, q, other, orientations, 0.0)
    last, _ = interpolate_poses(p, q, other, orientations, 1.0)
    np.testing.assert_array_equal(first.numpy(), np.broadcast_to(p.numpy(), (2, 3)))
    np.testing.assert_array_equal(last.numpy(), other.numpy())


@pytest.mark.parametrize("fraction", [-1.0, 1.5, np.nan, np.inf, True, np.bool_(False), "half", 10**1000], ids=str)
def test_interpolation_rejects_invalid_fractions(fraction: object) -> None:
    """Validate the host fraction before dispatch."""
    with pytest.raises(ValueError, match="real number"):
        interpolate_quaternions(_IDENTITY, _IDENTITY, fraction)
    with pytest.raises(ValueError, match="real number"):
        interpolate_poses([0, 0, 0], _IDENTITY, [1, 0, 0], _IDENTITY, fraction)


@pytest.mark.parametrize("device", _DEVICES)
def test_rotation_vector_conversion_and_inversion(device: str) -> None:
    """Round-trip batched rotation vectors and invert the resulting unit quaternions."""
    vectors = np.array([[0, 0, 0], [0.1, 0.2, 0.3], [0, 0, math.pi / 2]])
    src = wp.array(vectors, device=device)
    q = quaternion_from_rotation_vector(src)
    assert q.device == src.device
    np.testing.assert_allclose(q.numpy(), Rotation.from_rotvec(vectors).as_quat(), atol=1e-14)
    np.testing.assert_allclose(quaternion_to_rotation_vector(q).numpy(), vectors, atol=1e-14)
    np.testing.assert_allclose(inverse_quaternion(q).numpy(), Rotation.from_rotvec(-vectors).as_quat(), atol=1e-14)


def test_quaternion_normalization_and_invalid_rotations() -> None:
    """Normalize extreme inputs and represent invalid rows with NaNs."""
    q = normalize_quaternion([[1e308] * 4, [0] * 4, [0, np.nan, 0, 1]]).numpy()
    np.testing.assert_allclose(q[:2], [[0.5] * 4, _IDENTITY])
    assert np.isnan(q[2]).all()
    assert np.isnan(quaternion_from_rotation_vector([1.5e308] * 3).numpy()).all()
    np.testing.assert_allclose(
        quaternion_to_rotation_vector([[0, 0, 1, 0], [0, 0, -1, 0]]).numpy(), [[0, 0, math.pi]] * 2
    )


@pytest.mark.parametrize("angle", [1e-4, 1.1])
@pytest.mark.parametrize("negate", [False, True])
def test_quaternion_interpolation_shortest_arc(angle: float, negate: bool) -> None:
    """Interpolate the same physical rotation across both quaternion signs."""
    start = Rotation.from_euler("z", 2.1)
    end = Rotation.from_euler("z", 2.1 + angle)
    result = interpolate_quaternions(start.as_quat(), (-1 if negate else 1) * end.as_quat(), 0.25).numpy()
    expected = Rotation.from_euler("z", 2.1 + angle / 4)
    np.testing.assert_allclose(Rotation.from_quat(result).as_matrix(), expected.as_matrix(), atol=1e-12)


@pytest.mark.parametrize("device", _DEVICES)
def test_inverse_quaternion_matches_algebraic_inverse(device: str) -> None:
    """Verify non-unit inverses, zero, nonfinite rows, and scaled arithmetic."""
    source = wp.array(
        np.array([[0, 0, 2, 0], [0, 0, 0, 0], [0, np.inf, 0, 1], [0, 0, 1e308, 1e308], [0, 0, 1e-320, 0]]),
        device=device,
    )
    result = inverse_quaternion(source)
    assert result.device == source.device
    actual = result.numpy()
    np.testing.assert_array_equal(actual[:2], [[0, 0, -0.5, 0], [0, 0, 0, 1]])
    assert np.isnan(actual[[2, 4]]).all()
    np.testing.assert_allclose(actual[3], [0, 0, -5e-309, 5e-309], rtol=1e-12, atol=0)


@pytest.mark.parametrize("device", _DEVICES)
def test_orientation_helpers_support_scalar_first_order(device: str) -> None:
    """Check the input and output component order of each orientation helper."""
    angles = np.array([[0.2, -0.5, 0.8], [-0.3, 0.2, 0.1]])
    expected = Rotation.from_euler("xyz", angles)
    xyzw = expected.as_quat()
    wxyz = np.roll(xyzw, 1, axis=-1)
    device_angles = wp.array(angles, device=device)
    device_vectors = wp.array(expected.as_rotvec(), device=device)
    quaternions = wp.array(wxyz, device=device)
    scaled = wp.array(2 * wxyz, device=device)
    orientation_from_rpy = quaternion_from_rpy(device_angles, rotation_format="wxyz")
    from_rotation_vector = quaternion_from_rotation_vector(device_vectors, rotation_format="wxyz")
    assert orientation_from_rpy.device == from_rotation_vector.device == quaternions.device
    np.testing.assert_allclose(orientation_from_rpy.numpy(), wxyz, atol=1e-14)
    np.testing.assert_allclose(from_rotation_vector.numpy(), wxyz, atol=1e-14)
    np.testing.assert_allclose(quaternion_to_rpy(quaternions, rotation_format="wxyz").numpy(), angles, atol=1e-14)
    np.testing.assert_allclose(
        quaternion_to_rotation_vector(quaternions, rotation_format="wxyz").numpy(), expected.as_rotvec(), atol=1e-14
    )
    np.testing.assert_allclose(normalize_quaternion(scaled, rotation_format="wxyz").numpy(), wxyz, atol=1e-14)
    inverted = inverse_quaternion(scaled, rotation_format="wxyz")
    np.testing.assert_allclose(inverted.numpy(), np.roll(expected.inv().as_quat(), 1, axis=-1) / 2, atol=1e-14)
    identity = wp.array(np.array([1.0, 0.0, 0.0, 0.0]), device=device)
    interpolated = interpolate_quaternions(identity, quaternions, 0.5, rotation_format="wxyz")
    np.testing.assert_allclose(
        interpolated.numpy(), np.roll(Rotation.from_rotvec(expected.as_rotvec() / 2).as_quat(), 1, axis=-1), atol=1e-14
    )


def test_orientation_rejects_unknown_rotation_format() -> None:
    """Report bad quaternion metadata before dispatch."""
    with pytest.raises(ValueError, match="rotation_format"):
        normalize_quaternion(_IDENTITY, rotation_format="zxyw")
