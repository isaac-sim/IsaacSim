# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check Warp transforms against independent rotation and USD implementations."""

from __future__ import annotations

import math

import numpy as np
import pytest
import warp as wp
from isaacsim.common.math import (
    compose_poses,
    pose_from_matrix,
    pose_to_matrix,
    quaternion_from_rpy,
    quaternion_to_rotation_matrix,
    quaternion_to_rpy,
    rotate_by_quaternion,
    transform_point,
)
from scipy.spatial.transform import Rotation


def test_quaternions_to_rotation_matrices() -> None:
    """Convert strided batches to independent float64 column-vector matrices."""
    rotations = Rotation.random(6, random_state=14)
    storage = np.zeros((2, 3, 8), dtype=np.float32)
    quaternions = storage[..., ::2]
    quaternions[:] = 3.0 * rotations.as_quat().reshape(2, 3, 4)
    before = quaternions.copy()
    result = quaternion_to_rotation_matrix(quaternions)
    assert result.device.is_cpu and result.dtype == wp.float64
    matrices = result.numpy()
    expected = Rotation.from_quat(quaternions.reshape(-1, 4)).as_matrix().reshape(2, 3, 3, 3)

    assert matrices.dtype == np.float64
    np.testing.assert_allclose(matrices, expected, atol=1e-14)
    np.testing.assert_array_equal(quaternions, before)
    assert not np.shares_memory(matrices, quaternions)
    assert quaternion_to_rotation_matrix(np.empty((0, 4))).shape == (0, 3, 3)
    assert quaternion_to_rotation_matrix(np.empty((2, 0, 4))).shape == (2, 0, 3, 3)


def test_rotation_matrix_extreme_magnitudes_and_zero_policy() -> None:
    """Normalize nonzero quaternions safely and handle zero only when requested."""
    smallest = np.nextafter(0.0, 1.0)
    expected = Rotation.from_euler("z", math.pi / 2).as_matrix()
    for magnitude in (1e308, smallest):
        matrix = quaternion_to_rotation_matrix([0, 0, magnitude, magnitude]).numpy()
        np.testing.assert_allclose(matrix, expected, atol=1e-14)

    quaternions = [[0, 0, 0, 0], [0, 0, 1, 1]]
    matrices = quaternion_to_rotation_matrix(quaternions).numpy()
    np.testing.assert_allclose(matrices, [np.eye(3), expected], atol=1e-14)
    strict = quaternion_to_rotation_matrix(quaternions, zero_as_identity=False).numpy()
    assert np.isnan(strict[0]).all()
    np.testing.assert_allclose(strict[1], expected, atol=1e-14)


def test_rotation_matrix_rejects_bad_metadata_and_marks_invalid_rows() -> None:
    """Differentiate metadata errors from nonfinite device data."""
    with pytest.raises(ValueError, match="Expected shape"):
        quaternion_to_rotation_matrix([1, 0, 0])
    with pytest.raises(TypeError, match="real numeric"):
        quaternion_to_rotation_matrix([1j, 0, 0, 1])
    for excess_axes in (np.empty((2, 2, 2, 4)), np.empty((1, 2, 2, 2, 4)), wp.zeros((2, 2, 2, 4), device="cpu")):
        with pytest.raises(ValueError, match="at most 3 dimensions"):
            quaternion_to_rotation_matrix(excess_axes)
    matrices = quaternion_to_rotation_matrix([[0, np.nan, 0, 1], [0, np.inf, 0, 1]])
    assert np.isnan(matrices.numpy()).all()


@pytest.mark.parametrize("count", [0, 1])
def test_rotation_matrix_validates_boolean_option_for_any_batch_size(count: int) -> None:
    """Normalize NumPy booleans and reject other types even for empty batches."""
    quaternions = np.zeros((count, 4))
    result = quaternion_to_rotation_matrix(quaternions, zero_as_identity=np.bool_(False))
    assert result.shape == (count, 3, 3)
    assert np.isnan(result.numpy()).all()
    with pytest.raises(TypeError, match="zero_as_identity must be a boolean"):
        quaternion_to_rotation_matrix(quaternions, zero_as_identity="bad")


_DEVICES = ("cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")))


@pytest.mark.parametrize("device", _DEVICES)
def test_matrices_preserve_rotations_and_composition(device: str) -> None:
    """Round-trip a batch of rigid transforms including half turns on the input device."""
    rotations = Rotation.random(25, random_state=71)
    quaternions = np.vstack((rotations.as_quat(), np.eye(4)[:3], [0, 0, 0, 1]))
    p = wp.array(np.array([1.2, -2.3, 0.5]), device=device)
    q = wp.array(quaternions, device=device)
    matrices = pose_to_matrix(p, q)
    assert matrices.device == q.device
    assert matrices.shape == (len(quaternions), 4, 4)
    np.testing.assert_allclose(matrices.numpy()[:, :3, :3], Rotation.from_quat(quaternions).as_matrix(), atol=1e-12)
    p2, q2 = pose_from_matrix(matrices)
    assert p2.device == q2.device == q.device
    np.testing.assert_allclose(pose_to_matrix(p2, q2).numpy(), matrices.numpy(), atol=1e-12)

    local_p = wp.array(np.array([0.4, 0.2, -0.7]), device=device)
    local_q = wp.array(Rotation.from_euler("z", 0.4).as_quat(), device=device)
    world = compose_poses(p, q, local_p, local_q)
    np.testing.assert_allclose(
        pose_to_matrix(*world).numpy(), matrices.numpy() @ pose_to_matrix(local_p, local_q).numpy(), atol=1e-12
    )


@pytest.mark.parametrize("device", _DEVICES)
def test_rpy_convention_and_gimbal_lock(device: str) -> None:
    """Match SciPy fixed-axis XYZ rotations and use zero yaw at gimbal lock."""
    angles = np.array([[0.4, -0.2, 0.7], [0.3, math.pi / 2, -0.4], [0.7, -math.pi / 2, 0.5]])
    rpy = wp.array(angles, device=device)
    q = quaternion_from_rpy(rpy)
    assert q.device == rpy.device
    expected = Rotation.from_euler("xyz", angles).as_matrix()
    np.testing.assert_allclose(Rotation.from_quat(q.numpy()).as_matrix(), expected, atol=1e-12)
    recovered = quaternion_to_rpy(q)
    actual = recovered.numpy()
    np.testing.assert_allclose(actual[1:, 2], 0, atol=1e-12)
    np.testing.assert_allclose(Rotation.from_euler("xyz", actual).as_matrix(), expected, atol=1e-12)


def test_points_directions_and_usd_boundary() -> None:
    """Match USD row-vector operations after transposing the common column-vector matrix."""
    from pxr import Gf

    p = [2, 3, 4]
    q = quaternion_from_rpy([0.4, 0.2, -0.7])
    vector = [1, -0.5, 0.25]
    matrix = pose_to_matrix(p, q).numpy()
    usd = Gf.Matrix4d(matrix.T.tolist())
    np.testing.assert_allclose(transform_point(p, q, vector).numpy(), usd.Transform(Gf.Vec3d(*vector)), atol=1e-12)
    np.testing.assert_allclose(rotate_by_quaternion(q, vector).numpy(), usd.TransformDir(Gf.Vec3d(*vector)), atol=1e-12)
    assert np.linalg.norm(rotate_by_quaternion(q, vector).numpy()) == pytest.approx(np.linalg.norm(vector))


def test_transform_point_marks_nonfinite_result() -> None:
    """Represent an overflow in a transformed point as a NaN row."""
    assert np.isnan(transform_point([1e308, 0, 0], [0, 0, 0, 1], [1e308, 0, 0]).numpy()).all()


def test_nonrigid_matrices_produce_invalid_pose_rows() -> None:
    """Reject scale, shear, perspective, and reflection per row on the input device."""
    matrices = np.tile(np.eye(4), (6, 1, 1))
    matrices[1, 0, 0] = 2
    matrices[2, 0, 1] = 0.5
    matrices[3, 3, 0] = 0.25
    matrices[4, 1, 1] = -1
    matrices[5, 0, 3] = np.nan
    positions, quaternions = pose_from_matrix(matrices)
    np.testing.assert_equal(positions.numpy()[0], [0, 0, 0])
    np.testing.assert_equal(quaternions.numpy()[0], [0, 0, 0, 1])
    assert np.isnan(positions.numpy()[1:]).all()
    assert np.isnan(quaternions.numpy()[1:]).all()


@pytest.mark.parametrize("shape", [(3, 3), (3, 4), (2, 4, 3)])
def test_pose_from_matrix_rejects_invalid_shapes(shape: tuple[int, ...]) -> None:
    """Reject malformed shapes synchronously, before the kernel launches."""
    with pytest.raises(ValueError, match="Expected matrix shape"):
        pose_from_matrix(np.zeros(shape))


def test_pose_from_matrix_validates_dtype_before_shape() -> None:
    """Classify invalid numeric types consistently with other Warp operations."""
    with pytest.raises(TypeError, match="real numeric"):
        pose_from_matrix("bad")


@pytest.mark.parametrize("device", _DEVICES)
def test_pose_from_matrix_reads_strided_batches_without_copy(device: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Preserve a strided matrix batch as the kernel input."""
    data = np.tile(np.eye(4), (4, 1, 1))
    data[:, :3, 3] = np.arange(12).reshape(4, 3)
    storage = wp.array(data, device=device)
    view = storage[::2]
    original = wp.array.contiguous

    def reject_copy(value: wp.array) -> wp.array:
        assert value is not view, "A strided matrix batch must be passed directly to the kernel"
        return original(value)

    monkeypatch.setattr(wp.array, "contiguous", reject_copy)
    position, orientation = pose_from_matrix(view)
    assert position.device == orientation.device == view.device
    np.testing.assert_array_equal(position.numpy(), data[::2, :3, 3])
    np.testing.assert_array_equal(orientation.numpy(), [[0, 0, 0, 1]] * 2)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required")
def test_quaternion_matrices_keep_cuda_inputs_in_a_graph() -> None:
    """Convert strided scalar-first quaternions without a device readback, including invalid rows."""
    with wp.ScopedDevice("cuda:0"):
        storage = wp.array(np.asarray([[0, 0, 0, 1], [1, 0, 0, 0], [0, 0, 0, 0], [1, 0, 0, 0]], dtype=float))
        quaternions = storage[::2]
        quaternion_to_rotation_matrix(quaternions, rotation_format="wxyz", zero_as_identity=False)
        with wp.ScopedCapture() as capture:
            matrices = quaternion_to_rotation_matrix(quaternions, rotation_format="wxyz", zero_as_identity=False)
        wp.capture_launch(capture.graph)
        assert matrices.device == quaternions.device
        np.testing.assert_array_equal(matrices.numpy()[0], np.diag([-1, -1, 1]))
        assert np.isnan(matrices.numpy()[1]).all()
