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

from __future__ import annotations

import numpy as np
from pxr import Gf
from scipy.spatial.transform import Rotation


def _gf_quaternion_to_array(quaternion: Gf.Quatf | Gf.Quatd | Gf.Quaternion) -> np.ndarray:
    """Convert a Pixar Graphics Framework quaternion to a NumPy array.

    Args:
        quaternion: Pixar quaternion object to convert.

    Returns:
        NumPy array containing quaternion components in [w, x, y, z] format.
    """
    return np.array([quaternion.GetReal(), *quaternion.GetImaginary()], dtype=np.float32)


def _decompose_transform_matrices(matrices: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Decompose 4x4 transformation matrices into translations and orientations, as ``Gf.Transform`` does.

    Args:
        matrices: Transformation matrices acting on column vectors.

    Returns:
        A tuple of translations and quaternion orientations in [w, x, y, z] format. Translations are those of
        ``Gf.Transform.GetTranslation``; orientations agree with ``Gf.Transform.GetRotation().GetQuat()``,
        rounded to single precision, to within double-precision rounding.
    """
    count = matrices.shape[0]
    translations = matrices[:, :3, 3].astype(np.float64)
    quaternions = np.zeros((count, 4), dtype=np.float32)
    # Gf matrices act on row vectors: A is the transposed rotation block. Gf.Transform.SetMatrix keeps the polar
    # factor U = (A A^T)^(-1/2) A, with eigenvalues of A A^T below 1e-10 clamped and the sign of det(A)
    finite = np.isfinite(matrices).all(axis=(1, 2))
    a = np.where(finite[:, None, None], np.transpose(matrices[:, :3, :3], (0, 2, 1)), np.eye(3)).astype(np.float64)
    det_sign = np.where(np.linalg.det(a) < 0.0, -1.0, 1.0)
    eigenvalues, eigenvectors = np.linalg.eigh(a @ np.transpose(a, (0, 2, 1)))
    eps = 1e-10
    scales = det_sign[:, None] * np.where(eigenvalues < eps, eps, np.sqrt(np.maximum(eigenvalues, 0.0)))
    m = (eigenvectors / scales[:, None, :]) @ np.transpose(eigenvectors, (0, 2, 1)) @ a
    # quaternion of U as GfMatrix4d.ExtractRotationQuat computes it: largest diagonal element, then trace or axis
    rows = np.arange(count)
    diagonal = np.diagonal(m, axis1=1, axis2=2)
    trace = diagonal.sum(axis=1)
    i = np.where(
        diagonal[:, 0] > diagonal[:, 1],
        np.where(diagonal[:, 0] > diagonal[:, 2], 0, 2),
        np.where(diagonal[:, 1] > diagonal[:, 2], 1, 2),
    )
    j, k = (i + 1) % 3, (i + 2) % 3
    use_trace = trace > diagonal[rows, i]
    with np.errstate(divide="ignore", invalid="ignore"):
        r_trace = 0.5 * np.sqrt(np.maximum(trace + 1.0, 0.0))
        imaginary_trace = np.stack(
            (m[:, 1, 2] - m[:, 2, 1], m[:, 2, 0] - m[:, 0, 2], m[:, 0, 1] - m[:, 1, 0]), axis=1
        ) / (4.0 * r_trace[:, None])
        q = 0.5 * np.sqrt(np.maximum(diagonal[rows, i] - diagonal[rows, j] - diagonal[rows, k] + 1.0, 0.0))
        imaginary_axis = np.zeros_like(imaginary_trace)
        imaginary_axis[rows, i] = q
        imaginary_axis[rows, j] = (m[rows, i, j] + m[rows, j, i]) / (4.0 * q)
        imaginary_axis[rows, k] = (m[rows, k, i] + m[rows, i, k]) / (4.0 * q)
        r_axis = (m[rows, j, k] - m[rows, k, j]) / (4.0 * q)
    real = np.clip(np.where(use_trace, r_trace, r_axis), -1.0, 1.0)
    imaginary = np.where(use_trace[:, None], imaginary_trace, imaginary_axis)
    # Gf.Rotation keeps the quaternion as an axis and an angle in degrees; GetQuat rebuilds and normalizes it
    length = np.linalg.norm(imaginary, axis=1)
    rotated = length > 1e-10
    with np.errstate(invalid="ignore"):
        half_angle = np.radians(2.0 * np.degrees(np.arccos(real))) / 2.0
        axis = imaginary / np.where(rotated, length, 1.0)[:, None]
        batched = np.concatenate((np.cos(half_angle)[:, None], axis * np.sin(half_angle)[:, None]), axis=1)
        batched /= np.linalg.norm(batched, axis=1, keepdims=True)
    batched[~rotated] = (1.0, 0.0, 0.0, 0.0)
    quaternions[:] = batched
    # Gf itself decomposes the matrices where its Jacobi eigensolver and NumPy's could round to different results
    # that matter: non-finite values, eigenvalues near the 1e-10 clamp or far apart (strongly non-uniform scale),
    # and near-ties in the choice of branch
    tolerance = 1e-12
    sorted_diagonal = np.sort(diagonal, axis=1)
    near_tie = np.abs(trace - diagonal[rows, i]) < tolerance
    near_tie |= ~use_trace & (np.diff(sorted_diagonal, axis=1).min(axis=1) < tolerance)
    ill_conditioned = (eigenvalues[:, 0] < 1e3 * eps) | (eigenvalues[:, 0] < 1e-4 * eigenvalues[:, 2])
    for index in np.flatnonzero(~finite | near_tie | ill_conditioned):
        transform = Gf.Transform()
        transform.SetMatrix(Gf.Matrix4d(np.transpose(matrices[index]).tolist()))
        translations[index] = np.array(transform.GetTranslation())
        quaternions[index] = _gf_quaternion_to_array(transform.GetRotation().GetQuat())
    return translations, quaternions


def _compose_transform_matrices(translations: np.ndarray, orientations: np.ndarray) -> np.ndarray:
    """Compose 4x4 transformation matrices from translation vectors and quaternion orientations.

    Args:
        translations: Translation vectors for each transform.
        orientations: Quaternion orientations in [w, x, y, z] format.

    Returns:
        Array of 4x4 transformation matrices.
    """
    matrices = np.zeros((translations.shape[0], 4, 4), dtype=translations.dtype)
    matrices[:, :3, :3] = Rotation.from_quat(orientations[:, [1, 2, 3, 0]]).as_matrix()
    matrices[:, :3, 3] = translations
    matrices[:, 3, 3] = 1.0
    return matrices


def local_from_world(
    parent_transforms: np.ndarray, positions: np.ndarray, orientations: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Transform world coordinates to local coordinates relative to parent transforms.

    Args:
        parent_transforms: Parent transformation matrices.
        positions: World space positions to transform.
        orientations: World space orientations in quaternion format.

    Returns:
        A tuple of (local_translations, local_orientations) in the parent coordinate frame.
    """
    local_translations = np.zeros_like(positions)
    local_orientations = np.zeros_like(orientations)
    world_transforms = _compose_transform_matrices(positions, orientations)
    local_transforms = np.matmul(np.linalg.inv(np.transpose(parent_transforms, (0, 2, 1))), world_transforms)
    local_translations[:], local_orientations[:] = _decompose_transform_matrices(local_transforms)
    return local_translations, local_orientations


def world_from_local(
    parent_transforms: np.ndarray, translations: np.ndarray, orientations: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """Transform local coordinates to world coordinates using parent transforms.

    Args:
        parent_transforms: Parent transformation matrices.
        translations: Local space translations to transform.
        orientations: Local space orientations in quaternion format.

    Returns:
        A tuple of (world_positions, world_orientations) in world coordinate frame.
    """
    world_positions = np.zeros_like(translations)
    world_orientations = np.zeros_like(orientations)
    local_transforms = _compose_transform_matrices(translations, orientations)
    world_transforms = np.matmul(np.transpose(parent_transforms, (0, 2, 1)), local_transforms)
    world_positions[:], world_orientations[:] = _decompose_transform_matrices(world_transforms)
    return world_positions, world_orientations
