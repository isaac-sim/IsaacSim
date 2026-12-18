# SPDX-FileCopyrightText: Copyright (c) 2026 Karim Elmaaroufi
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

"""Verify the local/world pose conversions against Gf.Transform."""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.core.experimental.prims.impl import _transform
from pxr import Gf
from scipy.spatial.transform import Rotation


def _gf_reference(parent_transforms: np.ndarray, matrices: np.ndarray, local: bool) -> tuple[np.ndarray, np.ndarray]:
    """Convert each pose with Gf.Transform, one prim at a time.

    Args:
        parent_transforms: Parent transformation matrices, as USD stores them (row vectors).
        matrices: Transformation matrices of the prims acting on column vectors.
        local: Whether to convert world matrices to local ones (else local matrices to world ones).

    Returns:
        A tuple of translations and quaternion orientations in [w, x, y, z] format.
    """
    translations = np.zeros((len(matrices), 3), dtype=np.float64)
    orientations = np.zeros((len(matrices), 4), dtype=np.float32)
    for i in range(len(matrices)):
        if local:
            matrix = np.matmul(np.linalg.inv(np.transpose(parent_transforms[i])), matrices[i])
        else:
            matrix = np.matmul(np.transpose(parent_transforms[i]), matrices[i])
        transform = Gf.Transform()
        transform.SetMatrix(Gf.Matrix4d(np.transpose(matrix).tolist()))
        quaternion = transform.GetRotation().GetQuat()
        translations[i] = np.array(transform.GetTranslation())
        orientations[i] = np.array([quaternion.GetReal(), *quaternion.GetImaginary()], dtype=np.float32)
    return translations, orientations


def _orientations(rng: np.random.Generator, count: int) -> np.ndarray:
    """Draw unit quaternions in [w, x, y, z] format, with half-turn and near-identity rotations first.

    Args:
        rng: Random number generator.
        count: Number of quaternions.

    Returns:
        Unit quaternions.
    """
    quaternions = rng.normal(size=(count, 4))
    special = [
        [1.0, 0.0, 0.0, 0.0],
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
        [0.0, 0.7071068, 0.7071068, 0.0],
        [0.0, 0.7071068, -0.7071068, 0.0],
        [-0.5, 0.5, -0.5, 0.5],
    ]
    quaternions[: len(special)] = special
    near_identity = Rotation.from_rotvec(rng.normal(size=(100, 3)) * 1e-5).as_quat()[:, [3, 0, 1, 2]]
    quaternions[len(special) : len(special) + 100] = near_identity
    return quaternions / np.linalg.norm(quaternions, axis=1, keepdims=True)


def _parent_transforms(rng: np.random.Generator, count: int, kind: str) -> np.ndarray:
    """Draw parent local-to-world matrices as USD stores them (row vectors, translation in the last row).

    Args:
        rng: Random number generator.
        count: Number of matrices.
        kind: One of ``translated``, ``rotated``, ``scaled`` or ``reflected``.

    Returns:
        Parent transformation matrices.
    """
    parents = np.tile(np.eye(4), (count, 1, 1))
    if kind != "translated":
        parents[:, :3, :3] = Rotation.random(count, random_state=rng).as_matrix().transpose(0, 2, 1)
    if kind == "scaled":
        parents[:, :3, :3] *= rng.uniform(0.2, 3.0, (count, 1, 3))
    if kind == "reflected":
        parents[:, 0, :3] *= -1.0
    parents[:, 3, :3] = rng.uniform(-60.0, 60.0, (count, 3))
    return parents.astype(np.float32)


class TestTransform(omni.kit.test.AsyncTestCase):
    """Test the pose conversions."""

    async def test_conversions_match_gf_transform(self) -> None:
        """Match Gf.Transform: identical translations, and quaternions within double-precision rounding."""
        rng = np.random.default_rng(0)
        count = 500
        for dtype in (np.float32, np.float64):
            for kind in ("translated", "rotated", "scaled", "reflected"):
                parents = _parent_transforms(rng, count, kind)
                positions = (parents[:, 3, :3] + rng.uniform(-3.0, 3.0, (count, 3))).astype(dtype)
                orientations = _orientations(rng, count).astype(dtype)
                matrices = _transform._compose_transform_matrices(positions, orientations)
                for function, local in ((_transform.local_from_world, True), (_transform.world_from_local, False)):
                    with self.subTest(dtype=np.dtype(dtype).name, parents=kind, function=function.__name__):
                        translations, quaternions = function(parents, positions, orientations)
                        expected_translations, expected_quaternions = _gf_reference(parents, matrices, local)
                        self.assertEqual(translations.dtype, dtype)
                        self.assertEqual(quaternions.dtype, dtype)
                        np.testing.assert_array_equal(translations, expected_translations.astype(dtype))
                        # Near the identity, Gf.Rotation's arccos/cos round trip turns double-precision rounding
                        # into differences of about 1e-10; allow one single-precision step on top of that
                        np.testing.assert_allclose(quaternions, expected_quaternions, rtol=1.2e-7, atol=1e-9)

    async def test_edge_cases_match_gf_transform(self) -> None:
        """Match Gf.Transform exactly for non-finite, tiny or strongly non-uniform scales, and half-turn ties."""
        rng = np.random.default_rng(1)
        count = 32
        orientations = Rotation.random(count, random_state=rng).as_quat()[:, [3, 0, 1, 2]].astype(np.float32)
        positions = rng.uniform(-3.0, 3.0, (count, 3)).astype(np.float32)
        cases = {}
        for scale in (1e-6, 1e-5, 1e-3, 1e-2):
            parents = np.tile(np.eye(4), (count, 1, 1))
            parents[:, :3, :3] = Rotation.random(count, random_state=rng).as_matrix()
            parents[:, 0, :3] *= scale
            parents[:, 3, :3] = 5.0
            cases[f"scale {scale}"] = (parents.astype(np.float32), positions, orientations)
        parents = np.tile(np.eye(4), (count, 1, 1)).astype(np.float32)
        parents[:, 3, :3] = 5.0
        cases["non-finite parent"] = (
            np.where(np.arange(count)[:, None, None] == 3, np.nan, parents),
            positions,
            orientations,
        )
        half_turns = np.array(
            [
                [0.0, 0.70710677, 0.70710677, 0.0],
                [0.0, 0.70710677, -0.70710677, 0.0],
                [0.0, 0.57735026, 0.57735026, 0.57735026],
            ],
            dtype=np.float32,
        )
        cases["half-turn ties"] = (parents[:3], positions[:3], half_turns)
        for name, (parents, positions, orientations) in cases.items():
            matrices = _transform._compose_transform_matrices(positions, orientations)
            functions = [(_transform.world_from_local, False)]
            if np.isfinite(parents).all():
                functions.append((_transform.local_from_world, True))
            for function, local in functions:
                with self.subTest(case=name, function=function.__name__):
                    translations, quaternions = function(parents, positions, orientations)
                    expected_translations, expected_quaternions = _gf_reference(parents, matrices, local)
                    np.testing.assert_array_equal(translations, expected_translations.astype(np.float32))
                    np.testing.assert_array_equal(quaternions, expected_quaternions)

    async def test_empty_input(self) -> None:
        """Return empty arrays for no prims."""
        parents = np.zeros((0, 4, 4), dtype=np.float32)
        positions = np.zeros((0, 3), dtype=np.float32)
        orientations = np.zeros((0, 4), dtype=np.float32)
        for function in (_transform.local_from_world, _transform.world_from_local):
            translations, quaternions = function(parents, positions, orientations)
            self.assertEqual(translations.shape, (0, 3))
            self.assertEqual(quaternions.shape, (0, 4))
