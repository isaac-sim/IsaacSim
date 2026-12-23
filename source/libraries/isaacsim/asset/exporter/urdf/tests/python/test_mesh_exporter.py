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
"""Tests for OBJ coordinate formatting and content-hash deduplication in the mesh exporter."""

from __future__ import annotations

import tempfile
import unittest

import numpy as np
from isaacsim.asset.exporter.urdf.converter.mesh_exporter import MeshExporter, _format_coordinate_lines
from pxr import Usd, UsdGeom, Vt


class TestFormatCoordinateLines(unittest.TestCase):
    """Verify numpy-built OBJ vertex lines match ``f"{x:.8f}"`` formatting."""

    def _assert_matches_percent_formatting(self, special: list[float]) -> None:
        values = np.random.default_rng(0).normal(scale=1e3, size=(1000, 3)).astype(np.float32)
        values.ravel()[: len(special)] = special
        expected = "".join(f"v {x:.8f} {y:.8f} {z:.8f}\n" for x, y, z in values.tolist())
        self.assertEqual("".join(_format_coordinate_lines("v", values)), expected)

    def test_large_float32_block_matches_percent_formatting(self) -> None:
        """Large float32 block matches percent formatting."""
        self._assert_matches_percent_formatting([-0.0, -4e-9, 0.001953125, 1e-45, 4.6e10])

    def test_non_finite_block_matches_percent_formatting(self) -> None:
        """Non-finite block matches percent formatting."""
        self._assert_matches_percent_formatting([float("nan"), float("inf"), -float("inf"), -0.0])


class TestMeshContentDeduplication(unittest.TestCase):
    """Verify meshes at different prim paths share an OBJ only when their content is identical."""

    def test_identical_meshes_share_one_reference(self) -> None:
        """Identical meshes share one reference and same-size meshes with a different point do not."""
        stage = Usd.Stage.CreateInMemory()
        points = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
        for path, mesh_points in (("/a", points), ("/b", points), ("/c", [*points[:2], (0.0, 1.0, 0.5)])):
            mesh = UsdGeom.Mesh.Define(stage, path)
            mesh.GetPointsAttr().Set(Vt.Vec3fArray(mesh_points))
            mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray([3]))
            mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray([0, 1, 2]))

        with tempfile.TemporaryDirectory() as mesh_dir:
            exporter = MeshExporter(mesh_dir)
            ref_a, ref_b, ref_c = (exporter.export_mesh(stage.GetPrimAtPath(path)) for path in ("/a", "/b", "/c"))

        self.assertEqual(ref_a, ref_b)
        self.assertNotEqual(ref_a, ref_c)
