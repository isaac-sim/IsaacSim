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

"""Test suite for verifying Newton pip archive imports."""

import omni.kit.test


class TestPipArchive(omni.kit.test.AsyncTestCase):
    """Test that all Newton pip archive packages can be imported."""

    async def test_import_all(self) -> None:
        """Test importing all Newton-related packages."""
        import cbor2
        import mujoco
        import mujoco_warp
        import numpy as np

        nodes, weights = np.polynomial.legendre.leggauss(32)

        import newton

        self.assertEqual(nodes.shape, (32,))
        self.assertEqual(weights.shape, (32,))
        self.assertIsNotNone(cbor2)
        self.assertIsNotNone(mujoco)
        self.assertIsNotNone(mujoco_warp)
        self.assertIsNotNone(newton)

    async def test_solver_dependency_versions(self) -> None:
        """Verify the active Newton solver cohort and minimum Warp version."""
        import mujoco
        import mujoco_warp
        import newton
        import warp as wp

        for package, imported, expected in (
            ("newton", newton.__version__, "1.9.0"),
            ("mujoco-core", mujoco.__version__, "4.1.0"),
            ("mujoco-warp", mujoco_warp.__version__, "4.1.0"),
        ):
            with self.subTest(package=package):
                self.assertEqual(imported, expected)
        self.assertGreaterEqual(tuple(int(part) for part in wp.__version__.split(".")[:2]), (1, 20))

    async def test_converter_obj_reader_api(self) -> None:
        """Keep the OBJ reader API required by both bundled robot converters."""
        import tinyobjloader

        self.assertTrue(hasattr(tinyobjloader, "ObjReader"))
        self.assertTrue(hasattr(tinyobjloader, "ObjReaderConfig"))
        reader = tinyobjloader.ObjReader()
        parsed = reader.ParseFromString("v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", "", tinyobjloader.ObjReaderConfig())
        self.assertTrue(parsed, msg=reader.Error())
        self.assertEqual(len(reader.GetAttrib().vertices), 9)
        self.assertEqual(len(reader.GetShapes()[0].mesh.indices), 3)
