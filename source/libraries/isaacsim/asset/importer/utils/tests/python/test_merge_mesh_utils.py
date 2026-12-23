# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify optimizer failure propagation and standalone mesh merging."""

from __future__ import annotations

import unittest
from unittest.mock import Mock, patch

from isaacsim.asset.importer.utils.impl import importer_utils, merge_mesh_utils
from pxr import Usd, UsdGeom, UsdPhysics


class TestMergeMeshUtils(unittest.TestCase):
    """Exercise importer mesh operations on real USD stages."""

    def setUp(self) -> None:
        self.stage = Usd.Stage.CreateInMemory()
        body = UsdGeom.Xform.Define(self.stage, "/Body")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        self.mesh_paths = ["/Body/A", "/Body/B"]
        self.points = []
        for index, path in enumerate(self.mesh_paths):
            points = [(index * 2, 0, 0), (index * 2 + 1, 0, 0), (index * 2, 1, 0)]
            self.points.extend(points)
            mesh = UsdGeom.Mesh.Define(self.stage, path)
            mesh.CreatePointsAttr(points)
            mesh.CreateFaceVertexCountsAttr([3])
            mesh.CreateFaceVertexIndicesAttr([0, 1, 2])

    def test_validate_mesh_decimation_max_mean_error_mm(self) -> None:
        """Normalize valid error tolerances and consistently reject invalid values."""
        for value in (1, 1.0, "1"):
            with self.subTest(value=value):
                self.assertEqual(merge_mesh_utils.validate_mesh_decimation_max_mean_error_mm(value), 1.0)

        for value in (0, -1, 10.1, float("nan"), float("inf"), "invalid", None, True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    merge_mesh_utils.validate_mesh_decimation_max_mean_error_mm(value)

    def test_decimate_meshes_forwards_max_mean_error(self) -> None:
        """Convert millimeters to stage units and configure error-driven decimation."""
        core = Mock()
        core.executeOperation.return_value = (True, None, None)
        context = object()

        with patch("isaacsim.asset.importer.utils.impl.merge_mesh_utils._logger", autospec=True) as logs:
            with patch.object(merge_mesh_utils, "_create_optimizer_context", return_value=(core, context)):
                merge_mesh_utils.decimate_meshes_operation(self.stage, 1.0, self.mesh_paths)
            logs.info.assert_called()

        core.executeOperation.assert_called_once_with(
            "decimateMeshes",
            context,
            {
                "paths": self.mesh_paths,
                "reductionFactor": 0.0,
                "maxMeanError": 0.1,
                "pinBoundaries": True,
                "guideDecimation": 0,
                "allowCutAndGlue": False,
            },
        )
        self.assertTrue(
            any("Mesh decimation modifies authored mesh geometry" in call.args[0] for call in logs.info.call_args_list)
        )

    def test_decimate_visual_meshes_excludes_guide_purpose(self) -> None:
        """Target visual meshes without targeting inherited guide-purpose collision meshes."""
        collisions = UsdGeom.Xform.Define(self.stage, "/Body/collisions").GetPrim()
        UsdGeom.Imageable(collisions).GetPurposeAttr().Set(UsdGeom.Tokens.guide)
        UsdGeom.Mesh.Define(self.stage, "/Body/collisions/mesh")

        with patch.object(merge_mesh_utils, "decimate_meshes_operation") as decimate:
            merge_mesh_utils.decimate_visual_meshes_operation(self.stage, 1.0)

        decimate.assert_called_once_with(self.stage, 1.0, self.mesh_paths)

    def test_decimate_visual_meshes_excludes_enabled_collision_meshes(self) -> None:
        """Exclude collision-enabled meshes even when their purpose is default or render."""
        default_collision = UsdGeom.Mesh.Define(self.stage, "/Body/default_collision").GetPrim()
        UsdPhysics.CollisionAPI.Apply(default_collision)

        render_collision = UsdGeom.Mesh.Define(self.stage, "/Body/render_collision").GetPrim()
        UsdGeom.Imageable(render_collision).GetPurposeAttr().Set(UsdGeom.Tokens.render)
        UsdPhysics.CollisionAPI.Apply(render_collision)

        disabled_collision = UsdGeom.Mesh.Define(self.stage, "/Body/disabled_collision").GetPrim()
        UsdPhysics.CollisionAPI.Apply(disabled_collision).CreateCollisionEnabledAttr().Set(False)

        with patch.object(merge_mesh_utils, "decimate_meshes_operation") as decimate:
            merge_mesh_utils.decimate_visual_meshes_operation(self.stage, 1.0)

        decimate.assert_called_once()
        stage, max_mean_error_mm, mesh_paths = decimate.call_args.args
        self.assertIs(stage, self.stage)
        self.assertEqual(max_mean_error_mm, 1.0)
        self.assertEqual(set(mesh_paths), {*self.mesh_paths, disabled_collision.GetPath().pathString})

    def test_optimizer_failures_include_operation_and_message(self) -> None:
        """Every reported optimizer failure must become an actionable exception."""
        message = "ABI mismatch: expected USD stage type"
        cases = [
            ("meshCleanup", merge_mesh_utils.clean_mesh_operation, [self.stage], [(False, message, None)]),
            (
                "generateNormals",
                merge_mesh_utils.generate_mesh_uv_normals_operation,
                [self.stage],
                [(False, message, None)],
            ),
            (
                "generateProjectionUVs",
                merge_mesh_utils.generate_mesh_uv_normals_operation,
                [self.stage],
                [(True, None, None), (False, message, None)],
            ),
            ("merge", merge_mesh_utils.merge_mesh, [self.stage, self.mesh_paths], [(False, message, None)]),
        ]
        for operation, function, arguments, results in cases:
            with self.subTest(operation=operation):
                core = Mock()
                core.executeOperation.side_effect = results
                with patch.object(merge_mesh_utils, "_create_optimizer_context", return_value=(core, object())):
                    with self.assertRaises(RuntimeError) as error:
                        function(*arguments)
                self.assertIn(operation, str(error.exception))
                self.assertIn(message, str(error.exception))
                self.assertEqual(core.executeOperation.call_count, len(results))
                self.assertTrue(all(self.stage.GetPrimAtPath(path) for path in self.mesh_paths))

    def test_failed_normals_stops_uv_generation(self) -> None:
        """Do not run UV generation after normal generation fails."""
        core = Mock()
        core.executeOperation.return_value = (False, "Cannot generate normals", None)
        with patch.object(merge_mesh_utils, "_create_optimizer_context", return_value=(core, object())):
            with self.assertRaisesRegex(RuntimeError, "generateNormals.*Cannot generate normals"):
                merge_mesh_utils.generate_mesh_uv_normals_operation(self.stage)
        self.assertEqual([call.args[0] for call in core.executeOperation.call_args_list], ["generateNormals"])

    def test_successful_operation_sequence(self) -> None:
        """Successful cleanup and normal/UV operations preserve execution order and stage context."""
        core = Mock()
        core.executeOperation.return_value = (True, None, None)
        context = object()
        with patch.object(
            merge_mesh_utils, "_create_optimizer_context", return_value=(core, context)
        ) as create_context:
            self.assertIsNone(merge_mesh_utils.clean_mesh_operation(self.stage))
            self.assertIsNone(merge_mesh_utils.generate_mesh_uv_normals_operation(self.stage))
        self.assertEqual(
            [call.args[0] for call in core.executeOperation.call_args_list],
            ["meshCleanup", "generateNormals", "generateProjectionUVs"],
        )
        self.assertTrue(all(call.args[1] is context for call in core.executeOperation.call_args_list))
        self.assertEqual(create_context.call_count, 2)
        create_context.assert_called_with(self.stage)

    def test_missing_optimizer_raises(self) -> None:
        """An unavailable optimizer cannot be reported as a successful operation."""
        cases = [
            (merge_mesh_utils.clean_mesh_operation, [self.stage]),
            (merge_mesh_utils.generate_mesh_uv_normals_operation, [self.stage]),
            (merge_mesh_utils.merge_mesh, [self.stage, self.mesh_paths]),
            (merge_mesh_utils.merge_meshes_operation, [self.stage]),
        ]
        with patch.object(merge_mesh_utils, "_HAS_USD_OPTIMIZE", False):
            for function, arguments in cases:
                with self.subTest(operation=function.__name__):
                    with self.assertRaisesRegex(RuntimeError, "usd_optimize is not installed"):
                        function(*arguments)

    def test_failed_group_merge_does_not_return_success_count(self) -> None:
        """A failed merge must not return the number of planned mesh groups."""
        core = Mock()
        core.executeOperation.return_value = (False, "Stage rejected", None)
        with patch.object(merge_mesh_utils, "_create_optimizer_context", return_value=(core, object())):
            with self.assertRaisesRegex(RuntimeError, "merge.*Stage rejected"):
                merge_mesh_utils.merge_meshes_operation(self.stage)
        core.executeOperation.assert_called_once()
        self.assertEqual(set(core.executeOperation.call_args.args[2]["meshPrimPaths"]), set(self.mesh_paths))

    def test_empty_mesh_list_is_no_op_without_optimizer(self) -> None:
        """An empty list needs no optimizer and performs no work."""
        with patch.object(merge_mesh_utils, "_HAS_USD_OPTIMIZE", False):
            with patch.object(merge_mesh_utils, "_create_optimizer_context") as create_context:
                self.assertIsNone(merge_mesh_utils.merge_mesh(self.stage, []))
                create_context.assert_not_called()

    def test_no_mesh_groups_returns_zero_without_optimizer(self) -> None:
        """A stage with no eligible meshes requires no optimizer."""
        with patch.object(merge_mesh_utils, "_HAS_USD_OPTIMIZE", False):
            self.assertEqual(merge_mesh_utils.merge_meshes_operation(Usd.Stage.CreateInMemory()), 0)

    def test_successful_merge_authors_combined_geometry(self) -> None:
        """The standalone optimizer must really merge triangles and preserve their points."""
        with patch("isaacsim.asset.importer.utils.impl.merge_mesh_utils._logger", autospec=True) as logs:
            self.assertEqual(merge_mesh_utils.merge_meshes_operation(self.stage), 1)
            logs.info.assert_called()
        self.assertTrue(
            any("Mesh merging modifies authored mesh geometry" in call.args[0] for call in logs.info.call_args_list)
        )
        meshes = [UsdGeom.Mesh(prim) for prim in self.stage.Traverse() if prim.IsA(UsdGeom.Mesh)]
        self.assertEqual(len(meshes), 1)
        self.assertEqual(sorted(tuple(point) for point in meshes[0].GetPointsAttr().Get()), sorted(self.points))
        self.assertEqual(list(meshes[0].GetFaceVertexCountsAttr().Get()), [3, 3])
        indices = list(meshes[0].GetFaceVertexIndicesAttr().Get())
        self.assertEqual(len(indices), 6)
        self.assertEqual(set(indices), set(range(6)))
        self.assertFalse(any(self.stage.GetPrimAtPath(path) for path in self.mesh_paths))

    def test_merge_mesh_reduces_mesh_count(self) -> None:
        """Merge multiple meshes when USD Optimize is available."""
        from usd_optimize.core import UsdOptimizeCore

        self.assertIs(merge_mesh_utils.UsdOptimizeCore, UsdOptimizeCore)

        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/World")

        def define_cube_mesh(path: str) -> UsdGeom.Mesh:
            mesh = UsdGeom.Mesh.Define(stage, path)
            points = [
                (-0.5, -0.5, -0.5),
                (0.5, -0.5, -0.5),
                (0.5, 0.5, -0.5),
                (-0.5, 0.5, -0.5),
                (-0.5, -0.5, 0.5),
                (0.5, -0.5, 0.5),
                (0.5, 0.5, 0.5),
                (-0.5, 0.5, 0.5),
            ]
            face_vertex_counts = [4, 4, 4, 4, 4, 4]
            face_vertex_indices = [
                0,
                1,
                2,
                3,
                4,
                5,
                6,
                7,
                0,
                1,
                5,
                4,
                2,
                3,
                7,
                6,
                1,
                2,
                6,
                5,
                3,
                0,
                4,
                7,
            ]
            mesh.CreatePointsAttr(points)
            mesh.CreateFaceVertexCountsAttr(face_vertex_counts)
            mesh.CreateFaceVertexIndicesAttr(face_vertex_indices)
            mesh.CreateSubdivisionSchemeAttr("none")
            return mesh

        define_cube_mesh("/World/A")
        define_cube_mesh("/World/B")
        define_cube_mesh("/World/C")
        UsdGeom.Cube.Define(stage, "/World/Cube")

        def mesh_count() -> int:
            return sum(1 for prim in stage.Traverse() if prim.GetTypeName() in importer_utils.USD_GEOMETRY_TYPES)

        before_count = mesh_count()
        self.assertEqual(before_count, 4)
        self.assertTrue(stage.GetPrimAtPath("/World/Cube").IsValid())

        merge_mesh_utils.clean_mesh_operation(stage)
        merge_mesh_utils.generate_mesh_uv_normals_operation(stage)
        merge_mesh_utils.merge_mesh(stage, ["/World/A", "/World/B", "/World/C", "/World/Cube"])

        after_count = mesh_count()
        # meshes are merged together, cube is separate
        self.assertEqual(after_count, 2)

    def test_merge_meshes_skips_geometry_with_inherited_guide_purpose(self) -> None:
        """Exclude collision geometry whose guide purpose is inherited from an ancestor."""
        stage = Usd.Stage.CreateInMemory()
        body = UsdGeom.Xform.Define(stage, "/World/body").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(body)

        visual_mesh = UsdGeom.Mesh.Define(stage, "/World/body/visuals/mesh").GetPrim()
        collisions = UsdGeom.Xform.Define(stage, "/World/body/collisions").GetPrim()
        UsdGeom.Imageable(collisions).GetPurposeAttr().Set(UsdGeom.Tokens.guide)
        collision_mesh = UsdGeom.Mesh.Define(stage, "/World/body/collisions/nested/mesh").GetPrim()

        merged_groups: list[list[str]] = []
        with patch.object(
            merge_mesh_utils, "merge_mesh", side_effect=lambda _stage, meshes: merged_groups.append(meshes)
        ):
            groups_merged = merge_mesh_utils.merge_meshes_operation(stage)

        self.assertEqual(groups_merged, 1)
        self.assertEqual(merged_groups, [[visual_mesh.GetPath().pathString]])
        self.assertNotIn(collision_mesh.GetPath().pathString, merged_groups[0])


if __name__ == "__main__":
    unittest.main()
