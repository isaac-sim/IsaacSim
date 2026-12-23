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

"""Verify collision approximation helpers used by motion-generation world binding.

The tests cover oriented bounds that ignore unreferenced mesh vertices,
world-axis-aligned bounds for equivalent cube and mesh geometry, and
triangulation failure handling for meshes with no authored faces.
"""

from itertools import product
from unittest.mock import Mock

import numpy as np
from isaacsim.client.prims.meshes import Mesh
from isaacsim.client.prims.shapes import Cube
from isaacsim.common.math import rotate_by_quaternion
from isaacsim.robot_motion.motion_generation.impl.utils.collision_approximation import (
    compute_obb,
    compute_world_aabb,
    create_bbox_cache,
    triangulate_mesh,
)
from pxr import Gf, UsdGeom

from .stage_fixture import StandaloneStageTestCase


class TestCollisionApproximations(StandaloneStageTestCase):
    """Check mesh bounds, transformed cube/mesh equivalence, and triangulation errors."""

    def test_oriented_bounding_box_preserves_bound_rotation(self) -> None:
        """Reconstruct nonidentity bound corners in the same frame as USD."""
        self.stage.DefinePrim("/World/Bounds", "Xform")
        extent = Gf.Range3d(Gf.Vec3d(-1.0, -2.0, -3.0), Gf.Vec3d(3.0, 4.0, 5.0))
        matrix = Gf.Matrix4d(1.0).SetRotate(Gf.Rotation(Gf.Vec3d(1.0, 2.0, 3.0), 35.0))
        matrix.SetTranslateOnly(Gf.Vec3d(4.0, -2.0, 1.0))
        bbox_cache = Mock(spec=UsdGeom.BBoxCache)
        bbox_cache.ComputeUntransformedBound.return_value = Gf.BBox3d(extent, matrix)

        obb = compute_obb(self._local_context, bbox_cache, "/World/Bounds")

        corners = np.array(list(product(*zip(extent.GetMin(), extent.GetMax(), strict=True))))
        expected = np.array([matrix.Transform(Gf.Vec3d(*corner)) for corner in corners])
        local_corners = np.array(list(product((-1.0, 1.0), repeat=3))) * obb.half_side_lengths
        actual = rotate_by_quaternion(obb.rotation, local_corners).numpy() + obb.center
        np.testing.assert_allclose(actual, expected, atol=1e-12)

    def test_oriented_bounding_box(self) -> None:
        """Check local bounding-box dimensions of a transformed cube mesh."""
        # create a mesh in the scene:
        stage_mesh = self.define_shape(
            Mesh,
            paths="/World/Mesh",
            positions=[1.0, 2.0, 3.0],
            orientations=[1.0, 0.0, 0.0, 0.0],
            scales=[3.0, 2.0, 1.0],
        )

        # NOTE: here, we will put
        # an unreferenced point.
        mesh_points = [
            [
                (-0.5, -0.5, -0.5),
                (0.5, -0.5, -0.5),
                (0.5, 0.5, -0.5),
                (-0.5, 0.5, -0.5),
                (-0.5, -0.5, 0.5),
                (0.5, -0.5, 0.5),
                (0.5, 0.5, 0.5),
                (-0.5, 0.5, 0.5),
                # POINT WHICH IS NOT REFERENCED:
                (0.0, 0.0, 0.0),
            ]
        ]
        mesh_face_counts = [[4, 4, 4, 4, 4, 4]]
        mesh_face_indices = [
            [
                0,
                1,
                2,
                3,
                4,
                5,
                6,
                7,
                0,
                4,
                7,
                3,
                1,
                5,
                6,
                2,
                0,
                1,
                5,
                4,
                3,
                2,
                6,
                7,
            ]
        ]
        mesh_normals = [
            [
                (0.0, 0.0, -1.0),
                (0.0, 0.0, 1.0),
                (-1.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (0.0, -1.0, 0.0),
                (0.0, 1.0, 0.0),
            ]
        ]
        stage_mesh.set_points(mesh_points)
        stage_mesh.set_face_specifications(vertex_indices=mesh_face_indices, vertex_counts=mesh_face_counts)
        stage_mesh.set_normals(mesh_normals)

        # OBB:
        bbox_cache = create_bbox_cache()
        obb = compute_obb(self._local_context, bbox_cache=bbox_cache, prim_path="/World/Mesh")

        # Local bounds are unaffected by the mesh object's transform.
        self.assertTrue(np.isclose(obb.center, [0.0, 0.0, 0.0]).all())
        self.assertTrue(np.isclose(obb.half_side_lengths, [0.5, 0.5, 0.5]).all())

    def test_world_axis_aligned_bounding_box(self) -> None:
        """Test that world axis-aligned bounding box computation produces consistent results.

        Verifies that AABB calculations for geometrically equivalent Cube and Mesh objects
        with identical transformations produce matching bounding boxes.
        """
        positions = [1.0, 2.0, 3.0]
        q_ = np.array([0.5, 0.1, 0.6, -0.9])
        orientations = q_ / np.linalg.norm(q_)
        scales = [3.0, 2.0, 1.0]
        size = 1.5

        # create a cube in the scene:
        self.define_shape(
            Cube, paths="/World/Cube", positions=positions, orientations=orientations, scales=scales, sizes=size
        )

        # create a mesh in the scene
        stage_mesh = self.define_shape(
            Mesh,
            paths="/World/Mesh",
            positions=positions,
            orientations=orientations,
            scales=scales,
        )

        # NOTE: here, we will put
        # an unreferenced point.
        # Otherwise, this mesh and the Cube
        # represent identical geometry.
        mesh_points = [
            [
                (-size / 2, -size / 2, -size / 2),
                (size / 2, -size / 2, -size / 2),
                (size / 2, size / 2, -size / 2),
                (-size / 2, size / 2, -size / 2),
                (-size / 2, -size / 2, size / 2),
                (size / 2, -size / 2, size / 2),
                (size / 2, size / 2, size / 2),
                (-size / 2, size / 2, size / 2),
                # POINT WHICH IS NOT REFERENCED:
                (0.0, 0.0, 0.0),
            ]
        ]
        mesh_face_counts = [[4, 4, 4, 4, 4, 4]]
        mesh_face_indices = [
            [
                0,
                1,
                2,
                3,
                4,
                5,
                6,
                7,
                0,
                4,
                7,
                3,
                1,
                5,
                6,
                2,
                0,
                1,
                5,
                4,
                3,
                2,
                6,
                7,
            ]
        ]
        mesh_normals = [
            [
                (0.0, 0.0, -1.0),
                (0.0, 0.0, 1.0),
                (-1.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (0.0, -1.0, 0.0),
                (0.0, 1.0, 0.0),
            ]
        ]
        stage_mesh.set_points(mesh_points)
        stage_mesh.set_face_specifications(vertex_indices=mesh_face_indices, vertex_counts=mesh_face_counts)
        stage_mesh.set_normals(mesh_normals)

        # AABB:
        bbox_cache = create_bbox_cache()
        aabb_mesh = compute_world_aabb(self._local_context, bbox_cache=bbox_cache, prim_path="/World/Mesh")

        aabb_cube = compute_world_aabb(self._local_context, bbox_cache=bbox_cache, prim_path="/World/Cube")

        # These two AABBs should exactly match:
        self.assertTrue(np.isclose(aabb_cube.min_bounds, aabb_mesh.min_bounds).all())
        self.assertTrue(np.isclose(aabb_cube.max_bounds, aabb_mesh.max_bounds).all())

        print("-" * 100)
        print("COMPUTED AABBs")
        print(f"aabb_cube: {aabb_cube}")
        print(f"aabb_mesh: {aabb_mesh}")
        print("-" * 100)

    def test_triangulate_mesh_no_faces_raises(self) -> None:
        """Test that triangulate_mesh raises ValueError for meshes without faces.

        Verifies that attempting to triangulate a mesh with no face specifications
        raises the expected ValueError exception.
        """
        stage_mesh = self.define_shape(Mesh, paths="/World/EmptyMesh")
        stage_mesh.set_points([[(0.0, 0.0, 0.0)]])
        stage_mesh.set_face_specifications(vertex_indices=[[]], vertex_counts=[[]])

        self.assertRaises(ValueError, triangulate_mesh, stage_mesh)
