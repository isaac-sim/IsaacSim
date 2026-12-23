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

"""Test tetrahedral mesh behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for every point-based class in
``test_point_based.py``.
"""

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.meshes import TetMesh
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

N = 5

# Two right-handed tetrahedra sharing the face (1, 2, 3): a triangular bipyramid.
POINTS = np.array(
    [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 1.0, 1.0]], dtype=np.float32
)
TETRAHEDRA = np.array([[0, 1, 2, 3], [4, 3, 2, 1]], dtype=np.int32)
# The faces of both tetrahedra but the shared one, sorted as 'UsdGeom.TetMesh.ComputeSurfaceFaces' sorts them.
SURFACE_FACES = np.array([[0, 1, 3], [0, 2, 1], [0, 3, 2], [4, 1, 2], [4, 2, 3], [4, 3, 1]], dtype=np.int32)
# The same bipyramid as left-handed tetrahedra (the mirror order of the right-handed ones), and their surface faces as
# computed by 'UsdGeom.TetMesh.ComputeSurfaceFaces'.
LEFT_HANDED_TETRAHEDRA = TETRAHEDRA[:, [0, 2, 1, 3]]
LEFT_HANDED_SURFACE_FACES = np.array([[0, 1, 2], [0, 2, 3], [0, 3, 1], [4, 1, 3], [4, 2, 1], [4, 3, 2]], dtype=np.int32)


def _get_prims(context: UsdContext, populate: bool) -> TetMesh:
    return get_test_prims(context, TetMesh, "TetMesh", populate, count=N)


def _face_normals(points: np.ndarray, faces: np.ndarray) -> np.ndarray:
    first, second, third = points[faces[:, 0]], points[faces[:, 1]], points[faces[:, 2]]
    return np.cross(second - first, third - first)


@pytest.mark.parametrize("populate", [True, False])
def test_tet_vertex_indices(context: UsdContext, populate: bool) -> None:
    """Test tet vertex indices, and the surface faces they keep in sync.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_points([POINTS])
    prims.set_tet_vertex_indices([TETRAHEDRA])
    output = prims.get_tet_vertex_indices()
    assert len(output) == N
    for values in output:
        isaacsim_test.check_array(values, shape=TETRAHEDRA.shape, dtype=wp.int32)
        isaacsim_test.check_equal(TETRAHEDRA, values)
    assert prims.num_tetrahedra == [2] * N
    # the shared face is not part of the surface, and the remaining faces point outward
    centroid = POINTS.mean(axis=0)
    for values in prims.get_surface_face_vertex_indices():
        isaacsim_test.check_array(values, shape=SURFACE_FACES.shape, dtype=wp.int32)
        isaacsim_test.check_equal(SURFACE_FACES, values)
        faces = values.numpy()
        outward = POINTS[faces].mean(axis=1) - centroid
        assert np.all(np.einsum("ij,ij->i", _face_normals(POINTS, faces), outward) > 0.0)
    # only the selected prims are processed
    prims.set_tet_vertex_indices([TETRAHEDRA[:1]], indices=[1])
    assert prims.num_tetrahedra == [2, 1, 2, 2, 2]
    isaacsim_test.check_equal(
        np.array([[0, 1, 3], [0, 2, 1], [0, 3, 2], [1, 2, 3]], dtype=np.int32),
        prims.get_surface_face_vertex_indices(indices=[1])[0],
    )
    with pytest.raises(ValueError):
        prims.set_tet_vertex_indices([TETRAHEDRA, TETRAHEDRA])


@pytest.mark.parametrize("populate", [True, False])
def test_update_surface_faces(context: UsdContext, populate: bool) -> None:
    """Test update surface faces, including the winding of left-handed prims.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # prims without tetrahedra have no surface faces
    prims.update_surface_faces()
    assert all(values.shape[0] == 0 for values in prims.get_surface_face_vertex_indices())
    # tetrahedra authored by other means are synced on request, and only for the selected prims
    prims.set_attribute_values("tetVertexIndices", np.stack([TETRAHEDRA, TETRAHEDRA]), indices=[0, 2])
    prims.update_surface_faces(indices=[0])
    isaacsim_test.check_equal(SURFACE_FACES, prims.get_surface_face_vertex_indices(indices=[0])[0])
    assert prims.get_surface_face_vertex_indices(indices=[2])[0].shape[0] == 0
    # left-handed tetrahedra mirror the right-handed ones: their faces keep their winding, which the orientation flips
    prims.set_points([POINTS], indices=[3])
    prims.set_attribute_values("orientation", "leftHanded", indices=[3])
    prims.set_tet_vertex_indices([LEFT_HANDED_TETRAHEDRA], indices=[3])
    faces = prims.get_surface_face_vertex_indices(indices=[3])[0]
    isaacsim_test.check_equal(LEFT_HANDED_SURFACE_FACES, faces)
    outward = POINTS[faces.numpy()].mean(axis=1) - POINTS.mean(axis=0)
    assert np.all(np.einsum("ij,ij->i", -_face_normals(POINTS, faces.numpy()), outward) > 0.0)
    # the surface faces do not depend on the prim orientation
    prims.set_tet_vertex_indices([LEFT_HANDED_TETRAHEDRA], indices=[4])
    isaacsim_test.check_equal(LEFT_HANDED_SURFACE_FACES, prims.get_surface_face_vertex_indices(indices=[4])[0])
    # only faces that occur exactly once are on the surface: a face shared by three tetrahedra is dropped, and so are
    # all the faces of a duplicated tetrahedron (expected values computed by 'UsdGeom.TetMesh.ComputeSurfaceFaces')
    prims.set_tet_vertex_indices([np.array([[0, 1, 2, 3], [3, 2, 1, 4], [1, 2, 3, 5]], dtype=np.int32)], indices=[1])
    expected = [[0, 1, 3], [0, 2, 1], [0, 3, 2], [1, 2, 5], [1, 5, 3], [2, 1, 4], [2, 3, 5], [3, 2, 4], [3, 4, 1]]
    isaacsim_test.check_equal(np.array(expected, dtype=np.int32), prims.get_surface_face_vertex_indices(indices=[1])[0])
    prims.set_tet_vertex_indices([np.stack([TETRAHEDRA[0], TETRAHEDRA[0]])], indices=[1])
    assert prims.get_surface_face_vertex_indices(indices=[1])[0].shape[0] == 0


def test_define_initializers(context: UsdContext) -> None:
    """Test that ``define`` creates empty prims and authors the given values.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    prims = TetMesh.define(context, paths, colors="blue")
    assert prims.num_tetrahedra == [0] * N
    output = prims.get_attribute_values("primvars:displayColor")
    isaacsim_test.check_allclose(np.tile([0.0, 0.0, 1.0], (N, 1, 1)), output.numpy())
    # the extents follow the points
    prims.set_points([POINTS])
    isaacsim_test.check_allclose(
        np.tile([[0.0, 0.0, 0.0], [1.0, 1.0, 1.0]], (N, 1, 1)), prims.get_attribute_values("extent").numpy()
    )
