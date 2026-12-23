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

"""Test mesh behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for every point-based class in
``test_point_based.py``.
"""

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.meshes import Mesh
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

N = 5

# A single triangle: 3 vertices, 1 face.
TRIANGLE_POINTS = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float32)
TRIANGLE_NORMALS = np.array([[0.0, 0.0, 1.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0]], dtype=np.float32)
TRIANGLE_VERTEX_INDICES = np.array([0, 1, 2], dtype=np.int32)
TRIANGLE_VERTEX_COUNTS = np.array([3], dtype=np.int32)


def _get_prims(context: UsdContext, populate: bool) -> Mesh:
    return get_test_prims(context, Mesh, "Mesh", populate, count=N)


def _get_display_colors(prims: Mesh, indices: list[int] | None = None) -> np.ndarray:
    """Read the authored display colors, one RGB triple per prim.

    The wrappers only write display colors, so the primvar is read back as a plain attribute: one array of
    colors per prim, which the setter always authors with a single entry.

    Args:
        prims: Wrapper to read from.
        indices: Indices of prims to read. If not defined, all wrapped prims are read.

    Returns:
        Display colors (shape ``(N, 3)``).
    """
    output = prims.get_attribute_values("primvars:displayColor", indices=indices)
    isaacsim_test.check_array(output, shape=(len(output), 1, 3), dtype=wp.float32)
    return output.numpy().reshape(-1, 3)


def test_num_faces(context: UsdContext) -> None:
    """Test num faces.

    Args:
        context: Simulation context used by the test.
    """
    prims = Mesh.define(context, [f"/World/Prim{index}" for index in range(N)])
    prims.set_face_specifications(
        vertex_indices=[TRIANGLE_VERTEX_INDICES],
        vertex_counts=[TRIANGLE_VERTEX_COUNTS],
    )
    assert prims.num_faces == [1] * N


@pytest.mark.parametrize("populate", [True, False])
def test_points(context: UsdContext, populate: bool) -> None:
    """Test points.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_points([TRIANGLE_POINTS])
    output = prims.get_points()
    assert len(output) == N
    for points in output:
        isaacsim_test.check_allclose(points, TRIANGLE_POINTS)
    # a list that holds neither one array nor one per selected prim is rejected, and nothing is authored
    with pytest.raises(ValueError, match="'points'"):
        prims.set_points([2.0 * TRIANGLE_POINTS] * 2)
    for points in prims.get_points():
        isaacsim_test.check_allclose(points, TRIANGLE_POINTS)
    # an empty selection reads and writes nothing
    assert prims.get_points(indices=[]) == []
    prims.set_points([2.0 * TRIANGLE_POINTS] * 2, indices=[])


@pytest.mark.parametrize("populate", [True, False])
def test_normals(context: UsdContext, populate: bool) -> None:
    """Test normals.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_normals([TRIANGLE_NORMALS])
    output = prims.get_normals()
    assert len(output) == N
    for normals in output:
        isaacsim_test.check_allclose(normals, TRIANGLE_NORMALS)


@pytest.mark.parametrize("populate", [True, False])
def test_face_specifications(context: UsdContext, populate: bool) -> None:
    """Test face specifications.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_face_specifications(
        vertex_indices=[TRIANGLE_VERTEX_INDICES],
        vertex_counts=[TRIANGLE_VERTEX_COUNTS],
        varying_linear_interpolations="boundaries",
        hole_indices=[np.array([0], dtype=np.int32)],
    )
    vertex_indices, vertex_counts, interpolations, hole_indices = prims.get_face_specifications()
    assert len(vertex_indices) == N
    assert len(vertex_counts) == N
    for indices in vertex_indices:
        isaacsim_test.check_allclose(indices, TRIANGLE_VERTEX_INDICES)
    for counts in vertex_counts:
        isaacsim_test.check_allclose(counts, TRIANGLE_VERTEX_COUNTS)
    assert interpolations == ["boundaries"] * N
    for holes in hole_indices:
        isaacsim_test.check_allclose(holes, [0])
    # each argument is optional, and only the selected prims are processed
    prims.set_face_specifications(varying_linear_interpolations=["all", "none"], indices=[1, 3])
    _, _, interpolations, _ = prims.get_face_specifications()
    assert interpolations == ["boundaries", "all", "boundaries", "none", "boundaries"]
    # at least one of the arguments is required
    with pytest.raises(ValueError, match="'vertex_indices'"):
        prims.set_face_specifications()
    # a list that holds neither one array nor one per selected prim is rejected, and nothing is authored
    with pytest.raises(ValueError, match="'hole_indices'"):
        prims.set_face_specifications(
            vertex_counts=[np.array([4], dtype=np.int32)], hole_indices=[np.array([0], dtype=np.int32)] * 2
        )
    with pytest.raises(ValueError, match="'varying_linear_interpolations'"):
        prims.set_face_specifications(
            vertex_counts=[np.array([4], dtype=np.int32)], varying_linear_interpolations=["all", "none"]
        )
    assert prims.num_faces == [1] * N
    for counts in prims.get_face_specifications()[1]:
        isaacsim_test.check_allclose(counts, TRIANGLE_VERTEX_COUNTS)


@pytest.mark.parametrize("populate", [True, False])
def test_crease_specifications(context: UsdContext, populate: bool) -> None:
    """Test crease specifications.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    crease_indices = np.array([0, 1], dtype=np.int32)
    crease_lengths = np.array([2], dtype=np.int32)
    crease_sharpnesses = np.array([1.0], dtype=np.float32)
    prims.set_crease_specifications([crease_indices], [crease_lengths], [crease_sharpnesses])
    out_indices, out_lengths, out_sharpnesses = prims.get_crease_specifications()
    assert len(out_indices) == N
    for indices in out_indices:
        isaacsim_test.check_allclose(indices, crease_indices)
    for lengths in out_lengths:
        isaacsim_test.check_allclose(lengths, crease_lengths)
    for sharpnesses in out_sharpnesses:
        isaacsim_test.check_allclose(sharpnesses, crease_sharpnesses)
    # the lengths must add up to the number of indices
    with pytest.raises(ValueError, match="'crease_lengths'"):
        prims.set_crease_specifications([np.array([0, 1, 2], dtype=np.int32)], [crease_lengths], [crease_sharpnesses])
    # one sharpness per crease or per crease edge is required
    with pytest.raises(ValueError, match="'crease_sharpnesses'"):
        prims.set_crease_specifications(
            [np.array([0, 1, 2], dtype=np.int32)],
            [np.array([3], dtype=np.int32)],
            [np.array([1.0, 2.0, 3.0], dtype=np.float32)],
        )
    # an invalid item for one prim leaves every prim untouched
    with pytest.raises(ValueError):
        prims.set_crease_specifications(
            [np.array([1, 2], dtype=np.int32)] * (N - 1) + [np.array([0, 1, 2], dtype=np.int32)],
            [crease_lengths],
            [crease_sharpnesses],
        )
    for indices in prims.get_crease_specifications()[0]:
        isaacsim_test.check_allclose(indices, crease_indices)


@pytest.mark.parametrize("populate", [True, False])
def test_corner_specifications(context: UsdContext, populate: bool) -> None:
    """Test corner specifications.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    corner_indices = np.array([0], dtype=np.int32)
    corner_sharpnesses = np.array([2.0], dtype=np.float32)
    prims.set_corner_specifications([corner_indices], [corner_sharpnesses])
    out_indices, out_sharpnesses = prims.get_corner_specifications()
    assert len(out_indices) == N
    for indices in out_indices:
        isaacsim_test.check_allclose(indices, corner_indices)
    for sharpnesses in out_sharpnesses:
        isaacsim_test.check_allclose(sharpnesses, corner_sharpnesses)
    # the indices and sharpnesses of a prim must pair up, and nothing is authored otherwise
    with pytest.raises(ValueError, match="'corner_indices' and 'corner_sharpnesses'"):
        prims.set_corner_specifications(
            [np.array([1], dtype=np.int32)], [np.array([1.0, 2.0], dtype=np.float32)], indices=[0, 1]
        )
    for indices in prims.get_corner_specifications()[0]:
        isaacsim_test.check_allclose(indices, corner_indices)


@pytest.mark.parametrize("populate", [True, False])
def test_subdivision_specifications(context: UsdContext, populate: bool) -> None:
    """Test subdivision specifications.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_subdivision_specifications(
        subdivision_schemes="catmullClark",
        interpolate_boundaries="edgeOnly",
        triangle_subdivision_rules="smooth",
    )
    schemes, boundaries, rules = prims.get_subdivision_specifications()
    assert schemes == ["catmullClark"] * N
    assert boundaries == ["edgeOnly"] * N
    assert rules == ["smooth"] * N
    # each argument is optional, and only the selected prims are processed
    prims.set_subdivision_specifications(interpolate_boundaries="none", indices=[2])
    assert prims.get_subdivision_specifications()[1] == ["edgeOnly", "edgeOnly", "none", "edgeOnly", "edgeOnly"]
    # at least one of the arguments is required
    with pytest.raises(ValueError, match="'subdivision_schemes'"):
        prims.set_subdivision_specifications()


@pytest.mark.parametrize("populate", [True, False])
def test_display_colors(context: UsdContext, populate: bool) -> None:
    """Test display colors.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # a single color token is broadcast to all the prims
    prims.set_display_colors("#ff0000")
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1)), _get_display_colors(prims))
    # a per-point interpolation authored earlier is reset, since a single color is authored per prim
    prims.set_property_metadata("primvars:displayColor", "interpolation", "vertex")
    prims.set_display_colors("#ff0000", indices=[1])
    interpolations = ["vertex", "constant"] + ["vertex"] * (N - 2)
    assert prims.get_property_metadata("primvars:displayColor", "interpolation") == interpolations
    # numeric RGB triples, one per prim, and only for the selected prims
    values = np.linspace(0.0, 1.0, N * 3, dtype=np.float32).reshape(N, 3)
    prims.set_display_colors(values)
    isaacsim_test.check_allclose(values, _get_display_colors(prims))
    prims.set_display_colors("green", indices=[2])
    isaacsim_test.check_allclose(np.array([[0.0, 0.5019608, 0.0]]), _get_display_colors(prims, indices=[2]))
    # one color token per prim
    prims.set_display_colors(["#00ff00", "k", "tab:blue", "0.5", "aquamarine"])
    expected = np.array(
        [[0, 1, 0], [0, 0, 0], [0.12156863, 0.46666667, 0.70588235], [0.5, 0.5, 0.5], [0.49803922, 1, 0.83137255]]
    )
    isaacsim_test.check_allclose(expected, _get_display_colors(prims))
    # a single grayscale component is broadcast to the three channels, one per prim or shared by all of them
    prims.set_display_colors(0.25)
    isaacsim_test.check_allclose(np.full((N, 3), 0.25), _get_display_colors(prims))
    grays = np.linspace(0.0, 1.0, N, dtype=np.float32).reshape(N, 1)
    prims.set_display_colors(grays)
    isaacsim_test.check_allclose(np.tile(grays, (1, 3)), _get_display_colors(prims))
    # colors that cannot be broadcast to one RGB triple per prim are rejected
    with pytest.raises(ValueError):
        prims.set_display_colors(["red", "green"])
    with pytest.raises(ValueError):
        prims.set_display_colors(np.zeros((3, N), dtype=np.float32))
    # unrecognized color tokens are rejected
    with pytest.raises(ValueError):
        prims.set_display_colors("not-a-color")
    # an empty selection writes nothing, whatever the colors
    prims.set_display_colors("red", indices=[])
    isaacsim_test.check_allclose(np.tile(grays, (1, 3)), _get_display_colors(prims))


@pytest.mark.parametrize("populate", [True, False])
def test_update_extents(context: UsdContext, populate: bool) -> None:
    """Test update extents.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # meshes without authored points have empty extents
    prims.update_extents()
    isaacsim_test.check_allclose(np.zeros((N, 2, 3)), prims.get_attribute_values("extent").numpy())
    # setting the points keeps the extents in sync
    prims.set_points([TRIANGLE_POINTS])
    expected = np.tile([[0.0, 0.0, 0.0], [1.0, 1.0, 0.0]], (N, 1, 1))
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # only the selected prims are processed
    prims.set_points([2.0 * TRIANGLE_POINTS - 1.0], indices=[1, 3])
    expected[[1, 3]] = [[-1.0, -1.0, -1.0], [1.0, 1.0, -1.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # points authored by other means are synced on request
    prims.set_attribute_values("points", (3.0 * TRIANGLE_POINTS).reshape(1, -1, 3), indices=[0])
    prims.update_extents(indices=[0])
    expected[0] = [[0.0, 0.0, 0.0], [3.0, 3.0, 0.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    prims.update_extents()
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # an empty selection writes nothing
    prims.update_extents(indices=[])
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())


def test_define_primitives(context: UsdContext) -> None:
    """Test that ``define`` generates the geometry of the given primitives.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    # invalid primitives are rejected before any prim is defined
    with pytest.raises(ValueError, match="'primitives'"):
        Mesh.define(context, paths, primitives="Teapot")
    with pytest.raises(ValueError, match="'primitives'"):
        Mesh.define(context, paths, primitives=["Cube", "Sphere"])
    with pytest.raises(RuntimeError):
        Mesh(context, paths)
    # non-existing paths are defined, with the geometry of the given primitives, and wrapped
    primitives = ["Cone", "Cube", "Cylinder", "Disk", "Sphere"]
    prims = Mesh.define(context, paths, primitives=primitives, colors="red")
    assert all(len(points) > 0 for points in prims.get_points())
    assert all(count > 0 for count in prims.num_faces)
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1)), _get_display_colors(prims))
    # the primitive normals and texture coordinates are given per face corner, and the color per prim
    assert prims.get_property_metadata("normals", "interpolation") == ["faceVarying"] * N
    assert prims.get_property_metadata("primvars:st", "interpolation") == ["faceVarying"] * N
    assert prims.get_property_metadata("primvars:displayColor", "interpolation") == ["constant"] * N
    # a single primitive is shared by all the prims
    shared = Mesh.define(context, [f"/World/Shared{index}" for index in range(N)], primitives="Cube")
    assert shared.num_faces == [prims.num_faces[1]] * N
    # the plane is a single quad and the torus a 32 by 32 grid of quads
    others = Mesh.define(context, ["/World/Plane", "/World/Torus"], primitives=["Plane", "Torus"])
    assert others.num_faces == [1, 32 * 32]
    assert others.num_points == [4, 32 * 32]
    plane_extent, torus_extent = others.get_attribute_values("extent").numpy()
    # the plane is flat and centered, with the reference half extent
    half_extent = plane_extent[1, 0]
    isaacsim_test.check_allclose(
        plane_extent, np.array([[-half_extent, -half_extent, 0.0], [half_extent, half_extent, 0.0]])
    )
    # the torus tube has half the radius of its hole, so it reaches 1.5 half extents out and 0.5 up and down
    isaacsim_test.check_allclose(
        torus_extent, np.array([[-1.5, -1.5, -0.5], [1.5, 1.5, 0.5]]) * half_extent, rtol=1e-4, atol=1e-4
    )
