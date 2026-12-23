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

"""Test point cloud behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for every point-based class in
``test_point_based.py``.
"""

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.meshes import Points
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

N = 5

POINTS = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 3.0]], dtype=np.float32)


def _get_prims(context: UsdContext, populate: bool) -> Points:
    return get_test_prims(context, Points, "Points", populate, count=N)


@pytest.mark.parametrize("populate", [True, False])
def test_points(context: UsdContext, populate: bool) -> None:
    """Test points.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # a single array is broadcast to all the prims
    prims.set_points([POINTS])
    output = prims.get_points()
    assert len(output) == N
    for points in output:
        isaacsim_test.check_allclose(points, POINTS)
    assert prims.num_points == [len(POINTS)] * N
    # one array per prim, and only for the selected prims
    prims.set_points([POINTS[:2], POINTS[:3]], indices=[1, 3])
    assert prims.num_points == [4, 2, 4, 3, 4]
    isaacsim_test.check_allclose(prims.get_points(indices=[3])[0], POINTS[:3])
    # lists that hold neither one array nor one per selected prim are rejected
    with pytest.raises(ValueError):
        prims.set_points([POINTS, POINTS])


@pytest.mark.parametrize("populate", [True, False])
def test_normals(context: UsdContext, populate: bool) -> None:
    """Test normals.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    normals = np.tile([0.0, 0.0, 1.0], (len(POINTS), 1)).astype(np.float32)
    prims.set_normals([normals])
    output = prims.get_normals()
    assert len(output) == N
    for values in output:
        isaacsim_test.check_allclose(values, normals)


@pytest.mark.parametrize("populate", [True, False])
def test_widths(context: UsdContext, populate: bool) -> None:
    """Test widths.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    widths = np.array([0.1, 0.2, 0.3, 0.4], dtype=np.float32)
    prims.set_widths([widths])
    output = prims.get_widths()
    assert len(output) == N
    for values in output:
        isaacsim_test.check_array(values, shape=(len(widths),), dtype=wp.float32)
        isaacsim_test.check_allclose(values, widths)
    # only the selected prims are processed
    prims.set_widths([widths[:1]], indices=[2])
    isaacsim_test.check_allclose(prims.get_widths(indices=[2])[0], widths[:1])
    isaacsim_test.check_allclose(prims.get_widths(indices=[1])[0], widths)
    with pytest.raises(ValueError):
        prims.set_widths([widths, widths])


@pytest.mark.parametrize("populate", [True, False])
def test_ids(context: UsdContext, populate: bool) -> None:
    """Test ids.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    ids = [np.arange(index, index + len(POINTS), dtype=np.int64) for index in range(N)]
    prims.set_ids(ids)
    output = prims.get_ids()
    assert len(output) == N
    for expected, values in zip(ids, output, strict=True):
        isaacsim_test.check_array(values, shape=(len(POINTS),), dtype=wp.int64)
        isaacsim_test.check_equal(expected, values)
    with pytest.raises(ValueError):
        prims.set_ids(ids[:2])


@pytest.mark.parametrize("populate", [True, False])
def test_update_extents(context: UsdContext, populate: bool) -> None:
    """Test that the extents bound the points padded by half of their widths.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # prims without authored points have empty extents
    prims.update_extents()
    isaacsim_test.check_allclose(np.zeros((N, 2, 3)), prims.get_attribute_values("extent").numpy())
    # setting the points keeps the extents in sync
    prims.set_points([POINTS])
    expected = np.tile([[0.0, 0.0, 0.0], [1.0, 2.0, 3.0]], (N, 1, 1))
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # one width per point pads each point by half of its own width
    prims.set_widths([np.array([0.2, 0.4, 0.6, 0.8], dtype=np.float32)], indices=[0])
    expected[0] = [[-0.4, -0.4, -0.3], [1.2, 2.3, 3.4]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # a single width pads every point
    prims.set_widths([np.array([1.0], dtype=np.float32)], indices=[1])
    expected[1] = [[-0.5, -0.5, -0.5], [1.5, 2.5, 3.5]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # widths that do not pair up with the points pad every point by half of the largest width
    prims.set_widths([np.array([0.2, 2.0], dtype=np.float32)], indices=[2])
    expected[2] = [[-1.0, -1.0, -1.0], [2.0, 3.0, 4.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # points authored by other means are synced on request
    prims.set_attribute_values("points", (2.0 * POINTS).reshape(1, -1, 3), indices=[3])
    prims.update_extents(indices=[3])
    expected[3] = [[0.0, 0.0, 0.0], [2.0, 4.0, 6.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())


def test_define_initializers(context: UsdContext) -> None:
    """Test that ``define`` creates empty prims and authors the given values.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    prims = Points.define(context, paths, colors="red")
    assert prims.num_points == [0] * N
    output = prims.get_attribute_values("primvars:displayColor")
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1, 1)), output.numpy())
