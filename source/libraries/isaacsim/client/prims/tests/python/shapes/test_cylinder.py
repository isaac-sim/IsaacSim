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

"""Test cylinder behavior.

The constructor, ``define``, ``are_of_type`` and axis contracts are tested for every shape in ``test_shape.py``.
"""

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.shapes import Cylinder as Shape
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Shape:
    return get_test_prims(context, Shape, "Cylinder", populate)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_radii(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test radii.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_radii(values)
    output = prims.get_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_heights(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test heights.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_heights()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_heights(values)
    output = prims.get_heights()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.strategies.lists(
        hypothesis.strategies.sampled_from(["x", "y", "z", "X", "Y", "Z"]), min_size=5, max_size=5
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_axes(context: UsdContext, populate: bool, values: list[str]) -> None:
    """Test axes.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_axes()
    assert isinstance(output, list) and len(output) == 5
    # round-trip values
    prims.set_axes(values)
    output = prims.get_axes()
    isaacsim_test.check_equal(output, [value.upper() for value in values])


@pytest.mark.parametrize("populate", [True, False])
def test_update_extents(context: UsdContext, populate: bool) -> None:
    """Test update extents.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # the geometry setters keep the extents in sync
    prims.set_radii([1.0])
    prims.set_heights([4.0])
    prims.set_axes("Z")
    expected = np.tile([[-1.0, -1.0, -2.0], [1.0, 1.0, 2.0]], (5, 1, 1))
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # only the selected prims are processed
    prims.set_axes(["X", "Y"], indices=[1, 3])
    expected[1] = [[-2.0, -1.0, -1.0], [2.0, 1.0, 1.0]]
    expected[3] = [[-1.0, -2.0, -1.0], [1.0, 2.0, 1.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())
    # geometry authored by other means is synced on request
    prims.set_attribute_values("height", np.array([6.0], dtype=np.float32), indices=[0])
    prims.update_extents(indices=[0])
    expected[0] = [[-1.0, -1.0, -3.0], [1.0, 1.0, 3.0]]
    isaacsim_test.check_allclose(expected, prims.get_attribute_values("extent").numpy())


def test_define_initializers(context: UsdContext) -> None:
    """Test that ``define`` authors the given values.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(5)]
    values = np.linspace(1.0, 2.0, 5, dtype=np.float32).reshape(5, 1)
    axes = ["X", "Y", "Z", "X", "Y"]
    prims = Shape.define(context, paths, radii=values, heights=2 * values, axes=axes, colors="red")
    isaacsim_test.check_allclose(values, prims.get_radii())
    isaacsim_test.check_allclose(2 * values, prims.get_heights())
    isaacsim_test.check_equal(axes, prims.get_axes())
    isaacsim_test.check_allclose(
        np.tile([1.0, 0.0, 0.0], (5, 1)), prims.get_attribute_values("primvars:displayColor").numpy().reshape(-1, 3)
    )
