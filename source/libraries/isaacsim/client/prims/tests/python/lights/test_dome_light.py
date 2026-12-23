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

"""Test dome light behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for every light in ``test_light.py``.
"""

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.lights import DomeLight as Light
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Light:
    return get_test_prims(context, Light, "DomeLight", populate)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_guide_radii(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test guide radii.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_guide_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_guide_radii(values)
    output = prims.get_guide_radii()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.strategies.lists(
        hypothesis.strategies.text(alphabet="abcdefghijklmnopqrstuvwxyz", max_size=8),
        min_size=5,
        max_size=5,
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_texture_files(context: UsdContext, populate: bool, values: list[str]) -> None:
    """Test texture files.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    prims.get_texture_files()
    # round-trip values
    prims.set_texture_files(values)
    output = prims.get_texture_files()
    isaacsim_test.check_equal(output, values)


@hypothesis.given(
    values=hypothesis.strategies.lists(
        hypothesis.strategies.sampled_from(["automatic", "latlong", "mirroredBall", "angular", "cubeMapVerticalCross"]),
        min_size=5,
        max_size=5,
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_texture_formats(context: UsdContext, populate: bool, values: list[str]) -> None:
    """Test texture formats.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    prims.get_texture_formats()
    # round-trip values
    prims.set_texture_formats(values)
    output = prims.get_texture_formats()
    isaacsim_test.check_equal(output, values)


def test_define_initializers(context: UsdContext) -> None:
    """Test that ``define`` authors the given values.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(5)]
    values = np.linspace(1.0, 2.0, 5, dtype=np.float32).reshape(5, 1)
    texture_files = [f"texture{index}.hdr" for index in range(5)]
    texture_formats = ["latlong", "angular", "mirroredBall", "cubeMapVerticalCross", "automatic"]
    prims = Light.define(
        context, paths, guide_radii=values, texture_files=texture_files, texture_formats=texture_formats
    )
    isaacsim_test.check_allclose(values, prims.get_guide_radii())
    isaacsim_test.check_equal(texture_files, prims.get_texture_files())
    isaacsim_test.check_equal(texture_formats, prims.get_texture_formats())
    # the keyword is named after the guide radii it authors
    with pytest.raises(TypeError):
        Light.define(context, "/World/Other", radii=values)
