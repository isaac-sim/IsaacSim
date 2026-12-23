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

"""Test the behavior that every light shares.

The base light attributes are tested through a sphere light, and the constructor, ``define`` and ``are_of_type``
contracts for each concrete light.
"""

import hypothesis
import hypothesis.extra.numpy
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim

# the base Light class has no constructor binding; use a concrete SphereLight to exercise the shared API
from isaacsim.client.prims.lights import CylinderLight, DiskLight, DistantLight, DomeLight
from isaacsim.client.prims.lights import Light as BaseLight
from isaacsim.client.prims.lights import RectLight
from isaacsim.client.prims.lights import SphereLight
from isaacsim.client.prims.lights import SphereLight as Light
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

N = 5

# Each concrete light, its USD type, and a USD light type the class does not wrap.
LIGHTS = [
    (CylinderLight, "CylinderLight", "SphereLight"),
    (DiskLight, "DiskLight", "SphereLight"),
    (DistantLight, "DistantLight", "SphereLight"),
    (DomeLight, "DomeLight", "SphereLight"),
    (RectLight, "RectLight", "SphereLight"),
    (SphereLight, "SphereLight", "DiskLight"),
]

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Light:
    return get_test_prims(context, Light, "SphereLight", populate)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_intensities(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test intensities.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_intensities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_intensities(values)
    output = prims.get_intensities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_exposures(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test exposures.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_exposures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_exposures(values)
    output = prims.get_exposures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    diffuse=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
    specular=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_multipliers(context: UsdContext, populate: bool, diffuse: np.ndarray, specular: np.ndarray) -> None:
    """Test multipliers.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        diffuse: Diffuse values.
        specular: Specular values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_multipliers()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_multipliers(diffuse, specular)
    output = prims.get_multipliers()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose([diffuse, specular], output)
    # at least one of the multipliers is required
    with pytest.raises(ValueError, match="'diffuse_multipliers' and 'specular_multipliers'"):
        prims.set_multipliers()


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_enabled_normalizations(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test enabled normalizations.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_enabled_normalizations()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_normalizations(values)
    output = prims.get_enabled_normalizations()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_enabled_color_temperatures(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test enabled color temperatures.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_enabled_color_temperatures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_color_temperatures(values)
    output = prims.get_enabled_color_temperatures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_color_temperatures(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test color temperatures.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_color_temperatures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_color_temperatures(values)
    output = prims.get_color_temperatures()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(5, 3)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_colors(context: UsdContext, populate: bool, values: np.ndarray) -> None:
    """Test colors.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_colors()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float32)
    # round-trip values
    prims.set_colors(values)
    output = prims.get_colors()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output)


def test_color_tokens(context: UsdContext) -> None:
    """Test that colors are also given as color tokens, as display colors are.

    Args:
        context: Simulation context used by the test.
    """
    prims = Light.define(context, [f"/World/Prim{index}" for index in range(N)])
    # a single token or triple is broadcast to every selected prim
    prims.set_colors("red")
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1)), prims.get_colors())
    prims.set_colors([0.0, 0.0, 1.0])
    isaacsim_test.check_allclose(np.tile([0.0, 0.0, 1.0], (N, 1)), prims.get_colors())
    # one token per selected prim
    prims.set_colors(["#00ff00", "k"], indices=[1, 3])
    expected = np.tile([0.0, 0.0, 1.0], (N, 1))
    expected[1] = [0.0, 1.0, 0.0]
    expected[3] = [0.0, 0.0, 0.0]
    isaacsim_test.check_allclose(expected, prims.get_colors())
    # invalid tokens and counts are rejected
    with pytest.raises(ValueError):
        prims.set_colors("not-a-color")
    with pytest.raises(ValueError):
        prims.set_colors(["red", "green"])
    # an empty selection writes and reads nothing
    prims.set_colors("not-a-color", indices=[])
    isaacsim_test.check_allclose(expected, prims.get_colors())
    isaacsim_test.check_array(prims.get_colors(indices=[]), shape=(0, 3), dtype=wp.float32)


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    type_names = ["SphereLight", "DistantLight", "Cube", "Scope"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = BaseLight.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(
        BaseLight.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool
    )
    # non-existing prims
    with pytest.raises(RuntimeError):
        BaseLight.are_of_type(context, "/World/NonExistent")


def test_define_is_not_supported(context: UsdContext) -> None:
    """Test that the abstract base class does not define prims, unlike its concrete subclasses.

    Args:
        context: Simulation context used by the test.
    """
    with pytest.raises(TypeError):
        BaseLight.define(context, "/World/Prim")
    assert isinstance(Light.define(context, "/World/Prim"), Light)


@pytest.mark.parametrize("light_class, type_name, other_type_name", LIGHTS)
def test_concrete_are_of_type(
    context: UsdContext, light_class: type[BaseLight], type_name: str, other_type_name: str
) -> None:
    """Test ``are_of_type`` of each concrete light.

    Args:
        context: Simulation context used by the test.
        light_class: Concrete light class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another light, which the class does not match.
    """
    type_names = [type_name, other_type_name, "Scope"]
    for index, name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = light_class.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(
        light_class.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool
    )
    # non-existing prims
    with pytest.raises(RuntimeError):
        light_class.are_of_type(context, "/World/NonExistent")


@pytest.mark.parametrize("light_class, type_name, other_type_name", LIGHTS)
def test_concrete_define_and_wrap(
    context: UsdContext, light_class: type[BaseLight], type_name: str, other_type_name: str
) -> None:
    """Test that each concrete light defines new prims and wraps existing prims of its type only.

    Args:
        context: Simulation context used by the test.
        light_class: Concrete light class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another light, which the class does not wrap.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        light_class(context, paths)
    # non-existing paths are defined and wrapped, with the intensities and colors every light accepts
    intensities = np.linspace(100.0, 500.0, N, dtype=np.float32).reshape(N, 1)
    prims = light_class.define(context, paths, intensities=intensities, colors="red")
    assert isinstance(prims, light_class)
    assert len(prims) == N
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal([type_name] * N, prims.get_type_name())
    isaacsim_test.check_allclose(intensities, prims.get_intensities())
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1)), prims.get_colors())
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, light_class(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        light_class.define(context, paths[0])
    # existing prims of another type are not wrapped
    context.define_prim("/World/Other", other_type_name)
    with pytest.raises(RuntimeError):
        light_class(context, "/World/Other")


@pytest.mark.parametrize("light_class, type_name, other_type_name", LIGHTS)
def test_concrete_define_keeps_prims_after_invalid_value(
    context: UsdContext, light_class: type[BaseLight], type_name: str, other_type_name: str
) -> None:
    """Test that the prims stay defined when ``define`` rejects one of the values it authors after defining them.

    Args:
        context: Simulation context used by the test.
        light_class: Concrete light class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another light (unused).
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    with pytest.raises(ValueError):
        light_class.define(context, paths, colors="not-a-color")
    isaacsim_test.check_equal([type_name] * N, Prim(context, paths).get_type_name())
