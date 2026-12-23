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

"""Test the behavior that every shape shares.

Display colors are tested through a cube, and the constructor, ``define`` and ``are_of_type`` contracts for each
concrete shape.
"""

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.shapes import Capsule, Cone, Cube, Cylinder, Plane, Shape, Sphere
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

N = 5

# Each concrete shape, its USD type, and a USD type the class does not wrap.
SHAPES = [
    (Capsule, "Capsule", "Cube"),
    (Cone, "Cone", "Cube"),
    (Cube, "Cube", "Sphere"),
    (Cylinder, "Cylinder", "Cube"),
    (Plane, "Plane", "Cube"),
    (Sphere, "Sphere", "Cube"),
]

# The shapes that are aligned with an axis.
AXIS_SHAPES = [Capsule, Cone, Cylinder, Plane]

"""
Utility functions.
"""


def _get_display_colors(prims: Shape, indices: list[int] | None = None) -> np.ndarray:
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


"""
Test cases.
"""


def test_display_colors(context: UsdContext) -> None:
    """Test display colors.

    Args:
        context: Simulation context used by the test.
    """
    # the base Shape class cannot be instantiated, so a concrete shape exercises the inherited methods
    prims = Cube.define(context, [f"/World/Prim{index}" for index in range(N)])
    # a single color token is broadcast to all the prims
    prims.set_display_colors("red")
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (N, 1)), _get_display_colors(prims))
    assert prims.get_property_metadata("primvars:displayColor", "interpolation") == ["constant"] * N
    # a single grayscale component is broadcast to the three channels
    prims.set_display_colors(0.25)
    isaacsim_test.check_allclose(np.full((N, 3), 0.25), _get_display_colors(prims))
    # one color token per prim, in any of the supported string representations
    prims.set_display_colors(["#00ff00", "k", "tab:blue", "0.5", "aquamarine"])
    expected = np.array(
        [[0, 1, 0], [0, 0, 0], [0.12156863, 0.46666667, 0.70588235], [0.5, 0.5, 0.5], [0.49803922, 1, 0.83137255]]
    )
    isaacsim_test.check_allclose(expected, _get_display_colors(prims))
    # numeric RGB triples, one per prim
    values = np.linspace(0.0, 1.0, N * 3, dtype=np.float32).reshape(N, 3)
    prims.set_display_colors(values)
    isaacsim_test.check_allclose(values, _get_display_colors(prims))
    # only the selected prims are processed
    prims.set_display_colors("red", indices=[1, 3])
    expected = values.copy()
    expected[[1, 3]] = [1.0, 0.0, 0.0]
    isaacsim_test.check_allclose(expected, _get_display_colors(prims))
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0], (2, 1)), _get_display_colors(prims, indices=[1, 3]))
    # a single grayscale component per prim spreads over the three channels
    grays = np.linspace(0.0, 1.0, N, dtype=np.float32).reshape(N, 1)
    prims.set_display_colors(grays)
    isaacsim_test.check_allclose(np.tile(grays, (1, 3)), _get_display_colors(prims))
    # unrecognized color tokens are rejected
    with pytest.raises(ValueError):
        prims.set_display_colors("not-a-color")
    # colors that match neither one nor the number of selected prims are rejected
    with pytest.raises(ValueError):
        prims.set_display_colors(["red", "green"])
    with pytest.raises(ValueError):
        prims.set_display_colors([])
    # colors that cannot be broadcast to one RGB triple per prim are rejected instead of being reinterpreted
    with pytest.raises(ValueError):
        prims.set_display_colors(np.zeros((3, N), dtype=np.float32))
    # an empty selection writes nothing, whatever the colors
    prims.set_display_colors("red", indices=[])
    prims.set_display_colors(np.zeros((3, N), dtype=np.float32), indices=[])
    isaacsim_test.check_allclose(np.tile(grays, (1, 3)), _get_display_colors(prims))


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    # the base Shape class matches any USD Gprim, which includes meshes as well as the concrete shapes
    type_names = ["Cube", "Mesh", "Camera", "Scope"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = Shape.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(Shape.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool)
    # non-existing prims
    with pytest.raises(RuntimeError):
        Shape.are_of_type(context, "/World/NonExistent")


def test_define_is_not_supported(context: UsdContext) -> None:
    """Test that the abstract base class does not define prims, unlike its concrete subclasses.

    Args:
        context: Simulation context used by the test.
    """
    with pytest.raises(TypeError):
        Shape.define(context, "/World/Prim")
    assert isinstance(Cube.define(context, "/World/Prim"), Cube)


@pytest.mark.parametrize("shape_class, type_name, other_type_name", SHAPES)
def test_concrete_are_of_type(
    context: UsdContext, shape_class: type[Shape], type_name: str, other_type_name: str
) -> None:
    """Test ``are_of_type`` of each concrete shape.

    Args:
        context: Simulation context used by the test.
        shape_class: Concrete shape class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another shape, which the class does not match.
    """
    type_names = [type_name, other_type_name, "Scope"]
    for index, name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = shape_class.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(
        shape_class.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool
    )
    # non-existing prims
    with pytest.raises(RuntimeError):
        shape_class.are_of_type(context, "/World/NonExistent")


@pytest.mark.parametrize("shape_class, type_name, other_type_name", SHAPES)
def test_concrete_define_and_wrap(
    context: UsdContext, shape_class: type[Shape], type_name: str, other_type_name: str
) -> None:
    """Test that each concrete shape defines new prims and wraps existing prims of its type only.

    Args:
        context: Simulation context used by the test.
        shape_class: Concrete shape class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another shape, which the class does not wrap.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        shape_class(context, paths)
    # non-existing paths are defined and wrapped
    prims = shape_class.define(context, paths)
    assert isinstance(prims, shape_class)
    assert len(prims) == N
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal([type_name] * N, prims.get_type_name())
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, shape_class(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        shape_class.define(context, paths[0])
    # existing prims of another type are not wrapped
    context.define_prim("/World/Other", other_type_name)
    with pytest.raises(RuntimeError):
        shape_class(context, "/World/Other")


@pytest.mark.parametrize("shape_class, type_name, other_type_name", SHAPES)
def test_concrete_define_keeps_prims_after_invalid_value(
    context: UsdContext, shape_class: type[Shape], type_name: str, other_type_name: str
) -> None:
    """Test that the prims stay defined when ``define`` rejects one of the values it authors after defining them.

    Args:
        context: Simulation context used by the test.
        shape_class: Concrete shape class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another shape (unused).
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    with pytest.raises(ValueError):
        shape_class.define(context, paths, colors="not-a-color")
    isaacsim_test.check_equal([type_name] * N, Prim(context, paths).get_type_name())


@pytest.mark.parametrize("shape_class", AXIS_SHAPES)
def test_set_axes_rejects_invalid_axes(context: UsdContext, shape_class: type[Shape]) -> None:
    """Test that the axis-aligned shapes reject axis tokens other than X, Y and Z, and author nothing.

    Args:
        context: Simulation context used by the test.
        shape_class: Axis-aligned shape class under test.
    """
    prims = shape_class.define(context, [f"/World/Prim{index}" for index in range(N)], axes="Y")
    for invalid in ["XY", "W", ""]:
        with pytest.raises(ValueError):
            prims.set_axes(invalid)
    with pytest.raises(ValueError):
        prims.set_axes(["X", "W", "Z", "X", "Y"])
    isaacsim_test.check_equal(["Y"] * N, prims.get_axes())
    # an invalid axis also fails define, after the prims are defined
    with pytest.raises(ValueError):
        shape_class.define(context, "/World/Invalid", axes="W")
    assert Prim(context, "/World/Invalid").get_type_name() == [shape_class.__name__]
