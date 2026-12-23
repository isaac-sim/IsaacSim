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

"""Test the point-based geometry base class behavior.

The constructor, ``define`` and ``are_of_type`` contracts are tested for each concrete point-based class.
"""

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.meshes import Mesh, PointBased, Points, TetMesh
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

N = 5

# Each concrete point-based class, its USD type, and a USD type the class does not wrap.
POINT_BASED = [
    (Mesh, "Mesh", "Cube"),
    (Points, "Points", "Mesh"),
    (TetMesh, "TetMesh", "Mesh"),
]


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    # the base PointBased class matches any USD point-based geometry, but not the implicit shapes
    type_names = ["Mesh", "Points", "TetMesh", "BasisCurves", "Cube", "Scope"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = PointBased.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 1, 1, 1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # non-existing prims
    with pytest.raises(RuntimeError):
        PointBased.are_of_type(context, "/World/NonExistent")


def test_define_is_not_supported(context: UsdContext) -> None:
    """Test that the abstract base class does not define prims, unlike its concrete subclasses.

    Args:
        context: Simulation context used by the test.
    """
    with pytest.raises(TypeError):
        PointBased.define(context, "/World/Prim")
    context.define_prim("/World/Existing", "Mesh")
    with pytest.raises(TypeError):
        PointBased(context, "/World/Existing")
    for index, wrapper_class in enumerate([Mesh, Points, TetMesh]):
        prims = wrapper_class.define(context, f"/World/Prim{index}")
        assert isinstance(prims, wrapper_class)
        assert isinstance(prims, PointBased)


def test_num_points(context: UsdContext) -> None:
    """Test num points, which counts points rather than their components.

    Args:
        context: Simulation context used by the test.
    """
    prims = Points.define(context, ["/World/Prim0", "/World/Prim1"])
    # prims without authored points have no points
    assert prims.num_points == [0, 0]
    # each prim holds its own number of points
    prims.set_points([np.zeros((4, 3), dtype=np.float32), np.zeros((7, 3), dtype=np.float32)])
    assert prims.num_points == [4, 7]


@pytest.mark.parametrize("wrapper_class, type_name, other_type_name", POINT_BASED)
def test_concrete_are_of_type(
    context: UsdContext, wrapper_class: type[PointBased], type_name: str, other_type_name: str
) -> None:
    """Test ``are_of_type`` of each concrete point-based class.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Concrete point-based class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another geometry, which the class does not match.
    """
    type_names = [type_name, other_type_name, "Scope"]
    for index, name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = wrapper_class.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(
        wrapper_class.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool
    )
    # non-existing prims
    with pytest.raises(RuntimeError):
        wrapper_class.are_of_type(context, "/World/NonExistent")


@pytest.mark.parametrize("wrapper_class, type_name, other_type_name", POINT_BASED)
def test_concrete_define_and_wrap(
    context: UsdContext, wrapper_class: type[PointBased], type_name: str, other_type_name: str
) -> None:
    """Test that each concrete point-based class defines new prims and wraps existing prims of its type only.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Concrete point-based class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another geometry, which the class does not wrap.
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        wrapper_class(context, paths)
    # non-existing paths are defined and wrapped
    prims = wrapper_class.define(context, paths)
    assert isinstance(prims, wrapper_class)
    assert len(prims) == N
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal([type_name] * N, prims.get_type_name())
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, wrapper_class(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        wrapper_class.define(context, paths[0])
    # existing prims of another type are not wrapped
    context.define_prim("/World/Other", other_type_name)
    with pytest.raises(RuntimeError):
        wrapper_class(context, "/World/Other")


@pytest.mark.parametrize("wrapper_class, type_name, other_type_name", POINT_BASED)
def test_concrete_define_keeps_prims_after_invalid_value(
    context: UsdContext, wrapper_class: type[PointBased], type_name: str, other_type_name: str
) -> None:
    """Test that the prims stay defined when ``define`` rejects one of the values it authors after defining them.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Concrete point-based class under test.
        type_name: USD type of the class.
        other_type_name: USD type of another geometry (unused).
    """
    paths = [f"/World/Prim{index}" for index in range(N)]
    with pytest.raises(ValueError):
        wrapper_class.define(context, paths, colors="not-a-color")
    isaacsim_test.check_equal([type_name] * N, Prim(context, paths).get_type_name())
