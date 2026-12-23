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

"""Test physics scene behavior."""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics_scenes import PhysicsScene
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.usd import Backend, make_usd_context

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: Any, populate: Any) -> Any:
    prims = get_test_prims(context, PhysicsScene, "PhysicsScene", populate)
    # wrapping does not apply any schema, so populated prims carry the schema that 'define' applies
    if populate:
        prims.apply_api("NewtonSceneAPI")
    return prims


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 3),
        elements=isaacsim_test.finite_float_elements(min_value=-1e3, max_value=1e3),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_gravities(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test gravities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_gravities()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float32)
    # round-trip values
    prims.set_gravities(values)
    output = prims.get_gravities()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float32)
    isaacsim_test.check_allclose(values, output, atol=1e-3)
    # a single vector is applied to every selected prim
    prims.set_gravities(np.array([0.0, 0.0, -9.81], dtype=np.float32))
    isaacsim_test.check_allclose(np.tile([0.0, 0.0, -9.81], (5, 1)).astype(np.float32), prims.get_gravities())
    # a zero-length vector keeps the stage's down direction
    prims.set_gravities(np.zeros((1, 3), dtype=np.float32))
    isaacsim_test.check_allclose(np.zeros((5, 3), dtype=np.float32), prims.get_gravities())
    isaacsim_test.check_allclose(
        np.tile([0.0, 0.0, -1.0], (5, 1)).astype(np.float32), prims.get_attribute_values("physics:gravityDirection")
    )
    # a value count that is not a multiple of three is rejected
    with pytest.raises(ValueError):
        prims.set_gravities(np.zeros((5,), dtype=np.float32))
    # an empty selection reads an empty (0, 3) array and writes nothing
    empty = np.array([], dtype=np.int32)
    isaacsim_test.check_array(prims.get_gravities(indices=empty), shape=(0, 3), dtype=wp.float32)
    prims.set_gravities(np.array([1.0, 0.0, 0.0], dtype=np.float32), indices=empty)
    isaacsim_test.check_allclose(np.zeros((5, 3), dtype=np.float32), prims.get_gravities())


@pytest.mark.parametrize("populate", [True, False])
def test_gravities_sentinels(capsys: Any, context: Any, populate: Any) -> None:
    """Test the USD sentinels that gravity resolves against.

    A zero direction and a negative magnitude are two independent requests, and the standard
    gravity they resolve to is expressed in stage units.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # an unauthored gravity falls along the stage's down direction
    isaacsim_test.check_allclose(np.tile([0.0, 0.0, -9.81], (5, 1)).astype(np.float32), prims.get_gravities())
    # a magnitude authored on its own falls along the stage's down direction too
    prims.set_attribute_values("physics:gravityMagnitude", np.array([4.0], dtype=np.float32))
    isaacsim_test.check_allclose(np.tile([0.0, 0.0, -4.0], (5, 1)).astype(np.float32), prims.get_gravities())
    # any negative magnitude, not only the -inf default, requests the standard gravity
    prims.set_attribute_values("physics:gravityMagnitude", np.array([-1.0], dtype=np.float32))
    prims.set_attribute_values("physics:gravityDirection", np.array([1.0, 0.0, 0.0], dtype=np.float32))
    isaacsim_test.check_allclose(np.tile([9.81, 0.0, 0.0], (5, 1)).astype(np.float32), prims.get_gravities())

    # The OpenUSD backend opens a stage in another convention for authoring, such as an asset to convert; its
    # gravity resolves along its own down axis, and the standard gravity is expressed in its units.
    other = make_usd_context(Backend.OPENUSD)
    other.create_from_string('#usda 1.0\n(upAxis = "Y"; metersPerUnit = 0.01)\n')
    try:
        other_prims = _get_prims(other, populate)
        isaacsim_test.check_allclose(
            np.tile([0.0, -981.0, 0.0], (5, 1)).astype(np.float32), other_prims.get_gravities()
        )
        # an authored magnitude is stored in stage units too, so it needs no conversion
        other_prims.set_gravities(np.array([0.0, 0.0, -981.0], dtype=np.float32))
        isaacsim_test.check_allclose(
            np.full((5, 1), 981.0, dtype=np.float32), other_prims.get_attribute_values("physics:gravityMagnitude")
        )
    finally:
        other.close()


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=(5, 1),
        elements=hypothesis.strategies.sampled_from([1.0, 0.5, 1 / 30.0, 1 / 60.0, 1 / 120.0, 1 / 1000.0]),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_delta_times(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test delta times.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_delta_times()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values: each sampled delta time is the exact inverse of an integer frequency
    prims.set_delta_times(delta_times=values)
    output = prims.get_delta_times()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)
    # the delta time is the reciprocal view of the step frequency
    isaacsim_test.check_allclose(np.round(1.0 / values).astype(np.int32), prims.get_time_steps_per_second())
    # a subset of the wrapped prims can be addressed
    prims.set_delta_times(np.full((5, 1), 1 / 60.0, dtype=np.float32))
    prims.set_delta_times(np.array([1 / 120.0], dtype=np.float32), indices=np.array([1, 3]))
    isaacsim_test.check_allclose(
        np.array([[1 / 60.0], [1 / 120.0], [1 / 60.0], [1 / 120.0], [1 / 60.0]]), prims.get_delta_times()
    )
    isaacsim_test.check_allclose(np.full((2, 1), 1 / 120.0), prims.get_delta_times(indices=np.array([1, 3])))
    # an empty selection reads an empty array and writes nothing
    isaacsim_test.check_array(prims.get_delta_times(indices=np.array([], dtype=np.int32)), shape=(0, 1))
    prims.set_delta_times(np.array([0.5]), indices=np.array([], dtype=np.int32))
    isaacsim_test.check_allclose(
        np.array([[1 / 60.0], [1 / 120.0], [1 / 60.0], [1 / 120.0], [1 / 60.0]]), prims.get_delta_times()
    )
    # out-of-range delta times are rejected, naming the argument
    for value in [0.0, -0.1, 1.1, 1e-12, np.nan]:
        with pytest.raises(ValueError, match="'delta_times'"):
            prims.set_delta_times(np.array([value], dtype=np.float32))


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.int32,
        shape=(5, 1),
        elements=hypothesis.strategies.integers(min_value=1, max_value=10000),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_time_steps_per_second(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test time steps per second.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_time_steps_per_second()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    # round-trip values
    prims.set_time_steps_per_second(values)
    output = prims.get_time_steps_per_second()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    isaacsim_test.check_equal(values, output)
    # a single value is applied to every selected prim
    prims.set_time_steps_per_second(np.array([240], dtype=np.int32))
    isaacsim_test.check_equal(np.full((5, 1), 240, dtype=np.int32), prims.get_time_steps_per_second())
    # non-positive step frequencies are rejected before anything is written, naming the argument
    invalid_values = [
        np.array([0], dtype=np.int32),
        np.array([-1], dtype=np.int32),
        np.array([60.0, np.nan]),
        np.array([0.5]),  # below 1 Hz, like a delta time above 1 s
        np.array([60.5]),  # not an integer
        np.array([2.0**31]),  # does not fit in the 32-bit attribute
    ]
    for invalid in invalid_values:
        with pytest.raises(ValueError, match="'time_steps_per_second'"):
            prims.set_time_steps_per_second(invalid)
    isaacsim_test.check_equal(np.full((5, 1), 240, dtype=np.int32), prims.get_time_steps_per_second())
    # an empty selection reads an empty array
    isaacsim_test.check_array(prims.get_time_steps_per_second(indices=np.array([], dtype=np.int32)), shape=(0, 1))


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_enabled_gravities(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test enabled gravities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_gravities(values)
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)
    # a single value is applied to every selected prim
    prims.set_enabled_gravities(np.array([False]))
    isaacsim_test.check_equal(np.zeros((5, 1), dtype=np.bool_), prims.get_enabled_gravities())


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.int32,
        shape=(5, 1),
        elements=hypothesis.strategies.integers(min_value=-1, max_value=1000),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_max_solver_iterations(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test maximum solver iterations.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_max_solver_iterations()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    # round-trip values
    prims.set_max_solver_iterations(values)
    output = prims.get_max_solver_iterations()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    isaacsim_test.check_equal(values, output)
    # a single value is applied to every selected prim
    prims.set_max_solver_iterations(np.array([32], dtype=np.int32))
    isaacsim_test.check_equal(np.full((5, 1), 32, dtype=np.int32), prims.get_max_solver_iterations())


def test_define(capsys: Any, context: Any) -> None:
    """Test defining new prims, and wrapping existing prims only.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    paths = ["/World/Prim0", "/World/Prim1"]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        PhysicsScene(context, paths)
    # non-existing paths are defined as Physics Scene prims carrying the Newton scene schema
    prims = PhysicsScene.define(context, paths)
    assert isinstance(prims, PhysicsScene)
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["PhysicsScene", "PhysicsScene"], prims.get_type_name())
    isaacsim_test.check_equal(np.ones((2, 1), dtype=np.bool_), prims.has_api("NewtonSceneAPI"))
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, PhysicsScene(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        PhysicsScene.define(context, paths[0])
    # wrapping an existing Physics Scene prim does not apply any schema
    context.define_prim("/World/Plain", "PhysicsScene")
    plain = PhysicsScene(context, "/World/Plain")
    isaacsim_test.check_equal(np.zeros((1, 1), dtype=np.bool_), plain.has_api("NewtonSceneAPI"))
    # so only the attributes of the Physics Scene type itself are available
    isaacsim_test.check_allclose(np.array([[0.0, 0.0, -9.81]], dtype=np.float32), plain.get_gravities())
    with pytest.raises(StatusError) as error:
        plain.get_time_steps_per_second()
    assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    # existing prims of another type are rejected
    context.define_prim("/World/Scope", "Scope")
    with pytest.raises(RuntimeError):
        PhysicsScene(context, "/World/Scope")


def test_are_of_type(capsys: Any, context: Any) -> None:
    """Test are of type.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    type_names = ["PhysicsScene", "Scope", "Xform"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = PhysicsScene.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 0, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(
        PhysicsScene.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool
    )
    # non-existing prims
    with pytest.raises(RuntimeError):
        PhysicsScene.are_of_type(context, "/World/NonExistent")


def test_get_physics_scene_paths(capsys: Any, context: Any) -> None:
    """Test get physics scene paths.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    # an empty stage holds no physics scene
    isaacsim_test.check_equal([], PhysicsScene.get_physics_scene_paths(context))
    # scenes are found at any depth, and prims of other types are ignored
    context.define_prim("/World/Scope", "Scope")
    context.define_prim("/World/Scope/Nested", "PhysicsScene")
    context.define_prim("/RootScene", "PhysicsScene")
    isaacsim_test.check_equal(
        sorted(["/RootScene", "/World/Scope/Nested"]), sorted(PhysicsScene.get_physics_scene_paths(context))
    )
