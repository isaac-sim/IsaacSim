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

"""Test Newton MuJoCo physics scene behavior.

OpenUSD builds its schema registry once, the first time a process queries it, so schema plugins registered afterwards
stay unknown. Pytest imports this module while collecting the tests, before any test creates a stage, so importing the
MuJoCo USD converter here registers its ``mjcPhysics`` schema plugin (``MjcSceneAPI``) in time for these tests. A
missing converter fails the collection of this module instead of skipping its tests.
"""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import mujoco_usd_converter  # noqa: F401 - registers the mjcPhysics USD schema plugin on import
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics_scenes import NewtonMjcScene, PhysicsScene

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: Any, populate: Any, count: int = 5) -> Any:
    """Build a NewtonMjcScene wrapper.

    The module import of ``mujoco_usd_converter`` registers the schema plugin that provides ``MjcSceneAPI``.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        count: Number of prims to wrap.

    Returns:
        The wrapper over the test prims.
    """
    prims = get_test_prims(context, NewtonMjcScene, "PhysicsScene", populate, count)
    # wrapping does not apply any schema, so populated prims carry the schemas that 'define' applies
    if populate:
        prims.apply_api("NewtonSceneAPI")
        prims.apply_api("MjcSceneAPI")
    return prims


def _check_tokens(prims: Any, setter: str, getter: str, default: str, values: list, invalid: str) -> None:
    """Check the round-trip of a token-valued setting.

    Args:
        prims: Wrapper over the test prims.
        setter: Name of the setter exercised by the test.
        getter: Name of the getter exercised by the test.
        default: Expected value before anything is written.
        values: Accepted tokens exercised by the test.
        invalid: Token that must be rejected.
    """
    # get values
    isaacsim_test.check_equal([default] * 5, getattr(prims, getter)())
    # a single token is applied to every selected prim
    for value in values:
        getattr(prims, setter)(value)
        isaacsim_test.check_equal([value] * 5, getattr(prims, getter)())
    # one token per prim
    per_prim = [values[index % len(values)] for index in range(5)]
    getattr(prims, setter)(per_prim)
    isaacsim_test.check_equal(per_prim, getattr(prims, getter)())
    # unsupported tokens are rejected, naming the argument
    with pytest.raises(ValueError, match=f"'{setter.removeprefix('set_')}'"):
        getattr(prims, setter)(invalid)


"""
Test cases.
"""


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(min_value=1e-6, max_value=1.0),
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
    # round-trip values: unlike the other solvers, the MuJoCo delta time is stored as a duration
    prims.set_delta_times(delta_times=values)
    output = prims.get_delta_times()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)
    # the solver-agnostic step frequency is kept in sync
    isaacsim_test.check_equal(
        np.round(1.0 / values).astype(np.int32), prims.get_attribute_values("newton:timeStepsPerSecond")
    )
    # out-of-range delta times are rejected
    for value in [0.0, -0.1, 1.1]:
        with pytest.raises(ValueError):
            prims.set_delta_times(np.array([value], dtype=np.float64))


@pytest.mark.parametrize("populate", [True, False])
def test_time_steps_per_second(capsys: Any, context: Any, populate: Any) -> None:
    """Test time steps per second.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_time_steps_per_second()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    # round-trip values
    values = np.array([[1], [30], [60], [500], [1000]], dtype=np.int32)
    prims.set_time_steps_per_second(values)
    output = prims.get_time_steps_per_second()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.int32)
    isaacsim_test.check_equal(values, output)
    # the MuJoCo attribute holds the reciprocal duration, and the solver-agnostic one the frequency
    isaacsim_test.check_allclose(1.0 / values.astype(np.float64), prims.get_attribute_values("mjc:option:timestep"))
    isaacsim_test.check_equal(values, prims.get_attribute_values("newton:timeStepsPerSecond"))
    # non-positive step frequencies are rejected
    for value in [0, -1]:
        with pytest.raises(ValueError):
            prims.set_time_steps_per_second(np.array([value], dtype=np.int32))
    with pytest.raises(ValueError):
        prims.set_time_steps_per_second(np.array([60.0, np.nan], dtype=np.float64))
    # without 'MjcSceneAPI' there is no MuJoCo attribute to read, so the base value is reported
    PhysicsScene(context, prims.paths).set_time_steps_per_second(np.array([333], dtype=np.int32))
    prims.remove_api("MjcSceneAPI")
    isaacsim_test.check_equal(np.full((5, 1), 333, dtype=np.int32), prims.get_time_steps_per_second())
    # the delta time keeps its dtype whichever attribute it is read from
    isaacsim_test.check_array(prims.get_delta_times(), shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(np.full((5, 1), 1 / 333.0), prims.get_delta_times())


@pytest.mark.parametrize("populate", [True, False])
def test_integrators(capsys: Any, context: Any, populate: Any) -> None:
    """Test integrators.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    _check_tokens(
        _get_prims(context, populate),
        "set_integrators",
        "get_integrators",
        "euler",
        ["rk4", "implicit", "implicitfast"],
        "verlet",
    )


@pytest.mark.parametrize("populate", [True, False])
def test_solvers(capsys: Any, context: Any, populate: Any) -> None:
    """Test constraint solver algorithms.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    _check_tokens(_get_prims(context, populate), "set_solvers", "get_solvers", "newton", ["pgs", "cg"], "PGS")


@pytest.mark.parametrize("populate", [True, False])
def test_cones(capsys: Any, context: Any, populate: Any) -> None:
    """Test friction cone types.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    _check_tokens(_get_prims(context, populate), "set_cones", "get_cones", "pyramidal", ["elliptic"], "conic")


@pytest.mark.parametrize("populate", [True, False])
def test_jacobians(capsys: Any, context: Any, populate: Any) -> None:
    """Test constraint Jacobian types.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    _check_tokens(
        _get_prims(context, populate), "set_jacobians", "get_jacobians", "auto", ["dense", "sparse"], "banded"
    )


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.int32,
        shape=(5, 1),
        elements=hypothesis.strategies.integers(min_value=1, max_value=1000),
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
    # the MuJoCo attribute and the solver-agnostic one are kept in sync
    isaacsim_test.check_equal(values, prims.get_attribute_values("mjc:option:iterations"))
    isaacsim_test.check_equal(values, prims.get_attribute_values("newton:maxSolverIterations"))
    # MuJoCo has no solver-default sentinel, so negative counts are rejected before anything is written
    for invalid in [np.array([-1], dtype=np.int32), np.array([2.5])]:
        with pytest.raises(ValueError, match="'iterations'"):
            prims.set_max_solver_iterations(invalid)
    isaacsim_test.check_equal(values, prims.get_max_solver_iterations())
    # without 'MjcSceneAPI' there is no MuJoCo attribute to read, so the base value is reported
    PhysicsScene(context, prims.paths).set_max_solver_iterations(np.array([-1], dtype=np.int32))
    prims.remove_api("MjcSceneAPI")
    isaacsim_test.check_equal(np.full((5, 1), -1, dtype=np.int32), prims.get_max_solver_iterations())


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_tolerances(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test solver tolerances.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_tolerances()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_tolerances(values)
    output = prims.get_tolerances()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_impedance_ratios(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test impedance ratios.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_impedance_ratios()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_impedance_ratios(values)
    output = prims.get_impedance_ratios()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 3),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_winds(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test wind velocities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_winds()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float64)
    # round-trip values
    prims.set_winds(values)
    output = prims.get_winds()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_medium_densities(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test medium densities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_medium_densities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_medium_densities(values)
    output = prims.get_medium_densities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(
        dtype=np.float64,
        shape=(5, 1),
        elements=isaacsim_test.finite_float_elements(),
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_medium_viscosities(capsys: Any, context: Any, populate: Any, values: Any) -> None:
    """Test medium viscosities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_medium_viscosities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    # round-trip values
    prims.set_medium_viscosities(values)
    output = prims.get_medium_viscosities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float64)
    isaacsim_test.check_allclose(values, output)


def test_define(capsys: Any, context: Any) -> None:
    """Test defining new prims, and wrapping existing prims only.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    paths = ["/World/Prim0", "/World/Prim1"]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        NewtonMjcScene(context, paths)
    # non-existing paths are defined as Physics Scene prims carrying both scene schemas
    prims = _get_prims(context, populate=False, count=2)
    assert isinstance(prims, NewtonMjcScene)
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["PhysicsScene", "PhysicsScene"], prims.get_type_name())
    isaacsim_test.check_equal(np.ones((2, 1), dtype=np.bool_), prims.has_api("MjcSceneAPI"))
    isaacsim_test.check_equal(np.ones((2, 1), dtype=np.bool_), prims.has_api("NewtonSceneAPI"))
    # existing prims can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, NewtonMjcScene(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        NewtonMjcScene.define(context, paths[0])
    # wrapping an existing Physics Scene prim does not apply any schema
    context.define_prim("/World/Plain", "PhysicsScene")
    plain = NewtonMjcScene(context, "/World/Plain")
    isaacsim_test.check_equal(np.zeros((1, 1), dtype=np.bool_), plain.has_api("MjcSceneAPI"))
    isaacsim_test.check_equal(np.zeros((1, 1), dtype=np.bool_), plain.has_api("NewtonSceneAPI"))
    # existing prims of another type are rejected
    context.define_prim("/World/Scope", "Scope")
    with pytest.raises(RuntimeError):
        NewtonMjcScene(context, "/World/Scope")
