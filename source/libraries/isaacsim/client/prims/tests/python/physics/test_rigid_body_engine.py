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

"""Test rigid bodies over a physics simulation data context."""

from typing import Any

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics import RigidBody
from isaacsim.common.exceptions import StatusError

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from .engine_fixtures import engine, physics_context  # noqa: F401 - imported so pytest can discover the fixtures

PATHS = [f"/World/Prim{i}" for i in range(5)]
N = len(PATHS)
NUM_SHAPES = 100


@pytest.fixture
def entity_types() -> list[str]:
    """Fixture providing the entity types that the mock engine resolves for the wrapped prims.

    Returns:
        The rigid-body type, and a contact type that the engine has no factory for.

    """
    return ["rigid-body", "rigid-contact"]


"""
Test cases.
"""


def test_metadata(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test metadata.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    assert prims.get_context() is physics_context
    assert len(prims.paths) == len(PATHS)
    assert prims.num_shapes == NUM_SHAPES


def test_context_is_required(capsys: Any, engine: Any) -> None:
    """Test that a simulation data context is required.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.

    """
    with pytest.raises(TypeError):
        RigidBody(None, PATHS)


def test_indices(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test that indices select a subset of the wrapped prims.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    assert prims.paths == PATHS
    indices = np.array([1, -1], dtype=np.int64)
    positions, orientations = prims.get_world_poses(indices=indices)
    isaacsim_test.check_array(positions, shape=(2, 3), dtype=wp.float32)
    isaacsim_test.check_array(orientations, shape=(2, 4), dtype=wp.float32)
    # The mock view checks that it receives one row per selected prim
    prims.set_world_poses(
        positions=np.ones((2, 3), dtype=np.float32),
        orientations=np.ones((2, 4), dtype=np.float32),
        indices=indices,
    )
    isaacsim_test.check_array(prims.get_masses(indices=indices), shape=(2, 1), dtype=wp.float32)
    with pytest.raises(IndexError):
        prims.get_masses(indices=np.array([N], dtype=np.int64))
    empty = np.array([], dtype=np.int64)
    isaacsim_test.check_array(prims.get_masses(indices=empty), shape=(0, 1))
    prims.set_masses(np.ones((0, 1), dtype=np.float32), indices=empty)
    for result, width in zip(prims.get_world_poses(indices=empty), (3, 4), strict=True):
        assert tuple(result.shape) == (0, width)
        assert result.numpy().dtype == np.float32
    assert tuple(prims.get_velocities(indices=empty)[0].shape) == (0, 3)


def test_world_poses(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test world poses.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    positions, orientations = prims.get_world_poses()
    isaacsim_test.check_array(positions, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(orientations, shape=(N, 4), dtype=wp.float32)
    # round-trip
    prims.set_world_poses(
        positions=np.ones((N, 3), dtype=np.float32),
        orientations=np.ones((N, 4), dtype=np.float32),
    )
    positions, orientations = prims.get_world_poses()
    isaacsim_test.check_array(positions, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(orientations, shape=(N, 4), dtype=wp.float32)


def test_velocities(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test velocities.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    linear_velocities, angular_velocities = prims.get_velocities()
    isaacsim_test.check_array(linear_velocities, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(angular_velocities, shape=(N, 3), dtype=wp.float32)
    # round-trip
    prims.set_velocities(
        linear_velocities=np.ones((N, 3), dtype=np.float32),
        angular_velocities=np.ones((N, 3), dtype=np.float32),
    )
    linear_velocities, angular_velocities = prims.get_velocities()
    isaacsim_test.check_array(linear_velocities, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(angular_velocities, shape=(N, 3), dtype=wp.float32)


@pytest.mark.parametrize("entity_types", [["articulation"]])
def test_resolve_velocity_at_read(physics_context: Any, engine: Any, entity_types: list[str]) -> None:
    """Read a rigid-body field that becomes available after wrapping prims.

    Args:
        physics_context: Simulation data context.
        engine: Active mock engine.
        entity_types: Entity types returned by the resolver on its next lookup.
    """
    prims = RigidBody(physics_context, PATHS)
    entity_types.append("rigid-body")
    linear, angular = prims.get_velocities()
    assert linear.shape == angular.shape == (N, 3)
    assert prims.num_shapes == NUM_SHAPES


@pytest.mark.parametrize("entity_types", [["articulation"]])
def test_wrench_requires_rigid_body(physics_context: Any, engine: Any) -> None:
    """Reject a rigid-body wrench on an articulation-only path.

    Args:
        physics_context: Simulation data context.
        engine: Active mock engine.
    """
    prims = RigidBody(physics_context, PATHS)
    with pytest.raises(StatusError):
        prims.apply_forces_and_torques_at_positions(forces=np.ones((N, 3), dtype=np.float32))


def test_accelerations(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test accelerations.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    linear_accelerations, angular_accelerations = prims.get_accelerations()
    isaacsim_test.check_array(linear_accelerations, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(angular_accelerations, shape=(N, 3), dtype=wp.float32)
    # a selection
    linear_accelerations, angular_accelerations = prims.get_accelerations(indices=[1, 3])
    isaacsim_test.check_array(linear_accelerations, shape=(2, 3), dtype=wp.float32)
    isaacsim_test.check_array(angular_accelerations, shape=(2, 3), dtype=wp.float32)


def test_apply_forces(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test apply forces.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    prims.apply_forces(np.ones((N, 3), dtype=np.float32))


def test_apply_forces_and_torques_at_positions(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test apply forces and torques at positions.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    prims.apply_forces_and_torques_at_positions(
        forces=np.ones((N, 3), dtype=np.float32),
        torques=np.ones((N, 3), dtype=np.float32),
        positions=np.ones((N, 3), dtype=np.float32),
    )


def test_masses(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test masses.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    # get values
    output = prims.get_masses()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.float32)
    # round-trip values
    prims.set_masses(np.ones((N, 1), dtype=np.float32))
    output = prims.get_masses()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.float32)
    # inverse masses
    output = prims.get_masses(inverse=True)
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.float32)


def test_inertias(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test inertias.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    output = prims.get_inertias()
    isaacsim_test.check_array(output, shape=(N, 9), dtype=wp.float32)
    # round-trip
    prims.set_inertias(np.ones((N, 9), dtype=np.float32))
    output = prims.get_inertias()
    isaacsim_test.check_array(output, shape=(N, 9), dtype=wp.float32)
    # inverse inertias
    output = prims.get_inertias(inverse=True)
    isaacsim_test.check_array(output, shape=(N, 9), dtype=wp.float32)


def test_coms(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test coms.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    positions, orientations = prims.get_coms()
    isaacsim_test.check_array(positions, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(orientations, shape=(N, 4), dtype=wp.float32)
    # round-trip
    prims.set_coms(
        positions=np.ones((N, 3), dtype=np.float32),
        orientations=np.ones((N, 4), dtype=np.float32),
    )
    positions, orientations = prims.get_coms()
    isaacsim_test.check_array(positions, shape=(N, 3), dtype=wp.float32)
    isaacsim_test.check_array(orientations, shape=(N, 4), dtype=wp.float32)


def test_enabled_rigid_bodies(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test enabled rigid bodies.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    output = prims.get_enabled_rigid_bodies()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)
    # round-trip
    prims.set_enabled_rigid_bodies(np.zeros((N, 1), dtype=np.uint8))
    output = prims.get_enabled_rigid_bodies()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)


def test_enabled_gravities(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test enabled gravities.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)
    # round-trip
    prims.set_enabled_gravities(np.zeros((N, 1), dtype=np.uint8))
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)


def test_rotation_format(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test that world poses accept both quaternion component orders.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    _, orientations = prims.get_world_poses(rotation_format="wxyz")
    isaacsim_test.check_array(orientations, shape=(N, 4), dtype=wp.float32)
    prims.set_world_poses(
        positions=np.ones((N, 3), dtype=np.float32),
        orientations=np.ones((N, 4), dtype=np.float32),
        rotation_format="wxyz",
    )
    with pytest.raises(ValueError, match="'rotation_format'"):
        prims.get_world_poses(rotation_format="zyxw")
    with pytest.raises(ValueError, match="'rotation_format'"):
        prims.set_world_poses(orientations=np.ones((N, 4), dtype=np.float32), rotation_format="zyxw")
    # at least one of the poses must be defined
    with pytest.raises(ValueError, match="'positions' and 'orientations'"):
        prims.set_world_poses()


def test_undefined_arguments(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test that the setters with optional arguments require at least one of them.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.

    """
    prims = RigidBody(physics_context, PATHS)
    with pytest.raises(ValueError, match="'positions' and 'orientations'"):
        prims.set_coms()
    with pytest.raises(ValueError, match="'forces' and 'torques'"):
        prims.apply_forces_and_torques_at_positions()
    with pytest.raises(ValueError, match="'linear_velocities' and 'angular_velocities'"):
        prims.set_velocities()


@pytest.mark.parametrize("method", ["get_inertias", "get_coms"])
def test_engine_only_methods_over_a_stage(capsys: Any, context: Any, method: str) -> None:
    """Test that engine-only methods raise over a USD stage.

    Args:
        capsys: Pytest output-capture fixture.
        context: USD simulation data context supplied by the test fixture.
        method: Name of the engine-only method.

    """
    context.define_prim("/World/Cube", "Cube")
    prims = RigidBody(context, "/World/Cube")
    with pytest.raises(StatusError):
        getattr(prims, method)()
    with pytest.raises(StatusError):
        prims.num_shapes
