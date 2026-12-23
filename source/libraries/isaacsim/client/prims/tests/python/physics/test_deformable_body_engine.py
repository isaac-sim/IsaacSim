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

"""Test surface and volume deformable bodies over a physics simulation data context."""

from typing import Any

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.physics import SurfaceDeformableBody, VolumeDeformableBody
from isaacsim.common.exceptions import StatusError

from .engine_fixtures import engine, physics_context  # noqa: F401 - imported so pytest can discover the fixtures

PATHS = [f"/World/Prim{i}" for i in range(3)]
N = len(PATHS)
NODES = 4
ELEMENTS = 2


@pytest.fixture
def entity_types(request: pytest.FixtureRequest) -> list[str]:
    """Fixture providing the entity types that the mock engine resolves for the wrapped prims.

    Args:
        request: Pytest request, whose ``wrapper_class`` parameter selects the kind of deformable body.

    Returns:
        The surface or volume deformable body type, volume when the test is not parametrized.

    """
    callspec = getattr(request.node, "callspec", None)
    wrapper_class = callspec.params["wrapper_class"] if callspec else VolumeDeformableBody
    return ["surface-deformable-body"] if wrapper_class is SurfaceDeformableBody else ["volume-deformable-body"]


"""
Test cases.
"""


@pytest.mark.parametrize("wrapper_class", [SurfaceDeformableBody, VolumeDeformableBody])
def test_nodal_state(capsys: Any, engine: Any, physics_context: Any, wrapper_class: type) -> None:
    """Test the nodal state shared by surface and volume deformable bodies.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.
        wrapper_class: Deformable body class under test.
    """
    bodies = wrapper_class(physics_context, PATHS)
    assert bodies.get_context() is physics_context
    for output in (bodies.get_nodal_positions(), bodies.get_rest_nodal_positions(), bodies.get_nodal_velocities()):
        isaacsim_test.check_array(output, shape=(N, NODES, 3), dtype=wp.float32)
    isaacsim_test.check_array(
        bodies.get_element_indices(), shape=(N, ELEMENTS, bodies.num_nodes_per_element), dtype=wp.int32
    )
    other_kind = VolumeDeformableBody if wrapper_class is SurfaceDeformableBody else SurfaceDeformableBody
    with pytest.raises(StatusError):
        other_kind(physics_context, PATHS).get_element_indices()
    # the mock view checks that it receives ones of its buffer shape; a single row is broadcast
    bodies.set_nodal_positions(np.ones((N, NODES, 3), dtype=np.float32))
    bodies.set_nodal_velocities(np.ones((1, 3), dtype=np.float32))
    # indices select a subset of the bodies
    indices = np.array([0, -1], dtype=np.int64)
    isaacsim_test.check_array(bodies.get_nodal_positions(indices=indices), shape=(2, NODES, 3), dtype=wp.float32)
    isaacsim_test.check_array(bodies.get_nodal_velocities(indices=indices), shape=(2, NODES, 3), dtype=wp.float32)
    bodies.set_nodal_positions(np.ones((2, NODES, 3), dtype=np.float32), indices=indices)
    bodies.set_nodal_velocities(np.ones((2, NODES, 3), dtype=np.float32), indices=indices)
    with pytest.raises(IndexError):
        bodies.get_nodal_positions(indices=np.array([N], dtype=np.int64))


def test_volume_kinematic_targets(capsys: Any, engine: Any, physics_context: Any) -> None:
    """Test the kinematic position targets and collision elements of volume deformable bodies.

    Args:
        capsys: Pytest output-capture fixture.
        engine: Physics engine supplied by the test fixture.
        physics_context: Physics simulation data context supplied by the test fixture.
    """
    bodies = VolumeDeformableBody(physics_context, PATHS)
    isaacsim_test.check_array(bodies.get_collision_element_indices(), shape=(N, ELEMENTS, 4), dtype=wp.int32)
    positions, enabled = bodies.get_nodal_kinematic_position_targets()
    isaacsim_test.check_array(positions, shape=(N, NODES, 3), dtype=wp.float32)
    isaacsim_test.check_array(enabled, shape=(N, NODES, 1), dtype=wp.bool)
    # the engine stores a dynamic flag, so the mock zeros read as kinematic nodes
    assert np.asarray(enabled).all()
    # dynamic nodes (flag 1) at unit positions write ones to the engine buffer
    bodies.set_nodal_kinematic_position_targets(np.ones((1, 3), dtype=np.float32), enabled=np.array([False]))
    bodies.set_nodal_kinematic_position_targets(
        np.ones((1, 3), dtype=np.float32), enabled=np.array([False]), indices=np.array([1], dtype=np.int64)
    )
    positions, enabled = bodies.get_nodal_kinematic_position_targets(indices=np.array([1], dtype=np.int64))
    isaacsim_test.check_array(positions, shape=(1, NODES, 3), dtype=wp.float32)
    with pytest.raises(ValueError):
        bodies.set_nodal_kinematic_position_targets()
