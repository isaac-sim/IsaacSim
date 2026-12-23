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

"""Test surface and volume deformable body set-up and queries over a USD stage."""

from typing import Any

import isaacsim_test
import numpy as np
import pytest
from isaacsim.client.prims import Prim
from isaacsim.client.prims.physics import DeformableBody, SurfaceDeformableBody, VolumeDeformableBody
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

SQUARE_POINTS = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]], dtype=np.float32)

"""
Utility functions.
"""


def _define_square(context: Any, path: str) -> None:
    context.define_prim(path, "Mesh")
    mesh = Prim(context, path)
    mesh.set_attribute_values("points", SQUARE_POINTS.reshape(1, 4, 3))
    mesh.set_attribute_values("faceVertexCounts", np.array([[3, 3]], dtype=np.int32))
    mesh.set_attribute_values("faceVertexIndices", np.array([[0, 1, 2, 0, 2, 3]], dtype=np.int32))


def _define_tetrahedron(context: Any, path: str) -> None:
    context.define_prim(path, "TetMesh")
    mesh = Prim(context, path)
    points = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], dtype=np.float32)
    mesh.set_attribute_values("points", points.reshape(1, 4, 3))
    mesh.set_attribute_values("tetVertexIndices", np.array([[[0, 1, 2, 3]]], dtype=np.int32))


def _has_api(context: Any, path: str, schema_type: str) -> bool:
    return bool(np.asarray(Prim(context, path).has_api(schema_type)).item())


"""
Test cases.
"""


def test_surface_mesh(capsys: Any, context: Any) -> None:
    """Test setting up triangle meshes as surface deformable bodies.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    for i in range(3):
        _define_square(context, f"/World/Cloth{i}")
    isaacsim_test.check_array(SurfaceDeformableBody.are_of_type(context, "/World/Cloth.*"), shape=(3, 1))
    assert not np.asarray(SurfaceDeformableBody.are_of_type(context, "/World/Cloth.*")).any()

    bodies = SurfaceDeformableBody.apply(context, "/World/Cloth.*")
    assert isinstance(bodies, DeformableBody)
    assert np.asarray(SurfaceDeformableBody.are_of_type(context, "/World/Cloth.*")).all()
    assert not np.asarray(VolumeDeformableBody.are_of_type(context, "/World/Cloth.*")).any()
    for schema_type in ("OmniPhysicsDeformableBodyAPI", "OmniPhysicsSurfaceDeformableSimAPI", "PhysicsCollisionAPI"):
        assert _has_api(context, "/World/Cloth0", schema_type)
    rest_points = Prim(context, "/World/Cloth0").get_attribute_values("omniphysics:restShapePoints")
    isaacsim_test.check_allclose(SQUARE_POINTS.reshape(1, 4, 3), rest_points)

    assert bodies.get_simulation_mesh_paths() == bodies.paths
    assert bodies.get_collision_mesh_paths(indices=[2]) == ["/World/Cloth2"]
    assert bodies.num_nodes_per_element == 3
    assert bodies.num_nodes_per_body == (4, 4)
    assert bodies.num_elements_per_body == (2, 2)

    # the stage has no nodal simulation state
    with pytest.raises(StatusError):
        bodies.get_nodal_positions()
    with pytest.raises(StatusError):
        bodies.set_nodal_velocities(np.zeros((3, 4, 3), dtype=np.float32))
    with pytest.raises(StatusError):
        bodies.set_nodal_positions(np.zeros((3, 4, 3), dtype=np.float32))
    with pytest.raises(StatusError):
        bodies.get_rest_nodal_positions()
    with pytest.raises(StatusError):
        bodies.get_element_indices()


def test_volume_mesh(capsys: Any, context: Any) -> None:
    """Test setting up a tetrahedral mesh as a volume deformable body.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    _define_tetrahedron(context, "/World/Block")
    bodies = VolumeDeformableBody.apply(context, "/World/Block")
    for schema_type in ("OmniPhysicsDeformableBodyAPI", "OmniPhysicsVolumeDeformableSimAPI", "PhysicsCollisionAPI"):
        assert _has_api(context, "/World/Block", schema_type)
    faces = Prim(context, "/World/Block").get_attribute_values("surfaceFaceVertexIndices")
    np.testing.assert_array_equal(np.asarray(faces).reshape(-1, 3), [[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]])
    assert bodies.num_nodes_per_element == 4
    assert bodies.num_nodes_per_body == (4, 4)
    assert bodies.num_elements_per_body == (1, 1)

    with pytest.raises(StatusError):
        bodies.get_nodal_kinematic_position_targets()
    with pytest.raises(StatusError):
        bodies.get_collision_element_indices()


@pytest.mark.parametrize("local", [False, True], ids=["usd", "local"])
def test_kinematic_targets_from_ovstage_attribute(local: bool) -> None:
    """Read and edit kinematic targets that an ovstage stage holds as a ``float[]`` attribute, in the engine's shapes.

    The stage holds one flat array per prim and reads it as ``(rows, elements, 1)``.

    Args:
        local: Read through a local context over the stage instead of the stage itself.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def TetMesh "Block0" {}
def TetMesh "Block1" {}
def TetMesh "Partial" {}
def TetMesh "Empty" {}
""")
    paths = ["/Block0", "/Block1"]
    # x, y, z and a dynamic flag for each of the 4 nodes of each body
    targets = np.arange(2 * 4 * 4, dtype=np.float32).reshape(2, 4, 4)
    targets[..., 3] = [[1, 0, 1, 0], [0, 0, 1, 1]]
    for path, row in zip([*paths, "/Partial"], [*targets, np.zeros((15,), dtype=np.float32)], strict=True):
        stage.create_prim_attribute(path, "sim-kinematic-targets", "float[]")
        stage.write(path, "sim-kinematic-targets", row.reshape(1, -1))
    stage.create_prim_attribute("/Empty", "sim-kinematic-targets", "float[]")
    context = make_local_context(stage.stage_id, Backend.OVSTAGE) if local else stage
    try:
        bodies = VolumeDeformableBody(context, paths)
        positions, enabled = bodies.get_nodal_kinematic_position_targets(indices=[1, 0])
        np.testing.assert_array_equal(positions.numpy(), targets[[1, 0], :, :3])
        np.testing.assert_array_equal(enabled.numpy(), targets[[1, 0], :, 3:] == 0)
        # an edit of one part keeps the other, and the stage keeps one flat array per prim
        bodies.set_nodal_kinematic_position_targets(positions=np.full((1, 4, 3), -1, dtype=np.float32), indices=[1])
        targets[1, :, :3] = -1
        positions, enabled = bodies.get_nodal_kinematic_position_targets()
        np.testing.assert_array_equal(positions.numpy(), targets[..., :3])
        np.testing.assert_array_equal(enabled.numpy(), targets[..., 3:] == 0)
        np.testing.assert_array_equal(stage.read(paths, "sim-kinematic-targets").numpy(), targets.reshape(2, -1, 1))
        # 15 values are not whole nodes of 4 components
        with pytest.raises(StatusError, match="15 values per row, which are not whole columns of 4 components"):
            VolumeDeformableBody(context, "/Partial").get_nodal_kinematic_position_targets()
        # a body without nodes reads empty parts and writes nothing
        empty = VolumeDeformableBody(context, "/Empty")
        for result, width in zip(empty.get_nodal_kinematic_position_targets(), (3, 1), strict=True):
            assert tuple(result.shape) == (1, 0, width)
        empty.set_nodal_kinematic_position_targets(positions=np.empty((1, 0, 3), dtype=np.float32))
    finally:
        if local:
            context.close()
        stage.close()


def test_auto_deformable_hierarchy(capsys: Any, context: Any) -> None:
    """Test setting up an Xform with a nested mesh as an auto-deformable volume body.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Body", "Xform")
    _define_square(context, "/World/Body/Visual")
    bodies = VolumeDeformableBody.apply(context, "/World/Body")
    for schema_type in ("OmniPhysicsDeformableBodyAPI", "PhysxAutoDeformableBodyAPI"):
        assert _has_api(context, "/World/Body", schema_type)
    assert Prim(context, "/World/Body").get_relationship_targets("physxDeformableBody:cookingSourceMesh") == [
        ["/World/Body/Visual"]
    ]
    assert bodies.get_simulation_mesh_paths() == ["/World/Body/simulation_mesh"]
    assert bodies.get_collision_mesh_paths() == ["/World/Body/collision_mesh"]
    assert np.asarray(VolumeDeformableBody.are_of_type(context, "/World/Body")).all()
    # the generated meshes have no points until the physics engine cooks them
    with pytest.raises(RuntimeError):
        bodies.num_nodes_per_body


def test_invalid_prims(capsys: Any, context: Any) -> None:
    """Test that prims that cannot be deformable bodies are rejected without modifying the stage.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    _define_square(context, "/World/Cloth")
    _define_tetrahedron(context, "/World/Block")
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Empty", "Xform")
    with pytest.raises(ValueError):
        SurfaceDeformableBody.apply(context, ["/World/Cloth", "/World/Block"])
    with pytest.raises(ValueError):
        VolumeDeformableBody.apply(context, "/World/Cloth")
    with pytest.raises(ValueError):
        SurfaceDeformableBody.apply(context, "/World/Cube")
    with pytest.raises(RuntimeError):
        SurfaceDeformableBody.apply(context, "/World/Empty")
    assert not _has_api(context, "/World/Cloth", "OmniPhysicsDeformableBodyAPI")
    with pytest.raises(TypeError, match="^SurfaceDeformableBody cannot define prims: use the 'apply' method"):
        SurfaceDeformableBody.define(context, "/World/Cloth")
    with pytest.raises(TypeError, match="^VolumeDeformableBody cannot define prims"):
        VolumeDeformableBody.define(context, "/World/Block")
    with pytest.raises(TypeError):
        DeformableBody(context, "/World/Cloth")
    with pytest.raises(TypeError):
        SurfaceDeformableBody(None, "/World/Cloth")


def test_invalid_hierarchies(capsys: Any, context: Any) -> None:
    """Test that auto-deformable hierarchies that cannot be set up are rejected.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    # the meshes the physics engine would generate already exist
    context.define_prim("/World/Generated", "Xform")
    _define_square(context, "/World/Generated/Visual")
    context.define_prim("/World/Generated/simulation_mesh", "Mesh")
    with pytest.raises(RuntimeError, match="already exists"):
        SurfaceDeformableBody.apply(context, "/World/Generated")
    # a body nested in a rigid body
    context.define_prim("/World/Rigid", "Xform")
    Prim(context, "/World/Rigid").apply_api("PhysicsRigidBodyAPI")
    _define_square(context, "/World/Rigid/Cloth")
    with pytest.raises(ValueError, match="is a rigid or deformable body"):
        SurfaceDeformableBody.apply(context, "/World/Rigid/Cloth")
    # a prim with the Deformable Body API whose generated simulation mesh is missing
    context.define_prim("/World/Broken", "Xform")
    for schema_type in ("OmniPhysicsDeformableBodyAPI", "PhysxAutoDeformableBodyAPI"):
        Prim(context, "/World/Broken").apply_api(schema_type)
    with pytest.raises(RuntimeError, match="no descendant Mesh with the"):
        SurfaceDeformableBody.apply(context, "/World/Broken")
    with pytest.raises(RuntimeError, match="Unable to find the simulation mesh"):
        SurfaceDeformableBody(context, "/World/Broken").get_simulation_mesh_paths()


def test_hierarchy_with_untransformed_descendants(capsys: Any, context: Any) -> None:
    """Test that descendants that are not transformable, or have no transform operations, follow the hierarchy.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Body", "Xform")
    context.define_prim("/World/Body/Group", "Scope")
    context.define_prim("/World/Body/Group/Plain", "Xform")
    _define_square(context, "/World/Body/Group/Plain/Visual")
    bodies = SurfaceDeformableBody.apply(context, "/World/Body")
    # the cooking source is found through the non-transformable scope and the Xform without transform operations
    assert Prim(context, "/World/Body").get_relationship_targets("physxDeformableBody:cookingSourceMesh") == [
        ["/World/Body/Group/Plain/Visual"]
    ]
    assert bodies.get_simulation_mesh_paths() == ["/World/Body/simulation_mesh"]
