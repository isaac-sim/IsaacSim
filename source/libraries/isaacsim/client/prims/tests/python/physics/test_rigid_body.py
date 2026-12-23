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

"""Test rigid body behavior."""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.physics import Articulation, ColliderBody, RigidBody
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

"""
Utility functions.
"""


def _get_paths(context: Any) -> Any:
    for path in [f"/World/Prim{i}" for i in range(5)]:
        context.define_prim(path, "Cube")
    return "/World/Prim.*"


"""
Test cases.
"""


@hypothesis.given(
    masses=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 1), elements=isaacsim_test.finite_float_elements()
    ),
)
def test_masses(capsys: Any, context: Any, masses: Any) -> None:
    """Test masses.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        masses: Masses values.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output = prims.get_masses()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_masses(masses)
    output = prims.get_masses()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(masses, output)
    # inverse masses
    output = prims.get_masses(inverse=True)
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(1.0 / (masses + 1e-8), output)


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_repeated_mass_property_reads(backend: Backend) -> None:
    """Read masses, inverse masses and densities in the requested prim order.

    Args:
        backend: Stage implementation used by the context.
    """
    context = make_usd_context(backend)
    context.create()
    try:
        for path in ("/A", "/B"):
            context.define_prim(path, "Cube")
        bodies = RigidBody.apply(context, ["/A", "/B"])
        bodies.set_masses(np.array([[2], [4]], dtype=np.float32))
        bodies.set_densities(np.array([[3], [6]], dtype=np.float32))
        indices = [1, 0, 1]
        np.testing.assert_allclose(bodies.get_masses(indices=indices).numpy(), [[4], [2], [4]])
        np.testing.assert_allclose(bodies.get_masses(indices=indices, inverse=True).numpy(), [[0.25], [0.5], [0.25]])
        np.testing.assert_allclose(bodies.get_densities(indices=indices).numpy(), [[6], [3], [6]])
    finally:
        context.close()


@hypothesis.given(
    densities=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 1), elements=isaacsim_test.finite_float_elements()
    ),
)
def test_densities(capsys: Any, context: Any, densities: Any) -> None:
    """Test densities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        densities: Densities values.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output = prims.get_densities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_densities(densities)
    output = prims.get_densities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(densities, output)


@hypothesis.given(
    thresholds=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 1), elements=isaacsim_test.finite_float_elements()
    ),
)
def test_sleep_thresholds(capsys: Any, context: Any, thresholds: Any) -> None:
    """Test sleep thresholds.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        thresholds: Thresholds values.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output = prims.get_sleep_thresholds()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    # round-trip values
    prims.set_sleep_thresholds(thresholds)
    output = prims.get_sleep_thresholds()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(thresholds, output)


@hypothesis.given(
    linear_velocities=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 3), elements=isaacsim_test.finite_float_elements()
    ),
    angular_velocities=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 3), elements=isaacsim_test.finite_float_elements()
    ),
)
def test_velocities(capsys: Any, context: Any, linear_velocities: Any, angular_velocities: Any) -> None:
    """Test velocities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        linear_velocities: Linear velocities values.
        angular_velocities: Angular velocities values.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output_linear_velocities, output_angular_velocities = prims.get_velocities()
    isaacsim_test.check_array(output_linear_velocities, shape=(5, 3), dtype=wp.float32)
    isaacsim_test.check_array(output_angular_velocities, shape=(5, 3), dtype=wp.float32)
    # round-trip values
    prims.set_velocities(linear_velocities, angular_velocities)
    output_linear_velocities, output_angular_velocities = prims.get_velocities()
    isaacsim_test.check_array(output_linear_velocities, shape=(5, 3), dtype=wp.float32)
    isaacsim_test.check_array(output_angular_velocities, shape=(5, 3), dtype=wp.float32)
    isaacsim_test.check_allclose(linear_velocities, output_linear_velocities)
    isaacsim_test.check_allclose(angular_velocities, output_angular_velocities)
    # at least one of the velocities must be defined
    with pytest.raises(ValueError, match="'linear_velocities' and 'angular_velocities'"):
        prims.set_velocities()


def test_world_poses(capsys: Any, context: Any) -> None:
    """Test the world poses of rigid bodies over a USD stage, which are the poses of the prims.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    prims.reset_xform_op_properties()
    positions = np.arange(15, dtype=np.float32).reshape(5, 3)
    orientations = np.tile([0.0, 0.0, 0.0, 1.0], (5, 1)).astype(np.float32)
    prims.set_world_poses(positions, orientations)
    output_positions, output_orientations = prims.get_world_poses()
    isaacsim_test.check_allclose(positions, output_positions, atol=1e-5)
    isaacsim_test.check_allclose(orientations, output_orientations, atol=1e-5)
    # the 'wxyz' rotation format reorders the quaternion components
    _, output_orientations = prims.get_world_poses(rotation_format="wxyz")
    isaacsim_test.check_allclose(np.tile([1.0, 0.0, 0.0, 0.0], (5, 1)), output_orientations, atol=1e-5)
    # at least one of the poses must be defined
    with pytest.raises(ValueError, match="'positions' and 'orientations'"):
        prims.set_world_poses()


def test_unavailable_fields(capsys: Any, context: Any) -> None:
    """Test that the stage reports its unavailable rigid-body fields.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    with pytest.raises(StatusError, match="accelerations"):
        prims.get_accelerations()
    with pytest.raises(StatusError, match="forces"):
        prims.apply_forces(np.zeros((5, 3), dtype=np.float32))
    with pytest.raises(StatusError, match="num-shapes"):
        prims.num_shapes  # noqa: B018 - the property access is what raises


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
@pytest.mark.parametrize("local", [False, True], ids=["usd", "local"])
def test_accelerations_from_stage_attribute(backend: Backend, local: bool) -> None:
    """Read authored accelerations in the engine's ``(N, 3)`` shapes over a USD stage and a local context.

    An ovstage stage reads a ``float[]`` attribute as ``(rows, elements, 1)``, an OpenUSD stage as
    ``(rows, elements)``.

    Args:
        backend: Stage implementation under test.
        local: Read through a local context over the stage instead of the stage itself.
    """
    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "A" {
    custom float[] accelerations = [1, 2, 3, 4, 5, 6]
}
def Xform "B" {
    custom float[] accelerations = [7, 8, 9, 10, 11, 12]
}
def Xform "C" {
    custom float[] accelerations = [13, 14, 15, 16, 17, 18]
}
def Xform "Unauthored" {
}
def Xform "Wide" {
    custom float[] accelerations = [1, 2, 3, 4, 5, 6, 7]
}
def Mesh "Points" {
    vector3f[] accelerations = [(1, 2, 3), (4, 5, 6)]
}
""")
    context = make_local_context(stage.stage_id, backend) if local else stage
    try:
        bodies = RigidBody(context, ["/A", "/B", "/C"])
        expected = np.arange(1, 19, dtype=np.float32).reshape(3, 6)
        for indices in (None, [2, 0], [1, 1]):
            rows = expected if indices is None else expected[indices]
            linear, angular = bodies.get_accelerations(indices=indices)
            isaacsim_test.check_array([linear, angular], shape=(len(rows), 3), dtype=wp.float32)
            np.testing.assert_array_equal(linear.numpy(), rows[:, :3])
            np.testing.assert_array_equal(angular.numpy(), rows[:, 3:])
        for result in bodies.get_accelerations(indices=[]):
            assert tuple(result.shape) == (0, 3)
        # a body without the attribute fails the whole read, as do 7 values and the per-point accelerations of a mesh
        with pytest.raises(StatusError, match="accelerations"):
            RigidBody(context, ["/A", "/Unauthored"]).get_accelerations()
        with pytest.raises(StatusError, match="7 values per row, which are not 6 components"):
            RigidBody(context, "/Wide").get_accelerations()
        with pytest.raises(StatusError, match="neither rows of"):
            RigidBody(context, "/Points").get_accelerations()
    finally:
        if local:
            context.close()
        stage.close()


@pytest.mark.parametrize("local", [False, True], ids=["usd", "local"])
def test_coms_from_ovstage_attribute(local: bool) -> None:
    """Read and edit centers of mass that an ovstage stage holds as a ``float[]`` attribute, in the engine's shapes.

    Args:
        local: Read through a local context over the stage instead of the stage itself.
    """
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "A" {}\ndef Xform "B" {}\ndef Xform "Empty" {}\n')
    expected = np.array([[1, 2, 3, 0, 0, 0, 1], [4, 5, 6, 0, 0, 1, 0]], dtype=np.float32)
    for path, row in zip(["/A", "/B"], expected, strict=True):
        stage.create_prim_attribute(path, "rigid-body:coms", "float[]")
        stage.write(path, "rigid-body:coms", row.reshape(1, 7))
    stage.create_prim_attribute("/Empty", "rigid-body:coms", "float[]")
    context = make_local_context(stage.stage_id, Backend.OVSTAGE) if local else stage
    try:
        bodies = RigidBody(context, ["/A", "/B"])
        positions, orientations = bodies.get_coms(indices=[1, 0])
        np.testing.assert_array_equal(positions.numpy(), expected[[1, 0], :3])
        np.testing.assert_array_equal(orientations.numpy(), expected[[1, 0], 3:])
        # an edit of one part keeps the other, and the stage keeps one flat array per prim
        bodies.set_coms(positions=np.array([[7, 8, 9]], dtype=np.float32), indices=[1])
        expected[1, :3] = [7, 8, 9]
        positions, orientations = bodies.get_coms()
        np.testing.assert_array_equal(positions.numpy(), expected[:, :3])
        np.testing.assert_array_equal(orientations.numpy(), expected[:, 3:])
        np.testing.assert_array_equal(stage.read(["/A", "/B"], "rigid-body:coms").numpy(), expected.reshape(2, 7, 1))
        # an empty selection writes nothing
        bodies.set_coms(positions=np.empty((0, 3), dtype=np.float32), indices=[])
        np.testing.assert_array_equal(stage.read(["/A", "/B"], "rigid-body:coms").numpy(), expected.reshape(2, 7, 1))
        # a selected row without its 7 values fails a write as it fails a read
        empty = RigidBody(context, ["/A", "/Empty"])
        with pytest.raises(StatusError, match="0 values per row, which are not 7 components"):
            empty.get_coms(indices=[1])
        with pytest.raises(StatusError, match="0 values per row, which are not 7 components"):
            empty.set_coms(positions=np.array([[1, 2, 3]], dtype=np.float32), indices=[1])
        empty.set_coms(positions=np.array([[7, 8, 9]], dtype=np.float32), indices=[0])
        expected[0, :3] = [7, 8, 9]
        np.testing.assert_array_equal(stage.read(["/A", "/B"], "rigid-body:coms").numpy(), expected.reshape(2, 7, 1))
    finally:
        if local:
            context.close()
        stage.close()


def test_empty_selection(capsys: Any, context: Any) -> None:
    """Test that an empty selection reads empty arrays and writes nothing.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    masses = np.arange(1, 6, dtype=np.float32).reshape(-1, 1)
    prims = RigidBody.apply(context, _get_paths(context), masses=masses)
    empty = np.array([], dtype=np.int32)
    isaacsim_test.check_array(prims.get_masses(indices=empty), shape=(0, 1))
    linear_velocities, angular_velocities = prims.get_velocities(indices=empty)
    isaacsim_test.check_array([linear_velocities, angular_velocities], shape=(0, 3))
    prims.set_masses(np.array([100.0], dtype=np.float32), indices=empty)
    isaacsim_test.check_allclose(masses, prims.get_masses())


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
@pytest.mark.parametrize("wrapper", [RigidBody, Articulation])
def test_world_position_edit_preserves_local_rotation(backend: Backend, wrapper: type) -> None:
    """Move a body under a nonuniformly scaled parent while retaining its local quaternion.

    Args:
        backend: Stage implementation under test.
        wrapper: Physics prim used to write the world position.
    """
    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "Parent" {
    double3 xformOp:scale = (3, 2, 1)
    uniform token[] xformOpOrder = ["xformOp:scale"]
    def Xform "Child" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]) {
        double3 xformOp:translate = (0, 0, 0)
        quatd xformOp:orient = (0.92736184955, 0.1, 0.2, 0.3)
        double3 xformOp:scale = (1, 1, 1)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
    }
}
""")
    try:
        child = Xform(stage, "/Parent/Child")
        rotation = child.get_local_poses(rotation_format="xyzw")[1].numpy().copy()
        body = wrapper(stage, "/Parent/Child")
        body.set_world_poses(positions=[[6.0, 4.0, 1.0]])
        np.testing.assert_allclose(child.get_world_poses()[0].numpy(), [[6.0, 4.0, 1.0]])
        np.testing.assert_allclose(child.get_local_poses(rotation_format="xyzw")[1].numpy(), rotation, atol=1e-6)
    finally:
        stage.close()


def test_local_velocities_through_finalize() -> None:
    """Read and write the stage's velocity fields on both sides of finalization without a running engine."""
    context = make_local_context()
    context.create()
    try:
        context.define_prim("/Body", "Cube")
        body = RigidBody.apply(context, "/Body")
        linear = np.array([[1, 2, 3]], dtype=np.float32)
        angular = np.array([[0, 0, np.pi]], dtype=np.float32)
        body.set_velocities(linear, angular)
        context.finalize()
        actual_linear, actual_angular = body.get_velocities()
        np.testing.assert_allclose(actual_linear.numpy(), linear)
        np.testing.assert_allclose(actual_angular.numpy(), angular)
        body.set_velocities(-linear, -angular)
        np.testing.assert_allclose(context.read("/Body", "physics:velocity").numpy(), -linear)
        np.testing.assert_allclose(context.read("/Body", "physics:angularVelocity").numpy(), [[0, 0, -180]])
    finally:
        context.close()


def test_velocity_broadcast_and_repeated_reads(context: Any) -> None:
    """Broadcast each vector to the selected bodies and restore repeated rows in the requested order.

    Args:
        context: Stage that holds the rigid bodies.
    """
    paths = ["/A", "/B"]
    for path in paths:
        context.define_prim(path, "Cube")
    bodies = RigidBody.apply(context, paths)
    velocity = np.array([[1.0, 2.0, 3.0]], dtype=np.float32)
    bodies.set_velocities(linear_velocities=velocity, angular_velocities=velocity)
    bodies.set_velocities(linear_velocities=-velocity[0], indices=[1])
    linear, angular = bodies.get_velocities(indices=[1, 0, 1])
    np.testing.assert_allclose(linear.numpy(), np.concatenate([-velocity, velocity, -velocity]))
    np.testing.assert_allclose(angular.numpy(), np.tile(velocity, (3, 1)))
    ordered = np.array([[1, 0]], dtype=np.int64)
    bodies.set_velocities(linear_velocities=np.concatenate((velocity, -velocity)), indices=ordered)
    np.testing.assert_allclose(bodies.get_velocities(indices=ordered)[0].numpy(), np.concatenate((velocity, -velocity)))
    for result, width in zip(bodies.get_world_poses(indices=[]), (3, 4), strict=True):
        assert tuple(result.shape) == (0, width)
        assert result.numpy().dtype == np.float32
    for component in bodies.get_velocities(indices=[]):
        assert tuple(component.shape) == (0, 3)
    bodies.set_masses(np.array([[2.0]], dtype=np.float32), indices=[])
    np.testing.assert_array_equal(bodies.get_masses().numpy(), np.zeros((2, 1)))


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
def test_enabled_rigid_bodies(capsys: Any, context: Any, values: Any) -> None:
    """Test enabled rigid bodies.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        values: Values exercised by the test.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output = prims.get_enabled_rigid_bodies()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_rigid_bodies(values)
    output = prims.get_enabled_rigid_bodies()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
def test_enabled_gravities(capsys: Any, context: Any, values: Any) -> None:
    """Test enabled gravities.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
        values: Values exercised by the test.
    """
    prims = RigidBody.apply(context, _get_paths(context))
    # get values
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_gravities(values)
    output = prims.get_enabled_gravities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


def test_physics_apis(capsys: Any, context: Any) -> None:
    """Test physics apis.

    Args:
        capsys: Pytest output-capture fixture.
        context: Simulation context used by the test.
    """
    prims = RigidBody(context, _get_paths(context))
    prims.apply_physics_apis()
    assert all(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert all(prims.has_api("PhysxRigidBodyAPI").numpy())
    prims.remove_physics_apis()
    assert not any(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert not any(prims.has_api("PhysxRigidBodyAPI").numpy())


def test_are_of_type(context: Any) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Body", "Cube")
    context.define_prim("/World/Other", "Cube")
    paths = ["/World/Body", "/World/Other"]
    # the Rigid Body API is not applied yet
    output = RigidBody.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(2, 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([[0], [0]], dtype=np.bool_), output)
    # the constructor does not apply it, but 'apply' does
    RigidBody(context, "/World/Body")
    isaacsim_test.check_equal(np.array([[0], [0]], dtype=np.bool_), RigidBody.are_of_type(context, paths))
    RigidBody.apply(context, "/World/Body")
    isaacsim_test.check_equal(np.array([[1], [0]], dtype=np.bool_), RigidBody.are_of_type(context, paths))
    # a non-transformable prim never matches, even with the schema applied
    context.define_prim("/World/Scope", "Scope")
    Prim(context, "/World/Scope").apply_api("PhysicsRigidBodyAPI")
    isaacsim_test.check_equal(np.array([[0]], dtype=np.bool_), RigidBody.are_of_type(context, "/World/Scope"))
    # regular expressions are expanded against the context
    isaacsim_test.check_array(RigidBody.are_of_type(context, "/World/(Body|Other)"), shape=(2, 1), dtype=wp.bool)
    # non-existing prims
    with pytest.raises(RuntimeError):
        RigidBody.are_of_type(context, "/World/NonExistent")


def test_apply(context: Any) -> None:
    """Test wrapping prims without modifying them, and applying the physics APIs to them.

    Args:
        context: Simulation context used by the test.
    """
    paths = _get_paths(context)
    # the constructor only wraps existing prims, without applying any schema
    with pytest.raises(RuntimeError):
        RigidBody(context, "/World/NonExistent")
    prims = RigidBody(context, paths)
    assert not any(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert not any(prims.has_api("PhysicsMassAPI").numpy())
    # 'apply' applies the schemas and the initialization arguments, and returns a wrapper
    masses = np.arange(1, 6, dtype=np.float32).reshape(-1, 1)
    densities = np.arange(10, 15, dtype=np.float32).reshape(-1, 1)
    prims = RigidBody.apply(context, paths, masses=masses, densities=densities)
    assert isinstance(prims, RigidBody)
    assert all(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert all(prims.has_api("PhysicsMassAPI").numpy())
    assert all(prims.has_api("PhysxRigidBodyAPI").numpy())
    isaacsim_test.check_allclose(masses, prims.get_masses())
    isaacsim_test.check_allclose(densities, prims.get_densities())
    with pytest.raises(RuntimeError):
        RigidBody.apply(context, "/World/NonExistent")
    # prims are defined through isaacsim.client.prims, not through the physics wrappers
    with pytest.raises(TypeError, match="RigidBody cannot define prims: use the 'apply' method on existing prims"):
        RigidBody.define(context, "/World/New")


@pytest.mark.parametrize("wrapper_class", [Articulation, ColliderBody, RigidBody])
def test_context_none(context: Any, wrapper_class: Any) -> None:
    """Test that the physics wrappers reject a None context.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Wrapper class whose context arguments are exercised.
    """
    context.define_prim("/World/A", "Cube")
    with pytest.raises(TypeError):
        wrapper_class(None, "/World/A")
    with pytest.raises(TypeError):
        wrapper_class.apply(None, "/World/A")
    with pytest.raises(TypeError):
        wrapper_class.are_of_type(None, "/World/A")
