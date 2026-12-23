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

"""Test ground plane behavior."""

import itertools
from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.meshes import Mesh
from isaacsim.client.prims.shapes import Plane
from isaacsim.client.stage import Stage
from isaacsim.context.usd import UsdContext

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

N = 5

# Orientations (quaternion xyzw) that map the mesh +Z normal onto each supported axis.
AXIS_ORIENTATIONS = {
    "X": [0.0, 0.70710678, 0.0, 0.70710678],
    "Y": [-0.70710678, 0.0, 0.0, 0.70710678],
    "Z": [0.0, 0.0, 0.0, 1.0],
}

"""
Utility functions.
"""

_group_counter = itertools.count()


def _get_new_paths() -> list[str]:
    """Get paths to prims that do not exist yet.

    Each call returns a fresh group of paths, since the context fixture is shared across the
    examples generated for a single test case, and ``define`` only accepts nonexistent paths.

    Returns:
        The resulting value.
    """
    group = next(_group_counter)
    return [f"/World/Group{group}/Prim{i}" for i in range(N)]


def _match_quaternion_sign(reference: Any, quats: Any) -> Any:
    """Flip quaternions (per row) whose sign is the antipodal equivalent of the reference.

    Quaternions ``q`` and ``-q`` represent the same rotation, so a plain element-wise
    comparison against a reference orientation is only valid once signs are aligned.

    Args:
        reference: Reference quaternions, shape ``(N, 4)``.
        quats: Quaternions to align to the reference sign, shape ``(N, 4)``.

    Returns:
        The resulting value.
    """
    signs = np.sign(np.sum(np.asarray(reference) * np.asarray(quats), axis=-1, keepdims=True))
    signs[signs == 0] = 1.0
    return np.asarray(quats) * signs


def _get_prims(context: UsdContext, populate: bool) -> GroundPlane:
    """Get a wrapper over new ground planes.

    When populating, the ground planes are authored on the stage beforehand and wrapped through the
    constructor. Otherwise, they are defined through ``GroundPlane.define``. The children of the
    populated prims are intentionally not named ``Plane`` and ``Mesh``, since ground planes authored
    by other tools are matched by USD type rather than by name.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.

    Returns:
        The wrapper over the ground planes.
    """
    paths = _get_new_paths()
    if not populate:
        return GroundPlane.define(context, paths)
    for path in paths:
        context.define_prim(path, "Xform")
        context.define_prim(f"{path}/Collision", "Plane")
        context.define_prim(f"{path}/Render", "Mesh")
    return GroundPlane(context, paths)


"""
Test cases.
"""


@pytest.mark.parametrize("populate", [True, False])
def test_composite_structure(context: UsdContext, populate: bool) -> None:
    """Test composite structure.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    assert len(prims.paths) == N
    isaacsim_test.check_equal(prims.get_type_name(), ["Xform"] * N)
    # children wrappers
    assert isinstance(prims.planes, Plane)
    assert isinstance(prims.meshes, Mesh)
    isaacsim_test.check_equal(prims.planes.get_type_name(), ["Plane"] * N)
    isaacsim_test.check_equal(prims.meshes.get_type_name(), ["Mesh"] * N)
    # children are wrapped in the order of the ground planes
    for path, plane_path, mesh_path in zip(prims.paths, prims.planes.paths, prims.meshes.paths, strict=True):
        assert plane_path.startswith(f"{path}/")
        assert mesh_path.startswith(f"{path}/")


def test_wrap_missing_children(context: UsdContext) -> None:
    """Test wrapping prims without the required children.

    Args:
        context: Simulation context used by the test.
    """
    # a prim without the composite structure is not a ground plane, as a prim of the wrong type is not
    # single child
    context.define_prim("/World/OneChild", "Xform")
    context.define_prim("/World/OneChild/Collision", "Plane")
    with pytest.raises(RuntimeError, match="/World/OneChild"):
        GroundPlane(context, "/World/OneChild")
    # two children, no Mesh
    context.define_prim("/World/NoMesh", "Xform")
    context.define_prim("/World/NoMesh/Collision", "Plane")
    context.define_prim("/World/NoMesh/Other", "Cube")
    with pytest.raises(RuntimeError, match="No Mesh child"):
        GroundPlane(context, "/World/NoMesh")
    # two children, no Plane
    context.define_prim("/World/NoPlane", "Xform")
    context.define_prim("/World/NoPlane/Render", "Mesh")
    context.define_prim("/World/NoPlane/Other", "Cube")
    with pytest.raises(RuntimeError, match="No Plane child"):
        GroundPlane(context, "/World/NoPlane")


def test_define(context: UsdContext) -> None:
    """Test defining new ground planes, and wrapping existing ground planes only.

    Args:
        context: Simulation context used by the test.
    """
    paths = _get_new_paths()
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        GroundPlane(context, paths)
    # non-existing paths are defined as Xform prims, with Plane and Mesh children, and wrapped
    prims = GroundPlane.define(context, paths)
    assert isinstance(prims, GroundPlane)
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["Xform"] * N, prims.get_type_name())
    isaacsim_test.check_equal(["Plane"] * N, prims.planes.get_type_name())
    isaacsim_test.check_equal(["Mesh"] * N, prims.meshes.get_type_name())
    # existing ground planes can be wrapped, but not defined again
    isaacsim_test.check_equal(paths, GroundPlane(context, paths).paths)
    with pytest.raises(RuntimeError):
        GroundPlane.define(context, paths[0])


def test_define_invalid_axes(context: UsdContext) -> None:
    """Test that an invalid axis is rejected before any prim is defined.

    Args:
        context: Simulation context used by the test.
    """
    paths = _get_new_paths()
    with pytest.raises(ValueError):
        GroundPlane.define(context, paths, axes="W")
    with pytest.raises(ValueError):
        GroundPlane.define(context, paths, axes=["X", "Y", "Z", "XY", "Z"])
    with pytest.raises(ValueError, match="'axes'"):
        GroundPlane.define(context, paths, axes=["X", "Y"])
    # the stage is left untouched, so the same paths can still be defined, with case-insensitive axes
    prims = GroundPlane.define(context, paths, axes="x")
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["X"] * N, prims.planes.get_axes())


# The first example pays for the one-time initialization of the transform path, which exceeds the default deadline.
@hypothesis.settings(deadline=None)
@hypothesis.given(
    positions=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 3), elements=isaacsim_test.finite_float_elements(min_value=-1e3, max_value=1e3)
    ),
    translations=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 3), elements=isaacsim_test.finite_float_elements(min_value=-1e3, max_value=1e3)
    ),
)
def test_define_poses(context: UsdContext, positions: Any, translations: Any) -> None:
    """Test that defined ground planes have their transform ops authored, so their poses round-trip.

    Args:
        context: Simulation context used by the test.
        positions: World positions values.
        translations: Local translations values.
    """
    prims = GroundPlane.define(context, _get_new_paths())
    orientations = np.tile(AXIS_ORIENTATIONS["X"], (N, 1)).astype(np.float32)
    # world poses
    prims.set_world_poses(positions, orientations)
    output_positions, output_orientations = prims.get_world_poses()
    isaacsim_test.check_allclose(positions, output_positions, atol=1e-3)
    isaacsim_test.check_allclose(orientations, _match_quaternion_sign(orientations, output_orientations))
    # local poses
    prims.set_local_poses(translations, orientations)
    output_translations, output_orientations = prims.get_local_poses()
    isaacsim_test.check_allclose(translations, output_translations, atol=1e-3)
    isaacsim_test.check_allclose(orientations, _match_quaternion_sign(orientations, output_orientations))


@hypothesis.given(
    sizes=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 1), elements=isaacsim_test.finite_float_elements(min_value=0.001, max_value=1000.0)
    ),
    axes=hypothesis.strategies.lists(hypothesis.strategies.sampled_from(["X", "Y", "Z"]), min_size=N, max_size=N),
    colors=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 3), elements=isaacsim_test.finite_float_elements(min_value=0.0, max_value=1.0)
    ),
)
def test_creation(context: UsdContext, sizes: Any, axes: Any, colors: Any) -> None:
    """Test creation.

    Args:
        context: Simulation context used by the test.
        sizes: Sizes values.
        axes: Axes values.
        colors: Colors values.
    """
    # default values: size 100.0 (full extent, in stage units) and stage up-axis
    prims = _get_prims(context, populate=False)
    isaacsim_test.check_allclose(np.full((N, 1), 100.0), prims.planes.get_widths())
    isaacsim_test.check_allclose(np.full((N, 1), 100.0), prims.planes.get_lengths())
    isaacsim_test.check_equal(prims.planes.get_axes(), [Stage(context).get_up_axis()] * N)
    # the Plane children drive collision only, so they are authored as guides
    isaacsim_test.check_equal(prims.planes.get_attribute_values("purpose"), ["guide"] * N)
    assert all(prims.planes.has_api("PhysicsCollisionAPI").numpy())
    # given values
    prims = GroundPlane.define(context, _get_new_paths(), sizes=sizes, axes=axes, colors=colors)
    isaacsim_test.check_allclose(sizes, prims.planes.get_widths())
    isaacsim_test.check_allclose(sizes, prims.planes.get_lengths())
    isaacsim_test.check_allclose(np.tile(sizes, (1, 3)), prims.meshes.get_local_scales())
    isaacsim_test.check_equal(prims.planes.get_axes(), axes)
    expected_orientations = np.array([AXIS_ORIENTATIONS[axis] for axis in axes], dtype=np.float32)
    actual_orientations = prims.meshes.get_local_poses()[1]
    isaacsim_test.check_allclose(
        expected_orientations, _match_quaternion_sign(expected_orientations, actual_orientations)
    )
    # single axis and color token, applied to all the ground planes
    prims = GroundPlane.define(context, _get_new_paths(), axes="Y", colors="red")
    isaacsim_test.check_equal(prims.planes.get_axes(), ["Y"] * N)
    expected_y_orientations = np.tile(AXIS_ORIENTATIONS["Y"], (N, 1))
    actual_y_orientations = prims.meshes.get_local_poses()[1]
    isaacsim_test.check_allclose(
        expected_y_orientations, _match_quaternion_sign(expected_y_orientations, actual_y_orientations)
    )
    # unsupported axis
    with pytest.raises(ValueError):
        GroundPlane.define(context, _get_new_paths(), axes="W")


@hypothesis.given(
    contact_offsets=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 1), elements=isaacsim_test.finite_float_elements()
    ),
    rest_offsets=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(N, 1), elements=isaacsim_test.finite_float_elements()
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_offsets(context: UsdContext, populate: bool, contact_offsets: Any, rest_offsets: Any) -> None:
    """Test offsets.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        contact_offsets: Contact offsets values.
        rest_offsets: Rest offsets values.
    """
    prims = _get_prims(context, populate)
    # get values
    output_contact_offsets, output_rest_offsets = prims.get_offsets()
    isaacsim_test.check_array(output_contact_offsets, shape=(N, 1), dtype=wp.float32)
    isaacsim_test.check_array(output_rest_offsets, shape=(N, 1), dtype=wp.float32)
    # round-trip values
    prims.set_offsets(contact_offsets, rest_offsets)
    output_contact_offsets, output_rest_offsets = prims.get_offsets()
    isaacsim_test.check_array(output_contact_offsets, shape=(N, 1), dtype=wp.float32)
    isaacsim_test.check_array(output_rest_offsets, shape=(N, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(contact_offsets, output_contact_offsets)
    isaacsim_test.check_allclose(rest_offsets, output_rest_offsets)


@hypothesis.given(
    radii=hypothesis.extra.numpy.arrays(dtype=np.float32, shape=(N, 1), elements=isaacsim_test.finite_float_elements()),
)
@pytest.mark.parametrize("minimum", [True, False])
@pytest.mark.parametrize("populate", [True, False])
def test_torsional_patch_radii(context: UsdContext, populate: bool, minimum: bool, radii: np.ndarray) -> None:
    """Test torsional patch radii.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        minimum: Whether to process the minimum torsional patch radii.
        radii: Radii values.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_torsional_patch_radii(minimum=minimum)
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.float32)
    # round-trip values
    prims.set_torsional_patch_radii(radii, minimum=minimum)
    output = prims.get_torsional_patch_radii(minimum=minimum)
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(radii, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(N, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_enabled_collisions(context: UsdContext, populate: bool, values: Any) -> None:
    """Test enabled collisions.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # get values
    output = prims.get_enabled_collisions()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_collisions(values)
    output = prims.get_enabled_collisions()
    isaacsim_test.check_array(output, shape=(N, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


def test_offsets_validation_and_indices(context: UsdContext) -> None:
    """Test that offsets require a value and can address a subset of the ground planes.

    Args:
        context: Simulation context used by the test.
    """
    prims = _get_prims(context, populate=True)
    with pytest.raises(ValueError, match="'contact_offsets' and 'rest_offsets'"):
        prims.set_offsets()
    indices = np.array([1, 3])
    original_contact_offsets, original_rest_offsets = prims.get_offsets()
    prims.set_offsets(np.array([[0.05]], dtype=np.float32), np.array([[0.01]], dtype=np.float32), indices=indices)
    contact_offsets, rest_offsets = prims.get_offsets(indices=indices)
    isaacsim_test.check_array(contact_offsets, shape=(2, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(np.full((2, 1), 0.05, dtype=np.float32), contact_offsets)
    isaacsim_test.check_allclose(np.full((2, 1), 0.01, dtype=np.float32), rest_offsets)
    # the unselected ground planes are left untouched
    contact_offsets, rest_offsets = prims.get_offsets(indices=np.array([0, 2, 4]))
    isaacsim_test.check_allclose(original_contact_offsets.numpy()[[0, 2, 4]], contact_offsets)
    isaacsim_test.check_allclose(original_rest_offsets.numpy()[[0, 2, 4]], rest_offsets)


@pytest.mark.parametrize("populate", [True, False])
def test_enabled_collisions_indices(context: UsdContext, populate: bool) -> None:
    """Test that collision can be toggled for a subset of the ground planes.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    # disabling collision where it was never authored (populated prims) must not author it
    prims.set_enabled_collisions(np.array([[False]]), indices=np.array([0, 2]))
    expected = np.array([[populate is False]] * N)
    expected[[0, 2]] = False
    isaacsim_test.check_equal(expected, prims.get_enabled_collisions())
    # enabling a subset leaves the others as they are
    prims.set_enabled_collisions(np.array([[True]]), indices=np.array([1, 3]))
    expected[[1, 3]] = True
    isaacsim_test.check_equal(expected, prims.get_enabled_collisions())
    isaacsim_test.check_equal(expected[[1, 3]], prims.get_enabled_collisions(indices=np.array([1, 3])))
    # per-index values
    prims.set_enabled_collisions(np.array([[False], [True]]), indices=np.array([1, 4]))
    expected[1], expected[4] = False, True
    isaacsim_test.check_equal(expected, prims.get_enabled_collisions())


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    # a ground plane is identified by its composite structure (Plane + Mesh children), not by a schema
    ground_plane_path = _get_new_paths()[0]
    GroundPlane.define(context, ground_plane_path)
    # a plain Xform has no children, and an Xform with unrelated children does not match either
    context.define_prim("/World/Empty", "Xform")
    context.define_prim("/World/Wrong", "Xform")
    context.define_prim("/World/Wrong/A", "Cube")
    context.define_prim("/World/Wrong/B", "Cube")
    # the same composite structure under a non-transformable prim does not match
    context.define_prim("/World/Scope", "Scope")
    context.define_prim("/World/Scope/P", "Plane")
    context.define_prim("/World/Scope/M", "Mesh")
    paths = [ground_plane_path, "/World/Empty", "/World/Wrong", "/World/Scope"]

    output = GroundPlane.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(4, 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([[1], [0], [0], [0]], dtype=np.bool_), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(GroundPlane.are_of_type(context, "/World/(Empty|Wrong)"), shape=(2, 1), dtype=wp.bool)
    # non-existing prims
    with pytest.raises(RuntimeError):
        GroundPlane.are_of_type(context, "/World/NonExistent")
