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

"""Test xform behavior."""

import subprocess
import sys
from collections.abc import Callable
from typing import Any

import hypothesis
import hypothesis.extra.numpy
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Camera, Prim, Xform
from isaacsim.client.prims.composites import GroundPlane
from isaacsim.client.prims.lights import SphereLight
from isaacsim.client.prims.meshes import Mesh
from isaacsim.context.usd import UsdContext

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from .fixtures import get_test_prims

"""
Utility functions.
"""


def _get_prims(context: UsdContext, populate: bool) -> Xform:
    prims = get_test_prims(context, Xform, "Xform", populate)
    # wrapping does not author transform ops, so populated prims get the ones that 'define' authors
    if populate:
        prims.reset_xform_op_properties()
    return prims


def _normalize_quaternions(quats: np.ndarray) -> np.ndarray:
    """Normalize (N, 4) ``xyzw`` quaternion array, mirroring ``GfQuat::GetNormalized()``.

    The norm is computed in float64 because squaring small float32 values underflows into the
    subnormal range and destroys precision. Rows shorter than ``GF_MIN_VECTOR_LENGTH`` become
    identity, which is what USD does.

    Args:
        quats: Quats values in ``xyzw`` order.

    Returns:
        The resulting value.
    """
    quats = quats.astype(np.float64)
    norms = np.linalg.norm(quats, axis=-1, keepdims=True)
    degenerate = norms < 1e-10  # GF_MIN_VECTOR_LENGTH
    normalized = quats / np.where(degenerate, 1.0, norms)
    identity = np.zeros_like(normalized)
    identity[:, 3] = 1.0  # the real part is the last component in xyzw order
    return np.where(degenerate, identity, normalized).astype(np.float32)


def _to_wxyz(quats: np.ndarray) -> np.ndarray:
    """Reorder an (N, 4) quaternion array from ``xyzw`` to ``wxyz``.

    The result is made contiguous because the reordered array is otherwise rejected when passed
    to a binding expecting an ``Array``.

    Args:
        quats: Quats values in ``xyzw`` order.

    Returns:
        The resulting value.
    """
    return np.ascontiguousarray(quats[:, [3, 0, 1, 2]])


"""
Test cases.
"""


@hypothesis.given(
    positions=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 3), elements=isaacsim_test.finite_float_elements()
    ),
    orientations=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 4), elements=isaacsim_test.finite_float_elements(min_value=0.0, max_value=1.0)
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_world_poses(context: UsdContext, populate: bool, positions: Any, orientations: Any) -> None:
    """Test world poses.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        positions: Positions values.
        orientations: Orientations values.
    """
    orientations = _normalize_quaternions(orientations)
    prims = _get_prims(context, populate)
    # initial get
    output_positions, output_orientations = prims.get_world_poses()
    isaacsim_test.check_array(output_positions, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_array(output_orientations, shape=(5, 4), dtype=wp.float64)
    # round-trip
    prims.set_world_poses(positions, orientations)
    output_positions, output_orientations = prims.get_world_poses()
    isaacsim_test.check_array(output_positions, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_array(output_orientations, shape=(5, 4), dtype=wp.float64)
    isaacsim_test.check_allclose(positions, output_positions)
    isaacsim_test.check_allclose(orientations, output_orientations)


@hypothesis.given(
    translations=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 3), elements=isaacsim_test.finite_float_elements()
    ),
    orientations=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 4), elements=isaacsim_test.finite_float_elements(min_value=0.0, max_value=1.0)
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_local_poses(context: UsdContext, populate: bool, translations: Any, orientations: Any) -> None:
    """Test local poses.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        translations: Translations values.
        orientations: Orientations values.
    """
    orientations = _normalize_quaternions(orientations)
    prims = _get_prims(context, populate)
    # initial get
    output_translations, output_orientations = prims.get_local_poses()
    isaacsim_test.check_array(output_translations, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_array(output_orientations, shape=(5, 4), dtype=wp.float64)
    # round-trip
    prims.set_local_poses(translations, orientations)
    output_translations, output_orientations = prims.get_local_poses()
    isaacsim_test.check_array(output_translations, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_array(output_orientations, shape=(5, 4), dtype=wp.float64)
    isaacsim_test.check_allclose(translations, output_translations)
    isaacsim_test.check_allclose(orientations, output_orientations)


@hypothesis.given(
    orientations=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 4), elements=isaacsim_test.finite_float_elements(min_value=0.0, max_value=1.0)
    ),
)
@pytest.mark.parametrize("method", ["world", "local"])
def test_poses_rotation_format(context: UsdContext, method: Any, orientations: Any) -> None:
    """Test that the ``rotation_format`` argument selects the quaternion component order.

    Args:
        context: Simulation context used by the test.
        method: Whether to exercise the world-frame or the local-frame pose methods.
        orientations: Orientations values, in ``xyzw`` order.
    """
    orientations = _normalize_quaternions(orientations)
    prims = _get_prims(context, populate=False)
    setter = prims.set_world_poses if method == "world" else prims.set_local_poses
    getter = prims.get_world_poses if method == "world" else prims.get_local_poses
    # the default is xyzw, so an omitted argument matches an explicit one
    setter(None, orientations)
    isaacsim_test.check_allclose(orientations, getter()[1])
    isaacsim_test.check_allclose(orientations, getter(rotation_format="xyzw")[1])
    # reading the same pose as wxyz reorders the components
    isaacsim_test.check_allclose(_to_wxyz(orientations), getter(rotation_format="wxyz")[1])
    # writing as wxyz round-trips, and agrees with an xyzw read of the same pose
    setter(None, _to_wxyz(orientations), rotation_format="wxyz")
    isaacsim_test.check_allclose(_to_wxyz(orientations), getter(rotation_format="wxyz")[1])
    isaacsim_test.check_allclose(orientations, getter()[1])
    # unsupported formats are rejected on both the read and the write path
    for rotation_format in ["XYZW", "wxzy", ""]:
        with pytest.raises(ValueError):
            getter(rotation_format=rotation_format)
        with pytest.raises(ValueError):
            setter(None, orientations, rotation_format=rotation_format)


@hypothesis.given(
    scales=hypothesis.extra.numpy.arrays(
        dtype=np.float32, shape=(5, 3), elements=isaacsim_test.finite_float_elements(min_value=0.001)
    ),
)
@pytest.mark.parametrize("populate", [True, False])
def test_local_scales(context: UsdContext, populate: bool, scales: Any) -> None:
    """Test local scales.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        scales: Scales values.
    """
    prims = _get_prims(context, populate)
    # initial get
    output = prims.get_local_scales()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float64)
    # round-trip
    prims.set_local_scales(scales)
    output = prims.get_local_scales()
    isaacsim_test.check_array(output, shape=(5, 3), dtype=wp.float64)
    isaacsim_test.check_allclose(scales, output)


@hypothesis.given(
    values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(5, 1)),
)
@pytest.mark.parametrize("populate", [True, False])
def test_visibilities(context: UsdContext, populate: bool, values: Any) -> None:
    """Test visibilities.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        values: Values exercised by the test.
    """
    prims = _get_prims(context, populate)
    # initial get
    output = prims.get_visibilities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    # round-trip
    prims.set_visibilities(values)
    output = prims.get_visibilities()
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


def test_are_of_type(context: UsdContext) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    type_names = ["Xform", "Cube", "Scope"]
    for index, type_name in enumerate(type_names):
        context.define_prim(f"/World/Prim{index}", type_name)
    paths = [f"/World/Prim{index}" for index in range(len(type_names))]
    # boolean flags are reported per prim, in the order the paths were given
    output = Xform.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(len(type_names), 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([1, 1, 0], dtype=np.bool_).reshape(-1, 1), output)
    # regular expressions are expanded against the context
    isaacsim_test.check_array(Xform.are_of_type(context, "/World/Prim.*"), shape=(len(type_names), 1), dtype=wp.bool)
    # non-existing prims
    with pytest.raises(RuntimeError):
        Xform.are_of_type(context, "/World/NonExistent")


def test_define(context: UsdContext) -> None:
    """Test defining new prims, and wrapping existing prims only.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(5)]
    # the constructor only wraps existing prims
    with pytest.raises(RuntimeError):
        Xform(context, paths)
    # non-existing paths are defined, with their transform ops authored, and wrapped
    prims = Xform.define(context, paths)
    assert isinstance(prims, Xform)
    isaacsim_test.check_equal(paths, prims.paths)
    isaacsim_test.check_equal(["Xform"] * 5, prims.get_type_name())
    isaacsim_test.check_allclose(np.zeros((5, 3)), prims.get_attribute_values("xformOp:translate"))
    isaacsim_test.check_allclose(np.ones((5, 3)), prims.get_local_scales())
    # existing prims can be wrapped, but not defined again, even when mixed with non-existing paths
    isaacsim_test.check_equal(paths, Xform(context, "/World/Prim.*").paths)
    with pytest.raises(RuntimeError):
        Xform.define(context, paths[0])
    with pytest.raises(RuntimeError):
        Xform.define(context, [paths[0], "/World/New"])
    with pytest.raises(RuntimeError):
        Xform.define(context, "/World/Prim.*")
    with pytest.raises(RuntimeError):
        Xform(context, "/World/New")
    # existing prims that are not transformable are not wrapped
    context.define_prim("/World/Scope", "Scope")
    with pytest.raises(RuntimeError):
        Xform(context, "/World/Scope")


def test_bind_materials(context: UsdContext) -> None:
    """Test binding materials of each purpose, with broadcasting and indices, and rejecting invalid arguments.

    Args:
        context: Simulation context used by the test.
    """
    prims = _get_prims(context, populate=True)
    material_paths = [f"/World/Looks/Material{index}" for index in range(5)]
    for path in material_paths:
        context.define_prim(path, "Material")
    material = Prim(context, material_paths[0])
    unbound = [""] * 5
    # invalid arguments are rejected without authoring
    for purpose in ["", "All", "preview", "full"]:
        with pytest.raises(ValueError):
            prims.bind_materials(material, purpose=purpose)
        with pytest.raises(ValueError):
            prims.get_bound_materials(purpose=purpose)
    with pytest.raises(ValueError):  # neither one material nor one per selected prim
        prims.bind_materials(Prim(context, material_paths[:2]))
    with pytest.raises(ValueError):  # not a USD Material
        prims.bind_materials(Prim(context, "/World/Prim0"))
    with pytest.raises(IndexError):
        prims.bind_materials(material, indices=[7])
    with pytest.raises(ValueError):  # binding strength flags that are not boolean
        prims.bind_materials(material, weaker_than_descendants=np.array([0, 1]))
    with pytest.raises(ValueError):  # neither one binding strength flag nor one per selected prim
        prims.bind_materials(material, weaker_than_descendants=np.array([[True], [False]]))
    isaacsim_test.check_equal(np.zeros((5, 1), dtype=np.bool_), prims.has_api("MaterialBindingAPI"))
    assert prims.get_bound_materials() == unbound
    assert prims.get_bound_materials(purpose="physics") == unbound
    # one material is broadcast, and purposes are bound independently
    prims.bind_materials(material)
    isaacsim_test.check_equal(np.ones((5, 1), dtype=np.bool_), prims.has_api("MaterialBindingAPI"))
    assert prims.get_relationship_targets("material:binding") == [[material_paths[0]]] * 5
    assert prims.get_bound_materials() == [material_paths[0]] * 5
    assert prims.get_bound_materials(purpose="physics") == unbound
    # one material per prim
    prims.bind_materials(Prim(context, material_paths), purpose="physics")
    assert prims.get_relationship_targets("material:binding:physics") == [[path] for path in material_paths]
    assert prims.get_bound_materials(purpose="physics") == material_paths
    # indices
    prims.bind_materials(Prim(context, [material_paths[4], material_paths[3]]), indices=[1, 2])
    assert prims.get_bound_materials(indices=[1, 2]) == [material_paths[4], material_paths[3]]
    # binding strength: one flag for every selected prim, or one per selected prim
    prims.bind_materials(material, weaker_than_descendants=False)
    assert prims.get_property_metadata("material:binding", "bindMaterialAs") == ["strongerThanDescendants"] * 5
    prims.bind_materials(material, weaker_than_descendants=np.array([[True], [False]]), indices=[3, 1])
    assert prims.get_property_metadata("material:binding", "bindMaterialAs", indices=[1, 3]) == [
        "strongerThanDescendants",
        "weakerThanDescendants",
    ]
    # restore the indexed bindings replaced above
    prims.bind_materials(Prim(context, [material_paths[4], material_paths[3]]), indices=[1, 2])
    assert (
        prims.get_bound_materials()
        == [material_paths[0], material_paths[4], material_paths[3]] + [material_paths[0]] * 2
    )


@pytest.mark.parametrize("populate", [True, False])
def test_empty_selection(context: UsdContext, populate: bool) -> None:
    """Test that the transform getters read no rows and the setters write nothing for an empty selection.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
    """
    prims = _get_prims(context, populate)
    prims.set_local_poses(translations=[[1.0, 2.0, 3.0]])
    prims.set_local_scales([[2.0, 2.0, 2.0]])
    expected_translations, expected_orientations = prims.get_local_poses()
    expected_positions, _ = prims.get_world_poses()
    expected_scales = prims.get_local_scales()
    # getters read no rows
    positions, orientations = prims.get_world_poses(indices=[])
    isaacsim_test.check_array(positions, shape=(0, 3))
    isaacsim_test.check_array(orientations, shape=(0, 4))
    translations, orientations = prims.get_local_poses(indices=[], rotation_format="wxyz")
    isaacsim_test.check_array(translations, shape=(0, 3))
    isaacsim_test.check_array(orientations, shape=(0, 4))
    isaacsim_test.check_array(prims.get_local_scales(indices=[]), shape=(0, 3))
    isaacsim_test.check_array(prims.get_visibilities(indices=[]), shape=(0, 1), dtype=wp.bool)
    # setters write nothing, whatever the values
    prims.set_world_poses(positions=[[9.0, 9.0, 9.0]], orientations=[[0.0, 0.0, 1.0, 0.0]], indices=[])
    prims.set_local_poses(translations=[[9.0, 9.0, 9.0]] * 2, indices=[])
    prims.set_local_scales([[9.0, 9.0, 9.0]] * 2, indices=[])
    prims.set_visibilities([False], indices=[])
    isaacsim_test.check_allclose(expected_translations, prims.get_local_poses()[0])
    isaacsim_test.check_allclose(expected_orientations, prims.get_local_poses()[1])
    isaacsim_test.check_allclose(expected_positions, prims.get_world_poses()[0])
    isaacsim_test.check_allclose(expected_scales, prims.get_local_scales())
    isaacsim_test.check_equal(np.ones((5, 1), dtype=np.bool_), prims.get_visibilities())
    # the arguments are still checked
    with pytest.raises(ValueError):
        prims.set_world_poses(indices=[])
    with pytest.raises(ValueError):
        prims.get_world_poses(indices=[], rotation_format="zyxw")


@pytest.mark.parametrize(
    "make_prims, method, names",
    [
        (lambda context: Xform.define(context, "/World/Prim"), "set_world_poses", "'positions' and 'orientations'"),
        (lambda context: Xform.define(context, "/World/Prim"), "set_local_poses", "'translations' and 'orientations'"),
        (
            lambda context: Camera.define(context, "/World/Prim"),
            "set_apertures",
            "'horizontal_apertures' and 'vertical_apertures'",
        ),
        (
            lambda context: Camera.define(context, "/World/Prim"),
            "set_aperture_offsets",
            "'horizontal_offsets' and 'vertical_offsets'",
        ),
        (lambda context: Camera.define(context, "/World/Prim"), "set_clipping_ranges", "'near_distances'"),
        (lambda context: Camera.define(context, "/World/Prim"), "set_shutter_times", "'open_times' and 'close_times'"),
        (lambda context: SphereLight.define(context, "/World/Prim"), "set_multipliers", "'diffuse_multipliers'"),
        (lambda context: Mesh.define(context, "/World/Prim"), "set_face_specifications", "'vertex_indices'"),
        (
            lambda context: Mesh.define(context, "/World/Prim"),
            "set_subdivision_specifications",
            "'subdivision_schemes'",
        ),
        (lambda context: GroundPlane.define(context, "/World/Prim"), "set_offsets", "'contact_offsets'"),
    ],
)
def test_setters_require_an_optional_argument(
    context: UsdContext, make_prims: Callable[[UsdContext], Prim], method: str, names: str
) -> None:
    """Test that the setters whose arguments are all optional reject a call without any of them.

    Args:
        context: Simulation context used by the test.
        make_prims: Factory of the wrapper under test.
        method: Name of the setter under test.
        names: Names of the optional arguments, as the error message quotes them.
    """
    prims = make_prims(context)
    with pytest.raises(ValueError, match=names):
        getattr(prims, method)()


_PRIM_WRITES_DURING_MULTI_ARRAY_WRITES = """
import threading
import numpy as np
from isaacsim.client.prims import Xform
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend
from isaacsim_test import SIMULATION_STAGE_HEADER

context = LocalContext()
context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "B"\\n{\\n}\\n')
context.finalize()
other = make_local_context(context.stage_id, Backend.OVSTAGE)
# Enough writes that the stage drops earlier arrays while it is authored.
ROUNDS = 2000


def write_multi_arrays():
    for value in range(ROUNDS):
        other.write("/B", "multi", (np.full((1, 3), value, np.float32), np.full((1, 2), value, np.float32)))


def set_visibilities():
    prims = Xform(context, "/B")
    for index in range(ROUNDS):
        prims.set_visibilities([index % 2 == 0])


threads = [threading.Thread(target=write_multi_arrays), threading.Thread(target=set_visibilities)]
for thread in threads:
    thread.start()
for thread in threads:
    thread.join()
print("completed")
"""


def test_prim_writes_do_not_deadlock_with_multi_array_writes() -> None:
    """Verify a prim write and another context's multi-array writes on one stage both finish.

    The prim write keeps the interpreter lock while it waits for the stage's authoring, and the other writes drop
    earlier Python-owned arrays, whose release needs that lock. A deadlock would hold the lock, so the threads run in
    a child interpreter that the test times out.
    """
    try:
        result = subprocess.run(
            [sys.executable, "-c", _PRIM_WRITES_DURING_MULTI_ARRAY_WRITES],
            capture_output=True,
            text=True,
            timeout=30,
            check=False,
        )
    except subprocess.TimeoutExpired:
        pytest.fail("a prim write and multi-array writes on one stage deadlocked")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "completed" in result.stdout
