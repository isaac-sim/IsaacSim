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

"""Test the deprecated create-or-wrap construction semantics."""

from collections.abc import Iterator

import isaacsim.core.experimental.objects as deprecated_objects
import isaacsim.core.experimental.utils.stage as stage_utils
import numpy as np
import pytest
from isaacsim.client.stage import Stage
from isaacsim.common.exceptions import StatusError
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.core.experimental.objects import Cube, DomeLight, GroundPlane, Mesh
from isaacsim.core.experimental.prims import Prim, XformPrim


@pytest.fixture
def stage() -> Iterator[Stage]:
    """Create a blank OpenUSD stage for the test.

    Yields:
        The stage, closed after the test.
    """
    context = make_usd_context(Backend.OPENUSD)
    context.create()
    # The deprecated wrappers operate on the current stage of the deprecated stage utilities.
    stage_utils.set_default_stage_id(context.stage_id)
    stage = Stage(context)
    try:
        yield stage
    finally:
        stage.close_stage()


def test_xform_prim_creates_non_existing_prims(stage: Stage) -> None:
    """Create Xform prims at non-existing paths, and wrap existing ones.

    Args:
        stage: Stage used by the test.
    """
    created = XformPrim(["/World/A", "/World/B"])
    assert created.paths == ["/World/A", "/World/B"]
    assert created.get_type_name() == ["Xform", "Xform"]
    # The created prims are wrapped on a second construction.
    assert XformPrim("/World/.*").paths == ["/World/A", "/World/B"]


def test_xform_prim_ignores_path_resolution_argument(stage: Stage) -> None:
    """Accept the removed path-resolution argument for compatibility, always resolving the paths.

    Args:
        stage: Stage used by the test.
    """
    with pytest.warns(DeprecationWarning, match="resolve_paths"):
        prims = XformPrim("/World/Unresolved", resolve_paths=False)
    assert prims.get_type_name() == ["Xform"]


def test_object_creates_non_existing_prims_with_arguments(stage: Stage) -> None:
    """Forward the initialization arguments to ``define`` when creating prims.

    Args:
        stage: Stage used by the test.
    """
    cubes = Cube(["/World/Cube0", "/World/Cube1"], sizes=[[2.0], [3.0]], colors="red")
    assert isinstance(cubes, Cube)
    assert cubes.get_type_name() == ["Cube", "Cube"]
    assert np.allclose(cubes.get_sizes().numpy(), [[2.0], [3.0]])


def test_object_applies_arguments_to_existing_prims(stage: Stage) -> None:
    """Apply the initialization arguments through the setters when wrapping existing prims.

    Args:
        stage: Stage used by the test.
    """
    stage.define_prim("/World/Cube", "Cube")
    cubes = Cube("/World/Cube", sizes=4.0)
    assert np.allclose(cubes.get_sizes().numpy(), [[4.0]])


def test_object_ignores_creation_only_arguments_on_existing_prims(stage: Stage) -> None:
    """Ignore the arguments that only apply when creating prims.

    Args:
        stage: Stage used by the test.
    """
    Mesh("/World/Mesh", primitives="Cube")
    points = Mesh("/World/Mesh").get_points()[0].numpy()
    # Wrapping with a different primitive leaves the generated geometry untouched.
    assert np.allclose(Mesh("/World/Mesh", primitives="Sphere").get_points()[0].numpy(), points)
    GroundPlane("/World/GroundPlane", sizes=10.0)
    ground_planes = GroundPlane("/World/GroundPlane", sizes=50.0, colors="red", axes="X")
    assert np.allclose(ground_planes.planes.get_widths().numpy(), [[10.0]])


def test_mesh_keeps_experimental_specification_names(stage: Stage) -> None:
    """Forward the experimental ``*_specs`` mesh methods to the client ``*_specifications`` methods.

    Args:
        stage: Stage used by the test.
    """
    mesh = Mesh("/World/Mesh", primitives="Cube")
    mesh.set_face_specs(varying_linear_interpolations=["all"])
    mesh.set_crease_specs(
        [np.array([0, 1], dtype=np.int32)], [np.array([2], dtype=np.int32)], [np.array([1.0], dtype=np.float32)]
    )
    mesh.set_corner_specs([np.array([0], dtype=np.int32)], [np.array([2.0], dtype=np.float32)])
    mesh.set_subdivision_specs(subdivision_schemes="catmullClark", interpolate_boundaries="edgeOnly")
    # the setters write through to the client getters
    assert mesh.get_face_specifications()[2] == ["all"]
    assert np.allclose(mesh.get_crease_specifications()[0][0].numpy(), [0, 1])
    assert np.allclose(mesh.get_corner_specifications()[1][0].numpy(), [2.0])
    assert mesh.get_subdivision_specifications()[:2] == (["catmullClark"], ["edgeOnly"])
    # the getters return what the client getters return
    for name in ("face", "crease", "corner", "subdivision"):
        experimental = getattr(mesh, f"get_{name}_specs")()
        client = getattr(mesh, f"get_{name}_specifications")()
        for experimental_values, client_values in zip(experimental, client, strict=True):
            if isinstance(client_values, list) and client_values and hasattr(client_values[0], "numpy"):
                assert all(
                    np.array_equal(experimental_array.numpy(), client_array.numpy())
                    for experimental_array, client_array in zip(experimental_values, client_values, strict=True)
                )
            else:
                assert experimental_values == client_values
    assert Mesh.set_face_specs.__name__ == "set_face_specs"


def test_object_rejects_unknown_arguments(stage: Stage) -> None:
    """Reject initialization arguments the class does not support.

    Args:
        stage: Stage used by the test.
    """
    with pytest.raises(TypeError, match="radii"):
        Cube("/World/Cube", radii=1.0)


def test_object_resets_existing_transform_operations_on_request(stage: Stage) -> None:
    """Author the standard transform operations on existing prims only when requested.

    Args:
        stage: Stage used by the test.
    """
    stage.define_prim("/World/Cube", "Cube")
    # Placing a prim requires the standard transform operations, which wrapping leaves untouched by default.
    with pytest.raises(StatusError, match="canonical transform ops"):
        Cube("/World/Cube").set_local_poses(translations=[[1.0, 2.0, 3.0]])
    cubes = Cube("/World/Cube", reset_xform_op_properties=True)
    cubes.set_local_poses(translations=[[1.0, 2.0, 3.0]])
    translations, _ = cubes.get_local_poses()
    assert np.allclose(translations.numpy(), [[1.0, 2.0, 3.0]])


def test_light_applies_arguments_to_existing_prims(stage: Stage) -> None:
    """Map light initialization arguments to their setters when wrapping existing prims.

    Args:
        stage: Stage used by the test.
    """
    stage.define_prim("/World/DomeLight", "DomeLight")
    lights = DomeLight("/World/DomeLight", radii=2.0, texture_formats="latlong")
    assert np.allclose(lights.get_guide_radii().numpy(), [[2.0]])
    assert lights.get_texture_formats() == ["latlong"]


@pytest.mark.parametrize(
    "wrapper",
    [value for value in vars(deprecated_objects).values() if hasattr(value, "_create_or_wrap_setters")],
    ids=lambda value: value.__name__,
)
def test_object_setters_exist(wrapper: type) -> None:
    """Check that every setter an initialization argument maps to exists, and the argument is accepted by ``define``.

    Args:
        wrapper: Deprecated wrapper class to check.
    """
    define_docstring = wrapper.define.__doc__
    for argument, setter in wrapper._create_or_wrap_setters.items():
        assert f"{argument}:" in define_docstring
        if setter is not None:
            assert callable(getattr(wrapper, setter))


def test_are_of_type_takes_only_paths(stage: Stage) -> None:
    """Test that ``are_of_type`` keeps the deprecated paths-only signature.

    Args:
        stage: Stage used by the test.
    """
    Cube("/World/Cube")
    XformPrim("/World/Xform")
    assert Cube.are_of_type("/World/Cube").numpy().flatten().tolist() == [True]
    assert Cube.are_of_type("/World/Xform").numpy().flatten().tolist() == [False]
    assert XformPrim.are_of_type(["/World/Cube", "/World/Xform"]).numpy().flatten().tolist() == [True, True]


def test_are_of_type_decorator_is_idempotent(stage: Stage) -> None:
    """Test that a subclass of a decorated wrapper can be decorated again.

    Args:
        stage: Stage used by the test.
    """
    from isaacsim.core.experimental.prims.impl._context_arguments import preserve_context_free_statics

    @preserve_context_free_statics
    class SubCube(Cube):
        pass

    Cube("/World/Cube")
    assert SubCube.are_of_type("/World/Cube").numpy().flatten().tolist() == [True]


def test_prim_takes_no_context(stage: Stage) -> None:
    """Test that the deprecated ``Prim`` keeps the context-free constructor and ``resolve_paths``.

    Args:
        stage: Stage used by the test.
    """
    stage.define_prim("/World/A", "Xform")
    assert Prim("/World/A").paths == ["/World/A"]
    assert Prim("/World/B", resolve_paths=False).paths == ["/World/B"]
    assert Prim.resolve_paths("/World/A") == (["/World/A"], [])
    assert Prim.resolve_paths(["/World/A", "/World/B"], raise_on_mixed_paths=False) == (["/World/A"], ["/World/B"])
    assert Prim.resolve_paths(["/World/A", "/World/B"], False) == (["/World/A"], ["/World/B"])


def test_resolve_paths_takes_only_paths(stage: Stage) -> None:
    """Test that the deprecated subclasses keep the paths-only ``resolve_paths``.

    Args:
        stage: Stage used by the test.
    """
    Cube("/World/Cube")
    XformPrim("/World/Xform")
    assert XformPrim.resolve_paths("/World/Xform") == (["/World/Xform"], [])
    assert Cube.resolve_paths(["/World/Cube", "/World/Missing"], raise_on_mixed_paths=False) == (
        ["/World/Cube"],
        ["/World/Missing"],
    )
