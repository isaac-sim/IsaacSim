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

"""Test visual material behavior."""

from typing import Any

import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.materials.visual_materials import (
    OmniGlassMaterial,
    OmniPbrMaterial,
    PreviewSurfaceMaterial,
    VisualMaterial,
)
from isaacsim.common.exceptions import StatusError
from isaacsim.context.usd import Backend, StatusCode, make_usd_context

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture
from ..fixtures import get_test_materials

RESOURCE_CONTEXT = [{"usd_path": isaacsim_test.resolve_resource_path("materials.usda")}]

# Supported shader inputs: name -> (USD value type, valid range).
PREVIEW_SURFACE_INPUTS = {
    "diffuseColor": ("float3", (0.0, 1.0)),
    "emissiveColor": ("float3", (0.0, 1.0)),
    "specularColor": ("float3", (0.0, 1.0)),
    "useSpecularWorkflow": ("int", (0.0, 1.0)),
    "metallic": ("float", (0.0, 1.0)),
    "roughness": ("float", (0.0, 1.0)),
    "clearcoat": ("float", (0.0, 1.0)),
    "clearcoatRoughness": ("float", (0.0, 1.0)),
    "opacity": ("float", (0.0, 1.0)),
    "opacityThreshold": ("float", (0.0, 1.0)),
    "ior": ("float", None),
    "normal": ("float3", (-1.0, 1.0)),
    "displacement": ("float", None),
}
OMNI_PBR_INPUTS = {
    "diffuse_color_constant": ("float3", (0.0, 1.0)),
    "diffuse_texture": ("asset", None),
    "albedo_desaturation": ("float", None),
    "albedo_add": ("float", None),
    "albedo_brightness": ("float", None),
    "diffuse_tint": ("float3", (0.0, 1.0)),
    "reflection_roughness_constant": ("float", (0.0, 1.0)),
    "reflection_roughness_texture_influence": ("float", (0.0, 1.0)),
    "reflectionroughness_texture": ("asset", None),
    "metallic_constant": ("float", (0.0, 1.0)),
    "metallic_texture_influence": ("float", (0.0, 1.0)),
    "metallic_texture": ("asset", None),
    "specular_level": ("float", None),
    "enable_ORM_texture": ("bool", None),
    "ORM_texture": ("asset", None),
    "ao_to_diffuse": ("float", (0.0, 1.0)),
    "ao_texture": ("asset", None),
    "enable_emission": ("bool", None),
    "emissive_color": ("float3", (0.0, 1.0)),
    "emissive_color_texture": ("asset", None),
    "emissive_mask_texture": ("asset", None),
    "emissive_intensity": ("float", None),
    "enable_opacity": ("bool", None),
    "opacity_texture": ("asset", None),
    "opacity_constant": ("float", (0.0, 1.0)),
    "enable_opacity_texture": ("bool", None),
    "opacity_mode": ("int", None),
    "opacity_threshold": ("float", (0.0, 1.0)),
    "geometry_normal_roughness_strength": ("float", (0.0, 1.0)),
    "bump_factor": ("float", None),
    "normalmap_texture": ("asset", None),
    "detail_bump_factor": ("float", None),
    "detail_normalmap_texture": ("asset", None),
    "flip_tangent_u": ("bool", None),
    "flip_tangent_v": ("bool", None),
    "project_uvw": ("bool", None),
    "world_or_object": ("bool", None),
    "uv_space_index": ("int", (0.0, 3.0)),
    "texture_translate": ("float2", None),
    "texture_rotate": ("float", None),
    "texture_scale": ("float2", None),
    "detail_texture_translate": ("float2", None),
    "detail_texture_rotate": ("float", None),
    "detail_texture_scale": ("float2", None),
    "round_edges_radius": ("float", None),
    "round_edges_roundness": ("float", (0.0, 1.0)),
    "round_edges_across_materials": ("bool", None),
}
OMNI_GLASS_INPUTS = {
    "glass_color": ("float3", (0.0, 1.0)),
    "glass_color_texture": ("asset", None),
    "depth": ("float", (0.0, 1000.0)),
    "frosting_roughness": ("float", (0.0, 1.0)),
    "roughness_texture_influence": ("float", (0.0, 1.0)),
    "roughness_texture": ("asset", None),
    "glass_ior": ("float", None),
    "thin_walled": ("bool", None),
    "reflection_color_texture": ("asset", None),
    "reflection_color": ("float3", (0.0, 1.0)),
    "normal_map_texture": ("asset", None),
    "normal_map_strength": ("float", None),
    "geometry_normal_roughness_strength": ("float", (0.0, 1.0)),
    "flip_tangent_u": ("bool", None),
    "flip_tangent_v": ("bool", None),
    "enable_opacity": ("bool", None),
    "cutout_opacity": ("float", (0.0, 1.0)),
    "cutout_opacity_texture": ("asset", None),
    "cutout_opacity_mono_source": ("int", None),
    "opacity_threshold": ("float", (0.0, 1.0)),
    "project_uvw": ("bool", None),
    "world_or_object": ("bool", None),
    "uv_space_index": ("int", (0.0, 3.0)),
    "texture_translate": ("float2", None),
    "texture_rotate": ("float", None),
    "texture_scale": ("float2", None),
}
INPUTS = {
    PreviewSurfaceMaterial: PREVIEW_SURFACE_INPUTS,
    OmniPbrMaterial: OMNI_PBR_INPUTS,
    OmniGlassMaterial: OMNI_GLASS_INPUTS,
}
COLUMNS = {"bool": 1, "int": 1, "float": 1, "float2": 2, "float3": 3}
DTYPES = {"bool": wp.bool, "int": wp.int32, "float": wp.float32, "float2": wp.float32, "float3": wp.float32}


def _generate_values(type_name: str, value_range: tuple | None, count: int, generator: np.random.Generator) -> Any:
    if type_name == "asset":
        return [f"textures/texture_{index}.png" for index in range(count)]
    shape = (count, COLUMNS[type_name])
    if type_name == "bool":
        return generator.integers(0, 2, size=shape).astype(np.bool_)
    low, high = value_range if value_range is not None else (-10.0, 10.0)
    if type_name == "int":
        return generator.integers(int(low), int(high) + 1, size=shape).astype(np.int32)
    return generator.uniform(low, high, size=shape).astype(np.float32)


@pytest.mark.parametrize("wrapper_class", list(INPUTS))
@pytest.mark.parametrize("wrap", [True, False])
def test_input_values(context: Any, wrap: bool, wrapper_class: Any) -> None:
    """Test setting and getting every supported shader input.

    Args:
        context: Simulation context used by the test.
        wrap: Whether to wrap the defined materials through the constructor.
        wrapper_class: Visual material class under test.
    """
    materials = get_test_materials(context, wrapper_class, wrap)
    generator = np.random.default_rng(0)
    for name, (type_name, value_range) in INPUTS[wrapper_class].items():
        values = _generate_values(type_name, value_range, 5, generator)
        materials.set_input_values(name, values)
        output = materials.get_input_values(name)
        if type_name == "asset":
            isaacsim_test.check_equal(values, output)
        else:
            isaacsim_test.check_array(output, shape=(5, COLUMNS[type_name]), dtype=DTYPES[type_name])
            isaacsim_test.check_allclose(values, output)
        # set a subset of the materials
        values = _generate_values(type_name, value_range, 2, generator)
        materials.set_input_values(name, values, indices=[3, 1])
        output = materials.get_input_values(name, indices=[3, 1])
        if type_name == "asset":
            isaacsim_test.check_equal(values, output)
        else:
            isaacsim_test.check_allclose(values, output)


def test_input_values_broadcast_and_clip(context: Any) -> None:
    """Test broadcasting single values and clipping values outside the valid range.

    Args:
        context: Simulation context used by the test.
    """
    materials = OmniPbrMaterial.define(context, ["/World/A", "/World/B"])
    materials.set_input_values("diffuse_color_constant", [2.0, 0.5, -1.0])
    isaacsim_test.check_allclose(np.array([[1.0, 0.5, 0.0]] * 2), materials.get_input_values("diffuse_color_constant"))
    materials.set_input_values("uv_space_index", 7)
    isaacsim_test.check_equal(np.full((2, 1), 3, dtype=np.int32), materials.get_input_values("uv_space_index"))
    materials.set_input_values("diffuse_texture", "textures/albedo.png")
    isaacsim_test.check_equal(["textures/albedo.png"] * 2, materials.get_input_values("diffuse_texture"))


def test_input_values_errors(context: Any) -> None:
    """Test the failures of setting and getting shader inputs.

    Args:
        context: Simulation context used by the test.
    """
    materials = PreviewSurfaceMaterial.define(context, "/World/A")
    with pytest.raises(ValueError, match="Invalid input name"):
        materials.set_input_values("invalid", 1.0)
    with pytest.raises(ValueError, match="Invalid input name"):
        materials.get_input_values("invalid")
    with pytest.raises(ValueError):
        materials.set_input_values("metallic", "texture.png")
    with pytest.raises(ValueError):
        OmniPbrMaterial.define(context, "/World/B").set_input_values("diffuse_texture", 1.0)
    # inputs are not authored until they are set
    with pytest.raises(StatusError) as error:
        materials.get_input_values("metallic")
    assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details


@pytest.mark.parametrize("wrapper_class", list(INPUTS))
def test_define(context: Any, wrapper_class: Any) -> None:
    """Test defining visual materials and their shaders.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Visual material class under test.
    """
    paths = ["/World/A", "/World/B"]
    materials = wrapper_class.define(context, paths)
    shaders = materials.shaders
    assert isinstance(shaders, Prim)
    assert shaders.paths == [f"{path}/Shader" for path in paths]
    if wrapper_class is PreviewSurfaceMaterial:
        assert context.read(shaders.paths, "info:id") == ["UsdPreviewSurface"] * 2
        for output in ["outputs:surface", "outputs:displacement"]:
            assert context.get_prim_attribute_connections(paths, output) == [
                [f"{shader}.{output}"] for shader in shaders.paths
            ]
    else:
        for output in ["outputs:mdl:surface", "outputs:mdl:volume", "outputs:mdl:displacement"]:
            assert context.get_prim_attribute_connections(paths, output) == [
                [f"{shader}.outputs:out"] for shader in shaders.paths
            ]
    assert all(wrapper_class.are_of_type(context, paths).numpy())
    with pytest.raises(RuntimeError):
        wrapper_class.define(context, "/World/A")


@pytest.mark.parametrize("wrapper_class", list(INPUTS))
def test_define_not_supported(wrapper_class: Any) -> None:
    """Test that defining visual materials fails on a context without attribute connections.

    Args:
        wrapper_class: Visual material class under test.
    """
    context = make_usd_context(Backend.OVSTAGE)
    context.create()
    try:
        # the defined prims are removed on failure, so defining them again fails the same way
        for _ in range(2):
            with pytest.raises(StatusError) as error:
                wrapper_class.define(context, "/World/A")
            assert error.value.code == StatusCode.NOT_SUPPORTED
    finally:
        context.close()


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_wrap(context: Any) -> None:
    """Test wrapping existing visual materials and finding their shaders.

    Args:
        context: Simulation context used by the test.
    """
    # shader found through the surface connection
    materials = PreviewSurfaceMaterial(context, "/World/Looks/PreviewSurface")
    assert materials.shaders.paths == ["/World/Looks/PreviewSurface/PreviewShader"]
    isaacsim_test.check_allclose(np.array([[0.2, 0.3, 0.4]]), materials.get_input_values("diffuseColor"))
    # shader found through its conventional child name
    materials = PreviewSurfaceMaterial(context, "/World/Looks/Unconnected")
    assert materials.shaders.paths == ["/World/Looks/Unconnected/shader"]
    # existing inputs keep their authored type (color3f)
    materials = OmniPbrMaterial(context, "/World/Looks/OmniPBR")
    isaacsim_test.check_allclose(np.array([[0.2, 0.3, 0.4]]), materials.get_input_values("diffuse_color_constant"))
    materials.set_input_values("diffuse_color_constant", [0.5, 0.6, 0.7])
    isaacsim_test.check_allclose(np.array([[0.5, 0.6, 0.7]]), materials.get_input_values("diffuse_color_constant"))
    assert materials.get_input_values("diffuse_texture") == ["./textures/albedo.png"]
    # MDL module found through its file name in a remote source asset path
    materials = OmniGlassMaterial(context, "/World/Looks/OmniGlass")
    assert materials.shaders.paths == ["/World/Looks/OmniGlass/OmniGlass"]
    # materials of another type, or without a shader
    with pytest.raises(RuntimeError, match="is not a material of type .OmniPBR."):
        OmniPbrMaterial(context, "/World/Looks/OmniGlass")
    with pytest.raises(RuntimeError, match="has no surface shader"):
        PreviewSurfaceMaterial(context, "/World/Looks/Dangling")
    with pytest.raises(RuntimeError):
        PreviewSurfaceMaterial(context, "/World")


@pytest.mark.parametrize("context", RESOURCE_CONTEXT, indirect=True)
def test_are_of_type(context: Any) -> None:
    """Test the type checks of the visual material classes.

    Args:
        context: Simulation context used by the test.
    """
    paths = [
        "/World",
        "/World/Looks/PreviewSurface",
        "/World/Looks/Unconnected",
        "/World/Looks/OmniPBR",
        "/World/Looks/OmniGlass",
        "/World/Looks/Dangling",
        "/World/Looks/RigidBody",
    ]
    expected = {
        VisualMaterial: [False, True, True, True, True, False, False],
        PreviewSurfaceMaterial: [False, True, True, False, False, False, False],
        OmniPbrMaterial: [False, False, False, True, False, False, False],
        OmniGlassMaterial: [False, False, False, False, True, False, False],
    }
    for wrapper_class, flags in expected.items():
        output = wrapper_class.are_of_type(context, paths)
        isaacsim_test.check_array(output, shape=(len(paths), 1), dtype=wp.bool, device="cpu")
        isaacsim_test.check_equal(np.array(flags).reshape((-1, 1)), output)


def test_abstract_define(context: Any) -> None:
    """Test that the abstract base class cannot define prims.

    Args:
        context: Simulation context used by the test.
    """
    with pytest.raises(TypeError, match="VisualMaterial cannot define prims"):
        VisualMaterial.define(context, "/World/A")
    assert Prim.resolve_paths(context, "/World/A") == ([], ["/World/A"])


def test_shaders_property_is_tied_to_the_material(context: Any) -> None:
    """Test that the shader wrapper reflects the inputs set through the material wrapper.

    Args:
        context: Simulation context used by the test.
    """
    materials = OmniPbrMaterial.define(context, ["/World/A", "/World/B"])
    shaders = materials.shaders
    assert shaders.paths == ["/World/A/Shader", "/World/B/Shader"]
    materials.set_input_values("metallic_constant", np.array([[0.25]]), indices=[1])
    output = shaders.get_attribute_values("inputs:metallic_constant", indices=[1])
    isaacsim_test.check_allclose(np.array([[0.25]]), output)
