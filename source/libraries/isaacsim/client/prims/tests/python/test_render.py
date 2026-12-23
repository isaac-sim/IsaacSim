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

"""Test USD render authoring and wrapping through both simulation backends."""

from __future__ import annotations

from collections.abc import Iterator

import numpy as np
import pytest
from isaacsim.client.prims import Prim
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.fixture(params=[Backend.OPENUSD, Backend.OVSTAGE])
def render_context(request: pytest.FixtureRequest) -> Iterator[UsdContext]:
    """Create an empty context for each supported USD backend.

    Args:
        request: Parametrized fixture request.

    Yields:
        Created simulation context.
    """
    stage = make_usd_context(request.param)
    stage.create()
    try:
        yield stage
    finally:
        stage.close()


@pytest.mark.parametrize("wrapper", [RenderProduct, RenderVar])
def test_define_and_wrap(render_context: UsdContext, wrapper: type) -> None:
    """Create typed prims, wrap a regex selection, and reject invalid construction.

    Args:
        render_context: Empty stage.
        wrapper: Render wrapper under test.
    """
    paths = ["/Render/A", "/Render/B"]
    created = wrapper.define(render_context, paths)
    assert created.paths == paths
    wrapped = wrapper(render_context, "/Render/.*")
    assert wrapped.paths == paths
    np.testing.assert_array_equal(wrapper.are_of_type(render_context, paths).numpy(), [[True], [True]])
    render_context.define_prim("/Other", "Xform")
    np.testing.assert_array_equal(wrapper.are_of_type(render_context, "/Other").numpy(), [[False]])
    with pytest.raises(RuntimeError):
        wrapper(render_context, "/Other")
    with pytest.raises(RuntimeError):
        wrapper(render_context, "/Missing")
    with pytest.raises(RuntimeError):
        wrapper.define(render_context, ["/Render/New", paths[0]])
    with pytest.raises(RuntimeError):
        Prim(render_context, "/Render/New")
    with pytest.raises(TypeError):
        wrapper(None, paths)


@pytest.mark.parametrize("source_names", ["primvars:displayColor", ["LdrColor"], ["LdrColor", "DepthSD"]])
def test_define_render_var_sources(render_context: UsdContext, source_names: str | list[str]) -> None:
    """Initialize source names in order, including broadcast and arbitrary source expressions.

    Args:
        render_context: Empty stage.
        source_names: Shared or per-prim source names.
    """
    variables = RenderVar.define(render_context, ["/Vars/A", "/Vars/B"], source_names=source_names)
    expected = [source_names] * 2 if isinstance(source_names, str) else source_names * (2 // len(source_names))
    assert variables.get_source_names() == expected


@pytest.mark.parametrize(
    ("source_names", "expected"),
    [
        (["NormalSD", "LdrColor", "DepthSD"], [["NormalSD", "LdrColor", "DepthSD"]] * 2),
        ([["DepthSD", "LdrColor"]], [["DepthSD", "LdrColor"]] * 2),
        ([["LdrColor", "DepthSD"], ["NormalSD"]], [["LdrColor", "DepthSD"], ["NormalSD"]]),
        ([[], ["LdrColor"]], [[], ["LdrColor"]]),
        ([], [[], []]),
        ([[]], [[], []]),
    ],
)
def test_define_product_sources(
    render_context: UsdContext, source_names: list[str] | list[list[str]], expected: list[list[str]]
) -> None:
    """Create separate child RenderVars for each product and preserve their source order.

    Args:
        render_context: Empty stage.
        source_names: Shared or per-product source names.
        expected: Expected source names for each product.
    """
    paths = ["/Render/A", "/Render/B"]
    products = RenderProduct.define(render_context, paths, source_names=source_names)
    targets = [[f"{path}/{name}" for name in names] for path, names in zip(paths, expected, strict=True)]
    assert products.get_ordered_var_paths() == targets
    assert [set(children) for children in products.get_children()] == [set(children) for children in targets]
    for names, children in zip(expected, targets, strict=True):
        if children:
            variables = RenderVar(render_context, children)
            assert variables.get_source_names() == names
    assert RenderProduct(render_context, paths).get_ordered_var_paths() == targets


@pytest.mark.parametrize("source_names", [["LdrColor", "LdrColor"], ["bad/name"], [""], [["A"], ["B"], ["C"]]])
def test_define_product_sources_reject_invalid_batches(
    render_context: UsdContext, source_names: list[str] | list[list[str]]
) -> None:
    """Reject invalid names and counts before defining any selected product.

    Args:
        render_context: Empty stage.
        source_names: Invalid shared or per-product names.
    """
    paths = ["/Render/A", "/Render/B"]
    with pytest.raises(ValueError):
        RenderProduct.define(render_context, paths, source_names=source_names)
    for path in paths:
        with pytest.raises(RuntimeError):
            RenderProduct(render_context, path)


@pytest.mark.parametrize("paths", [["/A", "/A"], ["/A", "/A/Color"], ["/A", "/A/Color/Product"]])
def test_define_product_sources_reject_overlapping_paths(render_context: UsdContext, paths: list[str]) -> None:
    """Reject product paths that would collide with the generated children.

    Args:
        render_context: Empty stage.
        paths: Product paths that overlap generated children or repeat.
    """
    with pytest.raises(ValueError):
        RenderProduct.define(render_context, paths, source_names=["Color"])
    with pytest.raises(RuntimeError):
        RenderProduct(render_context, "/A")


@pytest.mark.parametrize("source_names", [[], ["A", "B", "C"]])
def test_define_render_var_sources_reject_invalid_counts(render_context: UsdContext, source_names: list[str]) -> None:
    """Reject source count mismatches before defining RenderVars.

    Args:
        render_context: Empty stage.
        source_names: Invalid number of source names.
    """
    with pytest.raises(ValueError):
        RenderVar.define(render_context, ["/Vars/A", "/Vars/B"], source_names=source_names)
    with pytest.raises(RuntimeError):
        RenderVar(render_context, "/Vars/A")


def test_render_var_attributes(render_context: UsdContext) -> None:
    """Broadcast and index all variable fields.

    Args:
        render_context: Empty stage.
    """
    variables = RenderVar.define(render_context, ["/Vars/Color", "/Vars/Depth"])
    variables.set_source_names(["LdrColor", "Depth"])
    variables.set_data_types("color3f")
    variables.set_data_types("float", indices=np.array([1]))
    assert variables.get_data_types() == ["color3f", "float"]
    variables.set_source_types(["primvar"])
    assert variables.get_source_types() == ["primvar", "primvar"]
    assert variables.get_source_names(indices=np.array([1, 0])) == ["Depth", "LdrColor"]
    wrapped = RenderVar(render_context, variables.paths)
    assert wrapped.get_source_names() == ["LdrColor", "Depth"]
    assert wrapped.get_data_types() == ["color3f", "float"]
    with pytest.raises(ValueError):
        variables.set_source_names(["a", "b", "c"])
    assert variables.get_source_names() == ["LdrColor", "Depth"]
    # descriptive keyword names
    variables.set_data_types(data_types="float", indices=np.array([0]))
    variables.set_source_names(source_names="Depth", indices=np.array([0]))
    variables.set_source_types(source_types="raw")
    assert variables.get_data_types() == ["float", "float"]
    assert variables.get_source_names() == ["Depth", "Depth"]
    assert variables.get_source_types() == ["raw", "raw"]


@pytest.mark.parametrize(
    ("setter", "attribute"),
    [
        ("set_data_types", "dataType"),
        ("set_source_names", "sourceName"),
        ("set_source_types", "sourceType"),
    ],
)
def test_render_var_counts_validated_before_authoring(render_context: UsdContext, setter: str, attribute: str) -> None:
    """Reject a wrong number of values before creating the attribute.

    Args:
        render_context: Empty stage.
        setter: Name of the string setter under test.
        attribute: USD attribute written by the setter.
    """
    variables = RenderVar.define(render_context, ["/Vars/Color", "/Vars/Depth"])
    with pytest.raises(ValueError):
        getattr(variables, setter)(["a", "b", "c"])
    if render_context.backend == Backend.OPENUSD:
        assert attribute not in render_context.export_to_string()


@pytest.mark.parametrize(
    ("setter", "attribute"),
    [
        ("set_product_names", "productName"),
        ("set_product_types", "productType"),
        ("set_aspect_ratio_conform_policies", "aspectRatioConformPolicy"),
    ],
)
def test_render_product_counts_validated_before_authoring(
    render_context: UsdContext, setter: str, attribute: str
) -> None:
    """Reject a wrong number of values before creating the attribute.

    Args:
        render_context: Empty stage.
        setter: Name of the string setter under test.
        attribute: USD attribute written by the setter.
    """
    products = RenderProduct.define(render_context, ["/Render/A", "/Render/B"])
    with pytest.raises(ValueError):
        getattr(products, setter)(["a", "b", "c"])
    if render_context.backend == Backend.OPENUSD:
        assert attribute not in render_context.export_to_string()


def test_render_product_attributes(render_context: UsdContext) -> None:
    """Author numeric and text fields with selection and broadcasting.

    Args:
        render_context: Empty stage.
    """
    products = RenderProduct.define(render_context, ["/Render/A", "/Render/B"])
    # USD order is width, height; use non-square resolutions to catch swapped components.
    products.set_resolutions(np.array([1024, 768]))
    products.set_resolutions(np.array([640, 480]), indices=np.array([1]))
    np.testing.assert_array_equal(products.get_resolutions().numpy(), [[1024, 768], [640, 480]])
    assert products.get_resolutions().numpy().dtype == np.int32
    products.set_resolutions(np.array([[800, 600], [320, 240]]))
    np.testing.assert_array_equal(products.get_resolutions(indices=np.array([1, 0])).numpy(), [[320, 240], [800, 600]])
    products.set_pixel_aspect_ratios(np.array(1.5))
    np.testing.assert_array_equal(products.get_pixel_aspect_ratios().numpy(), [[1.5], [1.5]])
    products.set_data_windows_ndc(np.array([0.1, 0.2, 0.8, 0.9]))
    np.testing.assert_allclose(products.get_data_windows_ndc().numpy(), [[0.1, 0.2, 0.8, 0.9]] * 2)
    products.set_disabled_depth_of_field(np.array(True))
    products.set_disabled_motion_blur(np.array([[True], [False]]))
    np.testing.assert_array_equal(products.get_disabled_depth_of_field().numpy(), [[True], [True]])
    np.testing.assert_array_equal(products.get_disabled_motion_blur().numpy(), [[True], [False]])
    products.set_product_names(["color.exr", "depth.exr"])
    products.set_product_types("raster")
    products.set_product_types("deepRaster", indices=np.array([1]))
    products.set_aspect_ratio_conform_policies("cropAperture")
    assert products.get_product_names() == ["color.exr", "depth.exr"]
    assert products.get_product_types() == ["raster", "deepRaster"]
    assert products.get_aspect_ratio_conform_policies() == ["cropAperture", "cropAperture"]
    # a wrong number of strings names the argument
    with pytest.raises(ValueError, match="'product_names'"):
        products.set_product_names(["a.exr", "b.exr", "c.exr"])
    for resolution in ([0, 10], [-1, 10], [1.5, 10], [2**31, 10], [np.nan, 10]):
        with pytest.raises(ValueError):
            products.set_resolutions(np.array(resolution))
    for ratio in (0, -1, np.inf, np.nan):
        with pytest.raises(ValueError, match="'pixel_aspect_ratios'"):
            products.set_pixel_aspect_ratios(np.array(ratio))
    np.testing.assert_array_equal(products.get_resolutions().numpy(), [[800, 600], [320, 240]])
    # descriptive keyword names
    products.set_resolutions(resolutions=np.array([64, 48]))
    products.set_pixel_aspect_ratios(pixel_aspect_ratios=np.array(1.0))
    products.set_aspect_ratio_conform_policies(policies="expandAperture")
    products.set_data_windows_ndc(data_windows=np.array([0.0, 0.0, 1.0, 1.0]))
    products.set_disabled_depth_of_field(disabled=np.array(False))
    products.set_disabled_motion_blur(disabled=np.array(False))
    products.set_product_names(product_names="out.exr")
    products.set_product_types(product_types="raster")
    np.testing.assert_array_equal(products.get_resolutions().numpy(), [[64, 48]] * 2)
    assert products.get_aspect_ratio_conform_policies() == ["expandAperture"] * 2
    assert products.get_product_names() == ["out.exr"] * 2


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_imported_schema_defaults(backend: Backend) -> None:
    """Read backend-provided defaults from a scene authored in USD.

    Args:
        backend: Backend that loads the USD scene.
    """
    context = make_usd_context(backend)
    context.create_from_string(SIMULATION_STAGE_HEADER + """    def RenderProduct "A" {}
    def RenderProduct "B" {}
    def RenderVar "Color" {}
    def RenderVar "Depth" {}
    """)
    try:
        products = RenderProduct(context, ["/A", "/B"])
        variables = RenderVar(context, ["/Color", "/Depth"])
        assert products.get_product_types() == ["raster", "raster"]
        assert products.get_product_names() == ["", ""]
        assert products.get_aspect_ratio_conform_policies() == ["expandAperture", "expandAperture"]
        np.testing.assert_array_equal(products.get_resolutions().numpy(), [[2048, 1080], [2048, 1080]])
        np.testing.assert_array_equal(products.get_pixel_aspect_ratios().numpy(), [[1.0], [1.0]])
        np.testing.assert_array_equal(products.get_data_windows_ndc().numpy(), [[0, 0, 1, 1], [0, 0, 1, 1]])
        assert variables.get_data_types() == ["color3f", "color3f"]
        assert variables.get_source_names() == ["", ""]
        assert variables.get_source_types() == ["raw", "raw"]
        products.set_resolutions(np.array([640, 480]), indices=np.array([1]))
        np.testing.assert_array_equal(
            products.get_resolutions(indices=np.array([1, 0])).numpy(), [[640, 480], [2048, 1080]]
        )
        variables.set_data_types("float", indices=np.array([1]))
        assert variables.get_data_types(indices=np.array([1, 0])) == ["float", "color3f"]
    finally:
        context.close()


def test_native_ovstage_missing_values() -> None:
    """Propagate missing attributes when prims are defined directly in OVStage."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create()
    try:
        product = RenderProduct.define(context, "/Product")
        variable = RenderVar.define(context, "/Var")
        for getter in (product.get_resolutions, variable.get_data_types):
            with pytest.raises(StatusError) as error:
                getter()
            assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    finally:
        context.close()


def test_pixel_aspect_ratios_validate_stored_values(render_context: UsdContext) -> None:
    """Reject float32 underflow and overflow before changing any selected product.

    Args:
        render_context: Empty stage.
    """
    products = RenderProduct.define(render_context, ["/Render/A", "/Render/B"])
    values = np.array([[np.finfo(np.float32).smallest_subnormal], [1.5]], dtype=np.float64)
    products.set_pixel_aspect_ratios(values)
    expected = values.astype(np.float32)
    np.testing.assert_array_equal(products.get_pixel_aspect_ratios().numpy(), expected)
    for invalid in (1e-100, 1e100):
        with pytest.raises(ValueError):
            products.set_pixel_aspect_ratios(np.array([[2.0], [invalid]], dtype=np.float64))
        np.testing.assert_array_equal(products.get_pixel_aspect_ratios().numpy(), expected)


def test_product_relationships(render_context: UsdContext) -> None:
    """Preserve ordering, broadcast targets, and clear only selected relationships.

    Args:
        render_context: Empty stage.
    """
    products = RenderProduct.define(render_context, ["/Render/A", "/Render/B", "/Render/C"])
    assert products.get_camera_paths() == ["", "", ""]
    assert products.get_ordered_var_paths() == [[], [], []]
    products.set_camera_paths("/Camera")
    products.set_ordered_var_paths([["/Vars/Color", "/Vars/Depth"]])
    assert products.get_camera_paths() == ["/Camera"] * 3
    assert products.get_ordered_var_paths() == [["/Vars/Color", "/Vars/Depth"]] * 3
    products.set_camera_paths(["/CameraB", ""], indices=np.array([2, 0]))
    products.set_ordered_var_paths([["/Vars/Depth"], []], indices=np.array([2, 0]))
    assert products.get_camera_paths() == ["", "/Camera", "/CameraB"]
    assert products.get_ordered_var_paths() == [[], ["/Vars/Color", "/Vars/Depth"], ["/Vars/Depth"]]
    products.set_ordered_var_paths([[]])
    assert products.get_ordered_var_paths() == [[], [], []]
    # descriptive keyword names
    products.set_camera_paths(camera_paths="/CameraC", indices=np.array([0]))
    products.set_ordered_var_paths(var_paths=[["/Vars/Color"]], indices=np.array([0]))
    assert products.get_camera_paths(indices=np.array([0])) == ["/CameraC"]
    assert products.get_ordered_var_paths(indices=np.array([0])) == [["/Vars/Color"]]
    products.set_ordered_var_paths([[]])
    with pytest.raises(ValueError):
        products.set_camera_paths(["/A", "/B"])
    with pytest.raises(ValueError):
        products.set_ordered_var_paths([["/A"], ["/B"]])
    products.set_relationship_targets("camera", [["/A", "/B"]], indices=np.array([1]))
    with pytest.raises(RuntimeError):
        products.get_camera_paths()


def test_wrap_existing_preserves_authored_data() -> None:
    """Wrapping and reading leave USDA contents unchanged."""
    context = make_usd_context(Backend.OPENUSD)
    context.create_from_string(SIMULATION_STAGE_HEADER + """    def Camera "Camera" {}
    def RenderVar "Color" {
        string sourceName = "LdrColor"
        token dataType = "color4f"
    }
    def RenderProduct "Product" {
        rel camera = </Camera>
        rel orderedVars = [</Color>]
        int2 resolution = (1920, 1080)
        custom string rendererSpecific = "keep"
    }
    """)
    try:
        before = context.export_to_string()
        product = RenderProduct(context, "/Product")
        variable = RenderVar(context, "/Color")
        assert product.get_camera_paths() == ["/Camera"]
        assert product.get_ordered_var_paths() == [["/Color"]]
        np.testing.assert_array_equal(product.get_resolutions().numpy(), [[1920, 1080]])
        assert variable.get_source_names() == ["LdrColor"]
        assert variable.get_source_types() == ["raw"]
        assert variable.get_data_types() == ["color4f"]
        assert context.export_to_string() == before
        product.set_camera_paths("")
        assert product.get_camera_paths() == [""]
        assert product.get_attribute_values("rendererSpecific") == ["keep"]
    finally:
        context.close()


@pytest.mark.parametrize("source_names", [None, ["LdrColor", "DepthSD"]])
def test_product_publication_defaults(render_context: UsdContext, source_names: list[str] | None) -> None:
    """Apply publication defaults to products without applying them to child variables.

    Args:
        render_context: Empty stage.
        source_names: Optional child variable sources.
    """
    products = RenderProduct.define(render_context, ["/A", "/B"], source_names=source_names)
    np.testing.assert_array_equal(products.has_api("IsaacSensorPublicationAPI").numpy(), [[True], [True]])
    if render_context.backend == Backend.OPENUSD:
        np.testing.assert_array_equal(products.get_attribute_values("isaac:sensor:enabled").numpy(), [[True], [True]])
    else:
        with pytest.raises(StatusError) as error:
            products.get_attribute_values("isaac:sensor:enabled")
        assert error.value.code == StatusCode.INVALID_ARGUMENT and "absent" in error.value.details
    products.set_publication(provider="full.rtx", enabled=False, indices=np.array([0]))
    products.set_publication(provider="lite.gl", host=1, enabled=True, indices=np.array([1]))
    np.testing.assert_array_equal(products.get_attribute_values("isaac:sensor:enabled").numpy(), [[False], [True]])
    assert products.get_attribute_values("isaac:sensor:provider") == ["full.rtx", "lite.gl"]
    np.testing.assert_array_equal(
        products.get_attribute_values("isaac:sensor:host", indices=np.array([1])).numpy().reshape(-1), [1]
    )
    if source_names:
        assert not RenderVar(render_context, "/A/LdrColor").has_api("IsaacSensorPublicationAPI").numpy().any()


@pytest.mark.parametrize(
    ("schemas", "expected"),
    [
        (None, ["IsaacSensorPublicationAPI"]),
        ([], []),
        (["CollectionAPI:selection"], ["CollectionAPI:selection"]),
        (
            ["IsaacSensorPublicationAPI", "CollectionAPI:selection"],
            ["IsaacSensorPublicationAPI", "CollectionAPI:selection"],
        ),
    ],
)
def test_product_explicit_schemas(render_context: UsdContext, schemas: list[str] | None, expected: list[str]) -> None:
    """Replace the default schema list, including an empty opt-out list.

    Args:
        render_context: Empty stage.
        schemas: Requested schema list.
        expected: Applied schemas on each product.
    """
    products = RenderProduct.define(render_context, ["/A", "/B"], applied_schemas=schemas)
    for schema in ["IsaacSensorPublicationAPI", "CollectionAPI:selection"]:
        name, _, instance = schema.partition(":")
        np.testing.assert_array_equal(
            products.has_api(name, instance_name=instance or None).numpy(), [[schema in expected]] * 2
        )
    assert RenderProduct(render_context, products.paths).get_applied_schemas() == products.get_applied_schemas()


def test_product_unknown_schema_fails() -> None:
    """Report an OpenUSD schema rejection instead of silently returning a product."""
    context = make_usd_context(Backend.OPENUSD)
    context.create()
    try:
        with pytest.raises(StatusError):
            RenderProduct.define(context, "/Invalid", applied_schemas=["NonexistentSensorAPI"])
        # the defined products are removed, so that the definition can be retried
        assert Prim.resolve_paths(context, "/Invalid") == ([], ["/Invalid"])
        RenderProduct.define(context, "/Invalid", applied_schemas=[])
    finally:
        context.close()


@pytest.mark.parametrize("render_context", [Backend.OPENUSD], indirect=True)
def test_product_refused_schema_removes_products(render_context: UsdContext) -> None:
    """Remove the defined products, with their child RenderVars, when a schema is refused.

    Only OpenUSD refuses an unknown API schema; OVStage authors any schema token.

    Args:
        render_context: Empty stage.
    """
    with pytest.raises((StatusError, RuntimeError)):
        RenderProduct.define(
            render_context, ["/A", "/B"], source_names=["LdrColor"], applied_schemas=["NonexistentSensorAPI"]
        )
    assert Prim.resolve_paths(render_context, ["/A", "/B"], raise_on_mixed_paths=False) == ([], ["/A", "/B"])


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_product_import_publication_schema(backend: Backend) -> None:
    """Import schema defaults and authored values without a Python schema registration call.

    Args:
        backend: USD backend under test.
    """
    context = make_usd_context(backend)
    context.create_from_string(
        SIMULATION_STAGE_HEADER + """def RenderProduct "Default" (prepend apiSchemas = ["IsaacSensorPublicationAPI"]) {}
def RenderProduct "Disabled" (prepend apiSchemas = ["IsaacSensorPublicationAPI"]) {
    bool isaac:sensor:enabled = false
    token isaac:sensor:provider = "lite.gl"
}
def RenderProduct "Plain" {}
"""
    )
    try:
        products = RenderProduct(context, ["/Default", "/Disabled"])
        np.testing.assert_array_equal(products.has_api("IsaacSensorPublicationAPI").numpy(), [[True], [True]])
        np.testing.assert_array_equal(products.get_attribute_values("isaac:sensor:enabled").numpy(), [[True], [False]])
        assert RenderProduct(context, "/Disabled").get_attribute_values("isaac:sensor:provider") == ["lite.gl"]
        assert not RenderProduct(context, "/Plain").has_api("IsaacSensorPublicationAPI").numpy().any()
    finally:
        context.close()
