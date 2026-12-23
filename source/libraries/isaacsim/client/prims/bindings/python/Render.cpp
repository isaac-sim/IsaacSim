// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "isaacsim/client/prims/Prim.hpp"
#include "isaacsim/client/prims/render/RenderProduct.hpp"
#include "isaacsim/client/prims/render/RenderVar.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

void bindRenderVar(nb::module_& m)
{
    nb::class_<render::RenderVar, Prim>(m, "RenderVar",
                                        R"doc(Wrap existing USD RenderVar prims.

Wrapping does not change their authored properties.

Args:
    context: Simulation data context retained by the wrapper.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    TypeError: If the context is None.
    RuntimeError: If a path is missing or has the wrong schema type.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.render import RenderVar

    >>> created = RenderVar.define(context, ["/Vars/Color", "/Vars/Depth"])
    >>> variables = RenderVar(context, created.paths)
    >>> variables.paths
    ['/Vars/Color', '/Vars/Depth']
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &render::RenderVar::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("source_names") = nb::none(),
                    R"doc(Define new RenderVars and optionally initialize their source names.

Args:
    context: Simulation data context retained by the wrapper.
    paths: One or more literal paths to new prims.
    source_names: Optional source names, one per prim. A string or one-element list broadcasts.

Returns:
    Wrapper over the defined prims.

Raises:
    RuntimeError: If a path is invalid or already exists.
    ValueError: If the source name count does not match the prim count and is not one.

Example:

.. code-block:: python

    >>> variables = RenderVar.define(
    ...     context, ["/Vars/Albedo", "/Vars/Distance"], source_names=["LdrColor", "DepthSD"]
    ... )
    >>> variables.get_source_names()
    ['LdrColor', 'DepthSD']
    >>> shared = RenderVar.define(context, ["/Vars/Left", "/Vars/Right"], source_names="LdrColor")
    >>> shared.get_source_names()
    ['LdrColor', 'LdrColor']
)doc")
        .def_static("are_of_type", &render::RenderVar::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify RenderVar prims.

Args:
    context: Simulation data context retained by the wrapper.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.

Example:

.. code-block:: python

    >>> RenderVar.are_of_type(context, variables.paths).numpy().tolist()
    [[True], [True]]
)doc")
        .def("set_data_types", &render::RenderVar::setDataTypes, nb::arg("data_types"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set data types.

Args:
    data_types: Render variable data type tokens, such as color3f or float. A single value broadcasts to all
        selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``data_types`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_data_types(["color3f", "float"])
    >>> variables.get_data_types()
    ['color3f', 'float']
)doc")
        .def("get_data_types", &render::RenderVar::getDataTypes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get data types.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Render variable data type tokens, such as color3f or float. One value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_data_types(["color3f", "float"])
    >>> variables.get_data_types(indices=[1])
    ['float']
)doc")
        .def("set_source_names", &render::RenderVar::setSourceNames, nb::arg("source_names"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set source names.

Args:
    source_names: Renderer source names or expressions. A single value broadcasts to all selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``source_names`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_source_names(["LdrColor", "DepthSD"])
    >>> variables.get_source_names()
    ['LdrColor', 'DepthSD']
)doc")
        .def("get_source_names", &render::RenderVar::getSourceNames, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get source names.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Renderer source names or expressions. One value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_source_names(["LdrColor", "DepthSD"])
    >>> variables.get_source_names(indices=[1])
    ['DepthSD']
)doc")
        .def("set_source_types", &render::RenderVar::setSourceTypes, nb::arg("source_types"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set source types.

Args:
    source_types: Source interpretation tokens, such as raw, primvar, lpe, or intrinsic. A single value broadcasts
        to all selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``source_types`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_source_types("raw")
    >>> variables.get_source_types()
    ['raw', 'raw']
)doc")
        .def("get_source_types", &render::RenderVar::getSourceTypes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get source types.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Source interpretation tokens, such as raw, primvar, lpe, or intrinsic. One value per selected prim.

Example:

.. code-block:: python

    >>> variables.set_source_types("raw")
    >>> variables.get_source_types(indices=[1])
    ['raw']
)doc");
}

void bindRenderProduct(nb::module_& m)
{
    nb::class_<render::RenderProduct, Prim>(m, "RenderProduct",
                                            R"doc(Wrap existing USD RenderProduct prims.

Wrapping does not change their authored properties.

Args:
    context: Simulation data context retained by the wrapper.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    TypeError: If the context is None.
    RuntimeError: If a path is missing or has the wrong schema type.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.render import RenderProduct

    >>> created = RenderProduct.define(context, ["/Render/A", "/Render/B"])
    >>> products = RenderProduct(context, created.paths)
    >>> products.paths
    ['/Render/A', '/Render/B']
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &render::RenderProduct::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("source_names") = nb::none(), nb::arg("applied_schemas") = nb::none(),
                    R"doc(Define new RenderProducts and optionally create child RenderVars.

Args:
    context: Simulation data context retained by the wrapper.
    paths: One or more literal paths to new prims.
    source_names: Optional RenderVar source names. A flat list applies to every product;
        nested lists supply one list per product, or one list to broadcast. Names must be unique
        valid child prim names within each product. An empty list creates no RenderVars.
        Each child is named after its source, and orderedVars follows the supplied order.
    applied_schemas: API schemas to apply to every product. None applies IsaacSensorPublicationAPI.
        An empty list applies no API schemas. An explicit list replaces the default.
        Use SchemaName:instance for a multiple-apply schema. Child RenderVars do not receive these schemas.

Returns:
    Wrapper over the defined prims.

Raises:
    RuntimeError: If a path is invalid, already exists, or a requested schema cannot be applied.
    isaacsim.common.exceptions.StatusError: If the context fails to define prims or apply schemas.
    ValueError: If source names or their batch size are invalid.

Example:

.. code-block:: python

    >>> products = RenderProduct.define(context, ["/Render/L", "/Render/R"], source_names=["LdrColor", "DepthSD"])
    >>> products.get_ordered_var_paths()
    [['/Render/L/LdrColor', '/Render/L/DepthSD'], ['/Render/R/LdrColor', '/Render/R/DepthSD']]
    >>> different = RenderProduct.define(context, ["/Render/C", "/Render/D"], source_names=[["LdrColor"], ["NormalSD"]])
    >>> different.get_ordered_var_paths()
    [['/Render/C/LdrColor'], ['/Render/D/NormalSD']]
    >>> empty = RenderProduct.define(context, "/Render/Empty")
    >>> empty.get_ordered_var_paths()
    [[]]
    >>> products.has_api("IsaacSensorPublicationAPI").numpy().tolist()
    [[True], [True]]
    >>> plain = RenderProduct.define(context, "/Render/Plain", applied_schemas=[])
    >>> plain.has_api("IsaacSensorPublicationAPI").numpy().tolist()
    [[False]]
)doc")
        .def_static("are_of_type", &render::RenderProduct::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify RenderProduct prims.

Args:
    context: Simulation data context retained by the wrapper.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.

Example:

.. code-block:: python

    >>> RenderProduct.are_of_type(context, products.paths).numpy().tolist()
    [[True], [True]]
)doc")
        .def("set_product_names", &render::RenderProduct::setProductNames, nb::arg("product_names"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set product names.

Args:
    product_names: Output product names, passed unchanged to the renderer. A single value broadcasts to all
        selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``product_names`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> products.set_product_names(["left.png", "right.png"])
    >>> products.get_product_names()
    ['left.png', 'right.png']
)doc")
        .def("get_product_names", &render::RenderProduct::getProductNames, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get product names.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Output product names, passed unchanged to the renderer. One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_product_names("right.png", indices=[1])
    >>> products.get_product_names(indices=[1])
    ['right.png']
)doc")
        .def("set_product_types", &render::RenderProduct::setProductTypes, nb::arg("product_types"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set product types.

Args:
    product_types: Product type tokens, such as raster or deepRaster. A single value broadcasts to all selected
        prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``product_types`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> products.set_product_types("raster")
    >>> products.get_product_types()
    ['raster', 'raster']
)doc")
        .def("get_product_types", &render::RenderProduct::getProductTypes, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get product types.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Product type tokens, such as raster or deepRaster. One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_product_types("raster", indices=[1])
    >>> products.get_product_types(indices=[1])
    ['raster']
)doc")
        .def("set_resolutions", &render::RenderProduct::setResolutions, nb::arg("resolutions"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set resolutions.

Args:
    resolutions: Pixel resolutions in USD order (width, height), shape (N, 2). A single value broadcasts to all selected
        prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If a component is not a positive integer that fits in 32 bits.

Example:

.. code-block:: python

    >>> products.set_resolutions([[640, 480], [1280, 720]])
    >>> products.get_resolutions().numpy().tolist()
    [[640, 480], [1280, 720]]
)doc")
        .def("get_resolutions", &render::RenderProduct::getResolutions, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get resolutions.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Pixel resolutions in USD order (width, height), shape (N, 2). One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_resolutions([[1280, 720]], indices=[1])
    >>> products.get_resolutions(indices=[1]).numpy().tolist()
    [[1280, 720]]
)doc")
        .def("set_pixel_aspect_ratios", &render::RenderProduct::setPixelAspectRatios, nb::arg("pixel_aspect_ratios"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set pixel aspect ratios.

Args:
    pixel_aspect_ratios: Pixel width divided by pixel height, shape (N, 1). A single value broadcasts to all
        selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If a value is not finite or not positive.

Example:

.. code-block:: python

    >>> products.set_pixel_aspect_ratios([[1.0], [2.0]])
    >>> products.get_pixel_aspect_ratios().numpy().tolist()
    [[1.0], [2.0]]
)doc")
        .def("get_pixel_aspect_ratios", &render::RenderProduct::getPixelAspectRatios, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get pixel aspect ratios.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Pixel width divided by pixel height, shape (N, 1). One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_pixel_aspect_ratios([[2.0]], indices=[1])
    >>> products.get_pixel_aspect_ratios(indices=[1]).numpy().tolist()
    [[2.0]]
)doc")
        .def("set_aspect_ratio_conform_policies", &render::RenderProduct::setAspectRatioConformPolicies,
             nb::arg("policies"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set aspect ratio conform policies.

Args:
    policies: Camera aperture fitting policy tokens. A single value broadcasts to all selected prims.
    indices: Optional indices selecting the prims to update.

Raises:
    ValueError: If ``policies`` is a list holding neither one value nor one value per selected prim.

Example:

.. code-block:: python

    >>> products.set_aspect_ratio_conform_policies("expandAperture")
    >>> products.get_aspect_ratio_conform_policies()
    ['expandAperture', 'expandAperture']
)doc")
        .def("get_aspect_ratio_conform_policies", &render::RenderProduct::getAspectRatioConformPolicies, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get aspect ratio conform policies.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Camera aperture fitting policy tokens. One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_aspect_ratio_conform_policies("expandAperture", indices=[1])
    >>> products.get_aspect_ratio_conform_policies(indices=[1])
    ['expandAperture']
)doc")
        .def("set_data_windows_ndc", &render::RenderProduct::setDataWindowsNdc, nb::arg("data_windows"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set data windows in normalized device coordinates (NDC).

Args:
    data_windows: Normalized render windows (xmin, ymin, xmax, ymax), shape (N, 4). A single value broadcasts to all
        selected prims.
    indices: Optional indices selecting the prims to update.

Example:

.. code-block:: python

    >>> products.set_data_windows_ndc([[0.0, 0.0, 1.0, 1.0]])
    >>> products.get_data_windows_ndc().numpy().tolist()
    [[0.0, 0.0, 1.0, 1.0], [0.0, 0.0, 1.0, 1.0]]
)doc")
        .def("get_data_windows_ndc", &render::RenderProduct::getDataWindowsNdc, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get data windows in normalized device coordinates (NDC).

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Normalized render windows (xmin, ymin, xmax, ymax), shape (N, 4). One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_data_windows_ndc([[0.0, 0.0, 1.0, 1.0]], indices=[1])
    >>> products.get_data_windows_ndc(indices=[1]).numpy().tolist()
    [[0.0, 0.0, 1.0, 1.0]]
)doc")
        .def("set_disabled_depth_of_field", &render::RenderProduct::setDisabledDepthOfField, nb::arg("disabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set disabled depth of field.

Args:
    disabled: Flags that disable depth of field, shape (N, 1). A single value broadcasts to all selected prims.
    indices: Optional indices selecting the prims to update.

Example:

.. code-block:: python

    >>> products.set_disabled_depth_of_field([[True], [False]])
    >>> products.get_disabled_depth_of_field().numpy().astype(bool).tolist()
    [[True], [False]]
)doc")
        .def("get_disabled_depth_of_field", &render::RenderProduct::getDisabledDepthOfField, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get disabled depth of field.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Flags that disable depth of field, shape (N, 1). One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_disabled_depth_of_field([[False]], indices=[1])
    >>> products.get_disabled_depth_of_field(indices=[1]).numpy().astype(bool).tolist()
    [[False]]
)doc")
        .def("set_disabled_motion_blur", &render::RenderProduct::setDisabledMotionBlur, nb::arg("disabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set disabled motion blur.

Args:
    disabled: Flags that disable motion blur, shape (N, 1). A single value broadcasts to all selected prims.
    indices: Optional indices selecting the prims to update.

Example:

.. code-block:: python

    >>> products.set_disabled_motion_blur([[True]])
    >>> products.get_disabled_motion_blur().numpy().astype(bool).tolist()
    [[True], [True]]
)doc")
        .def("get_disabled_motion_blur", &render::RenderProduct::getDisabledMotionBlur, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get disabled motion blur.

Args:
    indices: Optional indices selecting the prims to read.

Returns:
    Flags that disable motion blur, shape (N, 1). One value per selected prim.

Example:

.. code-block:: python

    >>> products.set_disabled_motion_blur([[True]], indices=[1])
    >>> products.get_disabled_motion_blur(indices=[1]).numpy().astype(bool).tolist()
    [[True]]
)doc")
        .def("set_camera_paths", &render::RenderProduct::setCameraPaths, nb::arg("camera_paths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set camera targets.

Args:
    camera_paths: One absolute camera prim path per selected product, or one string to broadcast.
        Empty strings clear the relationship. Target prims may be defined later.
    indices: Optional prim indices.

Raises:
    ValueError: If ``camera_paths`` is an empty list, or its length is neither one nor the number of selected products.

Example:

.. code-block:: python

    >>> products.set_camera_paths(["/Cameras/Left", "/Cameras/Right"])
    >>> products.get_camera_paths()
    ['/Cameras/Left', '/Cameras/Right']
)doc")
        .def("get_camera_paths", &render::RenderProduct::getCameraPaths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the camera targets of the selected products.

Args:
    indices: Optional prim indices.

Returns:
    One camera prim path per selected product, or an empty string where the relationship has no target.

Raises:
    RuntimeError: If a camera relationship has more than one target.

Example:

.. code-block:: python

    >>> products.set_camera_paths("/Cameras/Right", indices=[1])
    >>> products.get_camera_paths(indices=[1])
    ['/Cameras/Right']
)doc")
        .def("set_ordered_var_paths", &render::RenderProduct::setOrderedVarPaths, nb::arg("var_paths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Replace ordered render variable targets.

Args:
    var_paths: One list of absolute RenderVar prim paths per selected product. A single list broadcasts;
        an empty inner list clears targets. Target prims may be defined later.
    indices: Optional prim indices.

Raises:
    ValueError: If the number of lists is neither one nor the number of selected products.

Example:

.. code-block:: python

    >>> products.set_ordered_var_paths([["/Vars/Color", "/Vars/Depth"]])
    >>> products.get_ordered_var_paths()
    [['/Vars/Color', '/Vars/Depth'], ['/Vars/Color', '/Vars/Depth']]
)doc")
        .def("get_ordered_var_paths", &render::RenderProduct::getOrderedVarPaths, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the ordered RenderVar targets of the selected products.

Args:
    indices: Optional prim indices.

Returns:
    One ordered list of RenderVar target paths per selected product.

Example:

.. code-block:: python

    >>> products.set_ordered_var_paths([["/Vars/Color", "/Vars/Depth"]], indices=[1])
    >>> products.get_ordered_var_paths(indices=[1])
    [['/Vars/Color', '/Vars/Depth']]
)doc")
        .def("set_publication", &render::RenderProduct::setPublication, nb::kw_only(), nb::arg("provider") = nb::none(),
             nb::arg("host") = nb::none(), nb::arg("enabled") = nb::none(), nb::arg("indices") = nb::none(),
             R"doc(Set how sensor participants serve the selected products, applying ``IsaacSensorPublicationAPI``.

Applies ``IsaacSensorPublicationAPI`` to each selected product, then authors each given attribute of it. An omitted
attribute keeps its value, and when every attribute is omitted, nothing is authored.

Args:
    provider: Provider token, authored as ``isaac:sensor:provider``: the key of the sensor participant provider that
        serves the products, such as a renderer's ``RENDERER_ID``.
    host: Host whose sensor participant serves the products, authored as ``isaac:sensor:host``.
    enabled: Whether sensor participants serve the products, authored as ``isaac:sensor:enabled``.
    indices: Optional prim indices.

Raises:
    IndexError: If an index is out of range.
    RuntimeError: If the context cannot apply ``IsaacSensorPublicationAPI`` to a selected product.
    StatusError: If the context fails to apply the API or to author an attribute.

Example:

.. code-block:: python

    >>> from isaacsim.rendering.lite import gl

    >>> products.set_publication(provider=gl.RENDERER_ID, host=1)
    >>> products.get_attribute_values("isaac:sensor:provider")
    ['lite.gl', 'lite.gl']
    >>> products.set_publication(enabled=False, indices=[0])
    >>> products.get_attribute_values("isaac:sensor:enabled", indices=[0]).numpy().tolist()
    [[False]]
)doc");
}

} // namespace

void bindRender(nb::module_& m)
{
    bindRenderVar(m);
    bindRenderProduct(m);
}
