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

#include "BindingUtils.hpp"

#include <isaacsim/client/prims/Xform.hpp>
#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp>
#include <isaacsim/client/prims/sensors/rendered/Sensors.hpp>
#include <isaacsim/client/prims/sensors/rendered/StructuredLightSensor.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <string>
#include <vector>

namespace nb = nanobind;
namespace bindings = isaacsim::client::prims::bindings;

using namespace isaacsim::client::prims::sensors::rendered;
using isaacsim::client::prims::sensors::OutputChannels;

namespace
{

template <typename T>
void bindSensor(nb::module_& m, const char* name, const char* defaultModelSchema)
{
    nb::class_<T, RenderedSensor>(m, name, R"doc(Batched rendered sensor configuration.

Construct to wrap an existing batch without mutations; define() creates sensor and output prims.
Setters broadcast one row or accept one row per selected sensor. The application owns rendering.

Args:
    context: Simulation data context retained by the wrapper.
    paths: Sensor paths or regular expressions resolving to existing sensors.
    product_paths: One associated product path per resolved sensor. Defaults to <sensor>/RenderProduct.

Raises:
    ValueError: If the model schema, required schemas, or sensor/output associations do not match.
    RuntimeError: If a path is missing or has the wrong prim type.
    StatusError: If the context cannot read the schemas or relationships.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&, const std::vector<std::string>&>(),
             nb::arg("context"), nb::arg("paths"), nb::kw_only(), nb::arg("product_paths") = std::vector<std::string>{})
        .def_static("define", &T::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("product_paths") = std::vector<std::string>{}, nb::arg("model_schema") = defaultModelSchema,
                    nb::arg("outputs") = nb::none(), nb::arg("output_channels") = OutputChannels{},
                    nb::arg("provider") = RenderedSensor::s_kDefaultProvider, nb::arg("host") = nb::none(),
                    nb::arg("enabled") = nb::none(), nb::arg("frame_rate") = nb::none(),
                    R"doc(Create a batch with required schemas, products, and selected output RenderVars.

Names are case-sensitive. Outputs, channels, and the model schema are validated before any prim is authored.
Depth cameras author their required inputs before the selected outputs. SignalWays requires its complete
channel set. If authoring fails after prims were created, the prims created by this call are removed. Use the
RenderVar and RenderProduct APIs for custom renderer extensions.

Args:
    context: Simulation data context retained by the wrapper.
    paths: New literal sensor paths.
    product_paths: One product path per sensor. Defaults to <sensor>/RenderProduct.
    model_schema: Registered model API compatible with this modality.
    outputs: Ordered RenderVar source names shared by every product. None selects the modality defaults.
    output_channels: Channel lists keyed by selected source name. Omitted entries use the modality defaults.
    provider: Token of the sensor participant provider that serves every product, authored as
        ``isaac:sensor:provider``. The default, ``DEFAULT_PROVIDER`` (``"full.rtx"``), is the renderer ID of
        ``isaacsim.rendering.full.rtx``. None authors no token, which leaves routing to the provider that claims the
        model schema.
    host: Host whose sensor participant serves every product, authored as ``isaac:sensor:host``. None leaves host 0.
    enabled: Whether sensor participants serve every product, authored as ``isaac:sensor:enabled``. None leaves
        them enabled. The products get ``IsaacSensorPublicationAPI`` when any of ``provider``, ``host`` and
        ``enabled`` is authored; ``get_render_products().set_publication`` changes them later.
    frame_rate: Frame rate of every sensor, a ``RationalRate`` authored as ``omni:sensor:frameRate``. None authors
        none, so the sensors keep their model's default. ``set_frame_rates`` changes it later.

Returns:
    The created sensor batch.

Raises:
    ValueError: If an output or channel request is empty, duplicate, unsupported, or names an unselected source,
        if the model schema is not applicable, if ``frame_rate`` has a numerator or denominator above 2^53, or if a
        path is not a new literal prim path or overlaps another sensor or product path.
    RuntimeError: If the context cannot apply ``IsaacSensorPublicationAPI`` to a product, or authoring fails and the
        created prims cannot all be removed.
    StatusError: If the context does not implement IPrim, cannot validate a custom model schema
        (NOT_SUPPORTED), or fails to author the prims.
)doc");
}

void bindRenderedSensors(nb::module_& m)
{
    auto renderedSensor = nb::class_<RenderedSensor, prims::sensors::Sensor>(
        m, "RenderedSensor", "Batched configuration; the application owns rendering and output acquisition.");
    bindings::bindAbstractDefine(renderedSensor, "the 'define' method of a concrete rendered sensor class");
    // The token that every define() authors when no provider is given.
    renderedSensor.attr("DEFAULT_PROVIDER") = RenderedSensor::s_kDefaultProvider;
    renderedSensor
        .def("get_cameras", &RenderedSensor::getCameras, R"doc(Return the sensor prims as cameras for lens configuration.

Returns:
    A Camera batch over the sensor paths.

Raises:
    ValueError: If the sensors are lidar, radar, or acoustic sensors.
)doc")
        .def("set_configuration", &RenderedSensor::setConfiguration, nb::arg("name"), nb::arg("values"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set an attribute declared by the sensors' registered schemas.

Creates the attribute with its schema-declared type when it is missing. Contexts that cannot inspect schemas raise
StatusError; use ``create_attribute`` and ``set_attribute_values`` there. Read the values with
``get_attribute_values``, and set ``omni:sensor:frameRate`` with ``set_frame_rates``.

Args:
    name: Attribute name.
    values: Scalar values or one row per selected sensor. One array-valued row broadcasts across sensors.
    indices: Optional sensor selection. An empty selection writes nothing.

Raises:
    ValueError: If ``name`` is ``omni:sensor:frameRate``, the schemas do not declare the attribute or declare
        conflicting types, or an array-valued attribute receives an array without a leading batch dimension or one
        that cannot be broadcast.
    IndexError: If an index is out of range.
    StatusError: If the context cannot inspect schema attributes (NOT_SUPPORTED) or cannot create or write the
        attribute, for example when the value count does not match the selection.
)doc");
    bindSensor<LidarSensor>(m, "LidarSensor", "OmniSensorGenericLidarWpmAPI");
    bindSensor<RadarSensor>(m, "RadarSensor", "OmniSensorGenericRadarWpmDmatAPI");
    bindSensor<AcousticSensor>(m, "AcousticSensor", "OmniSensorGenericAcousticWpmAPI");
    bindSensor<CameraSensor>(m, "CameraSensor", "OmniSensorAPI");
    bindSensor<DepthCameraSensor>(m, "DepthCameraSensor", "OmniSensorGenericDepthSensorSingleViewAPI");
    nb::class_<StructuredLightSensor, RenderedSensor>(
        m, "StructuredLightSensor", R"doc(Batched cameras with pattern projectors controlled explicitly by the application.

The constructor wraps existing rigs without authoring opinions. Direct RectLight children,
sorted by path, define pattern order. Use define() to create complete rigs.

Args:
    context: Simulation data context retained by the wrapper.
    paths: Existing camera paths or regular expressions.
    product_paths: Associated product paths, or default <camera>/RenderProduct children.
    projector_paths: One projector Xform per camera, or default <camera>/Projector children.

Raises:
    ValueError: If the camera batch does not match as for the other rendered sensors, the projector count does not
        match the camera count, a projector has no RectLight child, or a pattern light lacks ShapingAPI, has
        isProjector disabled, or has an empty pattern or direction texture.
    RuntimeError: If a camera, product, or projector path is missing or has the wrong prim type.
    StatusError: If the context cannot read the projector children or pattern-light attributes.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&, const std::vector<std::string>&,
                      const std::vector<std::string>&>(),
             nb::arg("context"), nb::arg("paths"), nb::kw_only(), nb::arg("product_paths") = std::vector<std::string>{},
             nb::arg("projector_paths") = std::vector<std::string>{})
        .def_static("define", &StructuredLightSensor::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("pattern_textures"), nb::arg("direction_texture"),
                    nb::arg("product_paths") = std::vector<std::string>{}, nb::arg("model_schema") = "OmniSensorAPI",
                    nb::arg("outputs") = nb::none(), nb::arg("output_channels") = OutputChannels{},
                    nb::arg("provider") = RenderedSensor::s_kDefaultProvider, nb::arg("host") = nb::none(),
                    nb::arg("enabled") = nb::none(), nb::arg("frame_rate") = nb::none(),
                    R"doc(Create cameras, selected image outputs, and projector lights; initially select pattern zero.

Each camera gets a Projector Xform child with one RectLight per pattern texture, with intensity 150000 and
width and height of 1 scene unit. Inputs are validated before any prim is authored. If authoring fails after
prims were created, the prims created by this call are removed.

Args:
    context: Simulation data context retained by the wrapper.
    paths: New literal camera paths.
    pattern_textures: Nonempty pattern texture asset paths, shared by every camera in pattern order.
    direction_texture: Nonempty projector direction texture asset path.
    product_paths: One product path per camera, outside the projector subtree. Defaults to
        <camera>/RenderProduct.
    model_schema: Registered camera model API.
    outputs: Camera source names, as for CameraSensor.define. None selects LdrColor.
    output_channels: Channel lists keyed by source name. Image outputs do not accept channels.
    provider: Token of the sensor participant provider that serves every product, authored as
        ``isaac:sensor:provider``. The default, ``DEFAULT_PROVIDER`` (``"full.rtx"``), is the renderer ID of
        ``isaacsim.rendering.full.rtx``. None authors no token, which leaves routing to the provider that claims the
        model schema.
    host: Host whose sensor participant serves every product, authored as ``isaac:sensor:host``. None leaves host 0.
    enabled: Whether sensor participants serve every product, authored as ``isaac:sensor:enabled``. None leaves
        them enabled. The products get ``IsaacSensorPublicationAPI`` when any of ``provider``, ``host`` and
        ``enabled`` is authored; ``get_render_products().set_publication`` changes them later.
    frame_rate: Frame rate of every sensor, a ``RationalRate`` authored as ``omni:sensor:frameRate``. None authors
        none, so the sensors keep their model's default. ``set_frame_rates`` changes it later.

Returns:
    The created structured-light camera batch.

Raises:
    ValueError: If a texture path is empty, a product is inside a projector subtree, the output or channel
        selection is invalid, the model schema is not applicable, ``frame_rate`` has a numerator or denominator
        above 2^53, or a path is not a new literal prim path or overlaps another sensor or product path.
    RuntimeError: If the context cannot apply ``IsaacSensorPublicationAPI`` to a product, or authoring fails and the
        created prims cannot all be removed.
    StatusError: If the context does not implement IPrim, cannot validate a custom model schema
        (NOT_SUPPORTED), or fails to author the prims.
)doc")
        .def("get_projectors", &StructuredLightSensor::getProjectors, R"doc(Return the projector transforms.

Returns:
    An Xform batch with one projector per camera, in sensor order.
)doc")
        .def("get_pattern_lights", &StructuredLightSensor::getPatternLights, R"doc(Return all pattern lights.

Returns:
    A RectLight batch in sensor order, then pattern order.
)doc")
        .def("get_pattern_paths", &StructuredLightSensor::getPatternPaths, R"doc(Return the pattern paths per camera.

Returns:
    One list of pattern light paths per camera, in pattern order.
)doc")
        .def("set_active_patterns", &StructuredLightSensor::setActivePatterns, nb::arg("active_patterns"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Select the visible pattern per camera.

Authors the visibility of each pattern light: inherited for the selected pattern and invisible for the others.
Light intensity is not changed. All values are validated before any visibility is authored.

Args:
    active_patterns: Integer pattern indices broadcastable to (N, 1). -1 hides all patterns of a camera.
    indices: Optional camera selection.

Raises:
    ValueError: If ``active_patterns`` cannot be broadcast to (N, 1), or a value is not finite, is fractional,
        is below -1, or is not an available pattern index.
    IndexError: If an index in ``indices`` is out of range.
)doc")
        .def("get_active_patterns", &StructuredLightSensor::getActivePatterns, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Return the visible pattern per camera.

Args:
    indices: Optional camera selection.

Returns:
    An int32 (N, 1) array with the index of the first pattern light that is not invisible, or -1 where all
    pattern lights of a camera are invisible.

Raises:
    IndexError: If an index in ``indices`` is out of range.
    StatusError: If the context cannot read the visibility of the pattern lights.
)doc");
}

void bindSensorBase(nb::module_& m)
{
    auto sensor = nb::class_<prims::sensors::Sensor, prims::Xform>(
        m, "Sensor",
        "Abstract sensor base with frame rates, model schemas, render products, and OmniSensor API application.");
    bindings::bindAbstractDefine(sensor, "the 'define' method of a concrete sensor class");
    sensor
        .def("get_model_schemas", &prims::sensors::Sensor::getModelSchemas, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Identify the model schema of each selected sensor.

Args:
    indices: Optional sensor selection.

Returns:
    One model schema name per selected sensor, in selection order.

Raises:
    ValueError: If a sensor's model schema is missing, incompatible, or ambiguous.
    IndexError: If an index is out of range.
    StatusError: If the applied schemas cannot be read or inspected.
)doc")
        .def("get_render_products", &prims::sensors::Sensor::getRenderProducts,
             R"doc(Return the render products in sensor order, without creating missing prims.

The products are read on each call, so changed relationships are reflected.

Returns:
    A RenderProduct batch with one product per sensor, whose camera targets match the sensor paths.

Raises:
    ValueError: If the camera targets do not match the sensors in order.
    RuntimeError: If a product is missing or has the wrong type.
    StatusError: If the product relationships cannot be read.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.sensors.physics import ContactSensor

    >>> sensors = ContactSensor.define(context, "/Contact")
    >>> sensors.get_render_products().get_camera_paths()
    ['/Contact']
)doc")
        .def("get_render_vars", &prims::sensors::Sensor::getRenderVars, nb::arg("source_name") = "",
             R"doc(Return the associated render variables in product order.

Args:
    source_name: Source name to filter by. An empty string returns all variables.

Returns:
    A RenderVar batch. A variable shared by several products appears once.

Raises:
    ValueError: If the products reference no variables, none matches ``source_name``, or the product camera
        targets do not match the sensors.
    RuntimeError: If a referenced product or variable is missing or has the wrong type.
    StatusError: If the product relationships or variable attributes cannot be read.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.sensors.physics import RaycastSensor

    >>> sensors = RaycastSensor.define(context, "/Rays")
    >>> sensors.get_render_vars("PointCloud").get_source_names()
    ['PointCloud']
)doc")
        .def("set_frame_rates", &prims::sensors::Sensor::setFrameRates, nb::arg("frame_rates").none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the selected sensors' frame rates, authored as ``omni:sensor:frameRate``.

Creates the attribute when it is missing, and authors each rate as its numerator and denominator. None authors
``(0, 1)``, which samples at the provider's own cadence. All rates are validated before the attribute is written.

Args:
    frame_rates: One ``RationalRate`` or None for every selected sensor, or a list of them, one per selected sensor
        or one for all.
    indices: Optional sensor selection.

Raises:
    ValueError: If ``frame_rates`` is a list holding neither one rate nor one rate per selected sensor, or a
        numerator or denominator is above 2^53.
    IndexError: If an index is out of range.
    StatusError: If the context cannot create or write the attribute.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.sensors.rendered import LidarSensor
    >>> from isaacsim.common.interfaces import RationalRate

    >>> lidars = LidarSensor.define(context, ["/LidarA", "/LidarB"], frame_rate=RationalRate(10))
    >>> lidars.set_frame_rates([RationalRate(30000, 1001), None])
    >>> lidars.get_frame_rates()
    [RationalRate(30000, 1001), None]
)doc")
        .def("get_frame_rates", &prims::sensors::Sensor::getFrameRates, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Return the selected sensors' frame rates, read from ``omni:sensor:frameRate``.

Args:
    indices: Optional sensor selection.

Returns:
    One ``RationalRate`` per selected sensor, or None where a zero numerator selects the provider's cadence.

Raises:
    IndexError: If an index is out of range.
    RuntimeError: If a value does not hold two numeric components, or holds neither a zero numerator nor a positive
        one over a positive denominator, both integers of at most 2^53.
    StatusError: If a selected sensor has no frame-rate value (INVALID_ARGUMENT, naming the sensor in
        ``details``), or the read fails. On OVStage, which applies no schema defaults, a frame rate that was never
        written is such a missing value; OpenUSD returns the schema default.
)doc")
        .def("apply_sensor_api", &prims::sensors::Sensor::applySensorApi, nb::arg("schema_type"), nb::kw_only(),
             nb::arg("instance_name") = nb::none(), nb::arg("indices") = nb::none(),
             R"doc(Apply an additional sensor API schema after checking that it is applicable.

Schema defaults are not authored. A model API is accepted only when it is the model already applied to every
selected sensor. On a context that cannot check applicability, use ``apply_api``, which applies the schema
without these checks.

Args:
    schema_type: API schema name. It must start with ``OmniSensor``.
    instance_name: Instance name for a multi-apply API, or None.
    indices: Optional sensor selection.

Raises:
    ValueError: If ``schema_type`` does not start with ``OmniSensor``, the schema is not applicable to the sensor
        prim type, or a model API differs from the model already applied to a selected sensor.
    IndexError: If an index is out of range.
    StatusError: If the context does not implement IPrim or cannot check schema applicability
        (NOT_SUPPORTED), or if applying the schema fails.
)doc");
}

} // namespace

void bindSensors(nb::module_& m)
{
    bindSensorBase(m);
    bindRenderedSensors(m);
}
