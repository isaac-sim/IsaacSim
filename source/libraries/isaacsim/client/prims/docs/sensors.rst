..
   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-client-prims-sensors:

=======
Sensors
=======

Use ``isaacsim.client.prims.sensors`` to define two kinds of sensors.

* Rendered sensors use a renderer such as RTX, OpenGL, or Vulkan.
* Physics sensors use a physics runtime.

Both inherit from :py:class:`~isaacsim.client.prims.sensors.Sensor`. This base class sets
frame rates, applies the OmniSensor API, and manages the render products and variables
that carry sensor outputs. Use a concrete class to define a sensor. ``Sensor``,
``RenderedSensor``, and ``PhysicsSensor`` are abstract classes.
See :ref:`isaacsim-client-prims-render-authoring` for the render product and variable wrappers.

.. _isaacsim-client-prims-rendered-sensors:

Rendered sensors
================

``isaacsim.client.prims.sensors.rendered`` creates and configures batches of rendered sensors, such as
cameras, lidars and radars.
Each object owns a selection of prim paths and keeps its simulation data context.
It exposes the associated Client ``RenderProduct`` and ``RenderVar`` wrappers.
It does not own a renderer or get output buffers. When you release a wrapper, its prims stay in the
stage.

Class hierarchy
---------------

``isaacsim.client.prims.sensors.Sensor`` extends ``Xform`` with a common base for
sensor families. It inherits pose, visibility, and generic attribute operations,
and supplies ``set_frame_rates()``, ``get_frame_rates()``, and ``apply_sensor_api()``.
Its C++ ``getModelSchemas()`` method is pure virtual. Each family identifies and validates its
models. Python exposes this method as ``get_model_schemas()``.
``isaacsim.client.prims.sensors.rendered.RenderedSensor`` implements that model query and adds
configuration validation, render products, and render variables.
All six rendered sensor classes below derive from ``RenderedSensor``. Create or wrap sensors
through those concrete classes.

In C++, include ``isaacsim/client/prims/sensors/Sensor.hpp`` for the common base
or ``isaacsim/client/prims/sensors/rendered/RenderedSensor.hpp`` for the rendered sensor base.

For generic attribute access, use the inherited ``get_attribute_values()``,
``set_attribute_values()``, and ``create_attribute()`` methods.
On OpenUSD, the ``set_configuration()`` method of rendered sensors checks that the schemas of every selected
sensor declare the property. It creates the attribute with its schema type. The generic attribute
writer then converts the values and broadcasts scalars. Properties with array values also accept
one shared batch row. Both backends validate frame rates.
OVStage does not expose schema inspection, so on OVStage, configure other properties with
explicit typed attributes as described below. Read configuration with ``get_attribute_values()``.

Models and schemas
------------------

===================== ============ =========================================
Class                 Prim type    Default sensor API
===================== ============ =========================================
LidarSensor           OmniLidar    OmniSensorGenericLidarWpmAPI
RadarSensor           OmniRadar    OmniSensorGenericRadarWpmDmatAPI
AcousticSensor        OmniAcoustic OmniSensorGenericAcousticWpmAPI
CameraSensor          Camera       OmniSensorAPI
DepthCameraSensor     Camera       OmniSensorGenericDepthSensorSingleViewAPI
StructuredLightSensor Camera       OmniSensorAPI
===================== ============ =========================================

Classes identify modalities. When you create prims, ``model_schema`` selects a registered
implementation. For example, both of these return ``LidarSensor`` batches:

.. literalinclude:: snippets/rendered_models.py
   :language: python
   :start-after: # [start-models]
   :end-before: # [end-models]

The table lists the creation defaults. ``LidarSensor`` uses Wpm by default. You can explicitly select the
legacy Core model. All factories accept ``model_schema``. On OpenUSD, the schema must be
registered and compatible with the modality's prim type. It must also declare a nonempty
``omni:sensor:modelName`` fallback. ``CameraSensor`` and ``StructuredLightSensor`` also accept
``OmniSensorAPI``, their default: a camera without a sensor model, which every renderer renders.
Select a camera model, such as ``OmniSensorGenericCameraCoreAPI``, for the outputs it adds, such as
the camera-core stage outputs.

When you wrap prims, the constructor identifies the model API already applied to each prim.
It supports mixed models within a modality. It rejects missing, incompatible, or conflicting model
APIs. Model schemas use the ``OmniSensor`` naming prefix. Ancillary and multi-apply APIs are not
model choices.

OVStage recognizes only the models in the table, legacy LidarCore, and
``OmniSensorGenericCameraCoreAPI``. It checks those known model/type pairs without access to
OpenUSD. Custom model creation reports ``NOT_SUPPORTED``.

``get_model_schemas(indices=...)`` returns the API schema names in sensor order.
OpenUSD resolves frame-rate fallbacks from each prim's schema composition.
For OVStage, frame-rate values must be authored or populated. Model-specific
configuration uses that model's attribute names, such as
``omni:sensor:LidarWpm:nearRangeM`` versus ``omni:sensor:Core:nearRangeM``.
Select a subset when some sensors in the batch do not declare a property.
On OpenUSD, ``apply_sensor_api`` adds auxiliary APIs. It rejects attempts to change the model
through a second model API. It does not transfer existing configuration between models.

Depth cameras use ``OmniSensorGenericDepthSensorSingleViewAPI`` on their camera prims. Their
ordered variables include ``Camera3dPositionSD``, ``DistanceToImagePlaneSD``, and ``LdrColor``.
When you change ``orderedVars``, keep these three inputs before the depth outputs.
Use ``get_attribute_values`` and ``set_configuration`` with ``omni:sensor:depthSensor:*`` for
depth-processing parameters. Use ``get_cameras()`` for camera lens parameters.
To render these sensors, use an OVRTX release that supports this camera model schema.

Output selection
----------------

Pass ``outputs`` to ``define()`` to select an ordered list of RenderVar source names
for every product in the batch. Omit it to keep modality defaults. Pass
``output_channels={source_name: [channel, ...]}`` to select composite channels.
Entries that you omit keep the default channel set. Both arguments use case-sensitive names.
Empty, duplicate, unknown, or incompatible selections raise ``ValueError`` before the method
creates prims. Channels must belong to a selected output.

Camera and structured-light outputs are ``LdrColor`` (the default), ``HdrColor``,
``DepthSD``, ``DistanceToCameraSD``, ``DistanceToImagePlaneSD``, ``NormalSD``,
``Camera3dPositionSD``, and ``DiffuseAlbedoSD``. They do not accept channel lists.
Depth cameras also support ``DepthSensorDistance``, ``DepthSensorImager``,
``DepthSensorPointCloudPosition``, and ``DepthSensorPointCloudColor``. All four are the default
depth outputs. The method automatically puts the three necessary input variables first, with one
copy of each. This also occurs when you select only one depth output.

Lidar and radar expose ``PointCloud`` with ``RenderVarChannelsAPI``. Lidar channels
include ``Coordinates``, ``Counts``, ``Intensity``, ``TimeOffsetNs``, ``Flags``,
``ChannelId``, ``MaterialId``, and ``EchoId``. Wpm also accepts ``FiringPatternIndex``.
Core instead supports ``EmitterId``, ``TickId``,
``HitNormal``, ``Velocity``, ``ObjectId``, and ``TickState``. The default lidar
channels are ``Coordinates``, ``Intensity``, ``Counts``, ``Flags``, and
``TimeOffsetNs``. Radar accepts ``Coordinates``, ``Counts``, ``Flags``, ``RCS``,
``RadialVelocityMs``, and ``TimeOffsetNs``. Its default omits ``TimeOffsetNs``.
These checks validate the authoring contract. The available outputs depend on the selected
renderer version and model configuration.

Acoustic uses ``SignalWays``, with ``TransmitterIds``, ``ReceiverIds``,
``ChannelIds``, ``Amplitudes``, ``TimeOffsetNs``, and ``Flags``. The renderer always emits this full
channel set, so the API rejects subsets. To get output, use a renderer with ``SignalWays`` support.
These APIs author the output prims.

Use the returned ``RenderVar`` and ``RenderProduct`` APIs for custom renderer extensions or later
output changes. When you wrap prims, the constructor supports those custom outputs. It checks
prim types and sensor/product relationships. Each sensor has a separate product.
The API does not create a Hydra texture atlas.

Create, wrap, and configure
---------------------------

.. literalinclude:: snippets/rendered_sensors.py
   :language: python
   :start-after: # [start-create]
   :end-before: # [end-create]

``define()`` rejects existing paths. By default, it creates a ``RenderProduct`` child under every
sensor, with the variables under that product. Supply ``product_paths`` to put products at other
paths. ``provider``, ``host`` and ``enabled`` author the ``IsaacSensorPublicationAPI`` attributes
that route each product to a sensor participant (see :ref:`how a participant routes products
<isaacsim-sensors-participant-api-python>`). ``provider`` defaults to ``"full.rtx"``, the
``RENDERER_ID`` of ``isaacsim.rendering.full.rtx``; pass another renderer's ``RENDERER_ID`` to render
with it. A camera that only a viewport shows passes its viewport renderer's ID, so that a sensor
participant on the same host does not render it too. ``provider=None`` authors no token, and no
sensor participant serves the product.
``get_render_products().set_publication()`` changes them later.
When you wrap existing stages, constructors use the same default paths or accept explicit
product paths. Products must target their corresponding sensors through ``camera`` and reference
valid render variables through ``orderedVars``. Depth wrappers also validate the source names,
data types, and ``raw`` source type of the three necessary inputs. Their prim names can differ.

For example, create cameras with color and normal outputs:

.. literalinclude:: snippets/rendered_sensors.py
   :language: python
   :start-after: # [start-cameras]
   :end-before: # [end-cameras]

``set_configuration()`` broadcasts a single row to the selected sensors.
``indices`` selects a subset in batch order. Numeric array attributes must have a leading batch
axis. ``(1, K)`` broadcasts a K-element array. String arrays use a nested list.
Generic ``set_attribute_values()`` broadcasts scalar properties. For properties with array values,
supply one row per selected prim. To apply more emitter or acoustic topology APIs, use
``apply_sensor_api(schema_type, instance_name=...)`` before you set their fields.
For example, LidarWpm includes firing pattern ``p001``. Add and configure a
second pattern on selected sensors without changing their model:

.. literalinclude:: snippets/rendered_sensors.py
   :language: python
   :start-after: # [start-firing-pattern]
   :end-before: # [end-firing-pattern]

The other per-emitter arrays must remain consistent with the configured pattern.
``omni:sensor:LidarWpm:firingPatternDwellTicks`` controls the number of logical firing ticks
before the sensor goes to the next pattern. When you apply a schema instance, existing authored
values stay the same. This operation does not configure scheduling fields.
For legacy LidarCore, use ``OmniSensorGenericLidarCoreEmitterStateAPI`` with an
instance such as ``s002`` and properties under
``omni:sensor:Core:emitterState:s002:*``. C++ uses the same operations through
``applySensorApi`` and ``setConfiguration``. On OVStage, use ``apply_api`` and
explicit typed attribute writes for named instances. These operations do not validate applicability.

The core acoustic schema includes its default mount, receiver group, and firing sequence.
Extra instances do not automatically change topology index arrays.

Frame rates are ``RationalRate`` values of ``isaacsim.common.interfaces``: pass one as
``frame_rate`` to ``define()``, or to ``set_frame_rates()``, which also takes a list of one rate per
selected sensor. They are authored as ``omni:sensor:frameRate``, a float64 numerator/denominator
pair. None in ``set_frame_rates()`` authors ``(0, 1)``, the provider's own cadence;
``get_frame_rates()`` returns one ``RationalRate`` per sensor, or None for that cadence, and raises
``RuntimeError`` for a value that is neither.
Application code controls simulation time and renderer scheduling.

Structured light
----------------

``StructuredLightSensor.define`` takes ``pattern_textures`` and a
``direction_texture``. It creates one projector transform per camera, with one ``RectLight`` per
pattern. It applies ``ShapingAPI`` and authors the projector attributes that RTX expects.
The application must supply patterns and direction textures. Use absolute paths or URIs for
portable OVStage asset writes.

``get_projectors()`` configures poses relative to each camera.
``get_pattern_lights()`` configures light intensity, dimensions, and textures.
``set_active_patterns(values, indices=...)`` selects one visible pattern per
selected camera, or -1 to hide all patterns. The application decides when to switch patterns and
render. There is no update callback or hidden clock. To wrap existing rigs, supply explicit
``projector_paths``. Direct RectLight children, sorted by path, define their pattern indices.

Backend and dependency contract
-------------------------------

The APIs are in ``isaacsim-client`` and use the context that the application supplies. For OpenUSD
authoring, ``isaacsim-usd`` registers the bundled sensor schemas with the host OpenUSD registry.
Producing sensor outputs requires a renderer that supports those outputs.

OpenUSD resolves unauthored values from its registered schema definitions, including applied API
schemas. When you create sensors or apply APIs, these operations do not copy the defaults onto
the prims. Explicitly authored values override the defaults.

Direct authoring in OVStage has limited support:

* Creation and wrapping support the known model/type pairs and validate render
  product and RenderVar associations. They do not validate custom model schemas.
* OVStage does not generate schema defaults or built-in API composition. Reads of missing
  attributes, including ``get_frame_rates()``, report ``INVALID_ARGUMENT`` whose ``details`` name
  the absent prim and what was absent.
* ``set_configuration()`` reports ``NOT_SUPPORTED``. ``set_frame_rates()`` works on both backends.
* ``apply_sensor_api()`` reports ``NOT_SUPPORTED`` because schema applicability checks are
  necessary.
  The inherited ``apply_api()`` writes native API identifiers. It does not validate them or create
  their properties.
* Use ``create_attribute()`` with an explicit USD type. Then use ``set_attribute_values()`` for
  configuration. The application must supply the model's necessary values and keep its arrays
  consistent.

For example, with an OVStage context:

.. literalinclude:: snippets/rendered_ovstage.py
   :language: python
   :start-after: # [start-ovstage]
   :end-before: # [end-ovstage]

This example sets one configuration property. It is not a complete renderer configuration.
Prefer OpenUSD authoring with OVStage population when schema composition and defaults are necessary.
Population registers the bundled resources with OVStage's own USD runtime. It selects sensor API
properties, including default values and multiple-apply instances. Direct OVStage authoring does
not use the application's OpenUSD runtime.

The OVRTX selector imports physical camera ``exposure:*`` properties only when authored, but a
camera on an OVStage stage can still carry ``exposure:*`` fallback values populated outside that
selector; authoring them explicitly sets camera exposure. Custom configurations must satisfy the
sensor model's physical and topology constraints. This API does not validate every renderer
constraint. The application controls renderer settings such as motion BVH for radar Doppler.

Creation validates paths before edits, authors the complete rig, and runs the same constructor
validation used for wrapping. If authoring or final validation fails, cleanup removes the new
prims. Cleanup also removes new empty ancestors. Ancestors with other children stay in the stage.
Creation is not a concurrent transaction. The API never automatically deletes or repairs existing
wrapped prims. If you change output relationships through another wrapper, the next accessor call
shows those changes, and ``get_render_products()`` checks the camera targets again. Reconstruct a
sensor wrapper to validate all its associations again.

.. _isaacsim-client-prims-physics-sensors:

Physics sensors
===============

``isaacsim.client.prims.sensors.physics`` provides ``ContactSensor``, ``ImuSensor``,
``JointStateSensor``, and ``RaycastSensor``. They derive from ``PhysicsSensor``, which derives from
``Sensor``. Each class authors its matching ``IsaacContactSensor``,
``IsaacImuSensor``, ``IsaacJointStateSensor``, or ``IsaacRaycastSensor`` prim type with the corresponding
physics model API and one ``RenderProduct`` per sensor. The product's ``camera``
relationship targets its sensor. Each product references selected ``RenderVar``
prims through ``orderedVars``. These wrappers configure sensors. They do not evaluate physics or
acquire readings: the physics provider of :ref:`isaacsim-sensors-physics-sensor` serves contact, IMU
and joint state sensors. No provider serves ``RaycastSensor``: you can author a raycast sensor and
its outputs, but nothing produces them.

.. literalinclude:: snippets/physics_sensors.py
   :language: python
   :start-after: # [start-define]
   :end-before: # [end-define]

Products default to ``<sensor>/RenderProduct`` with resolution ``(640, 480)``,
as for rendered sensors. Pass ``product_paths`` to ``define()`` or
the constructor to select one product path per sensor. As for rendered sensors, ``provider`` and ``host``
select the sensor participant provider and host that serve the products, such as one of two IMU
providers that both claim the IMU schema, and ``enabled=False`` disables them. ``provider`` defaults
to ``PhysicsSensor.DEFAULT_PROVIDER``, ``"physics"``, the ``PROVIDER_TOKEN`` of
:ref:`isaacsim-sensors-physics-sensor`, which keys the physics provider. ``get_render_products()``
returns a batched ``RenderProduct`` wrapper and validates the camera targets.

Constructors wrap existing sensors without mutations and reject missing or
conflicting model APIs. Retained ``IsaacContactSensor``, ``IsaacImuSensor``, ``IsaacJointStateSensor``, and
``IsaacRaycastSensor`` types are accepted, including assets without products.
Product existence and associations are checked on ``get_render_products()``.
``get_render_vars(source_name="")`` follows the current ``orderedVars`` relationships.
It returns variables in product order, removes duplicate paths, and optionally filters by source
name. It rejects missing or incorrectly typed variables and empty matches. Wrapping older assets
without products or variables does not create them.
``define()`` rejects existing, duplicate, or nested sensor paths and conflicting
product or variable paths. Failed creation removes newly created sensors, products, variables,
and empty ancestors. Setters broadcast a row to the selected sensors. Use ``indices`` to update
a subset. Invalid force bounds, radii, filter widths, or ray patterns are rejected
before the setter writes values.

OpenUSD resolves unauthored defaults from the schema. OVStage returns values
that were authored directly or copied during stage population. For directly
created OVStage sensors, use setters to supply the values required by the consumer.
Wrapping a sensor does not supply missing defaults. Ray patterns can differ between
sensors: call ``set_rays`` with different selections. The inherited generic attribute
API provides access to display color, hit-path reporting, and other schema fields.

Sampling uses only ``omni:sensor:frameRate``, and ``isaac:sensor:enabled`` of a sensor's product
decides whether a sensor participant serves it. For assets that author ``sensorPeriod`` or
``enabled``, see :ref:`isaacsim-physics-sensor-schema-library`.

Physics output selection
------------------------

``outputs`` selects an ordered list of source names for every product. ``None`` selects the
model defaults. Each class names its outputs as class constants, such as
``ImuSensor.SPECIFIC_FORCE``, ``ContactSensor.CONTACTS`` and its channels
``ContactSensor.POSITION_CHANNEL``, ``NORMAL_CHANNEL`` and ``IMPULSE_CHANNEL``, and
``JointStateSensor.EFFORTS`` (C++ ``ImuSensor::s_kSpecificForce`` and so on), to select and read
them. ``output_channels`` selects channels
for composite outputs. Omitted entries use
the default channel set. Empty, duplicate, unknown, and incompatible selections raise
``ValueError`` before authoring. A channel selection must refer to a selected output.

The table lists the outputs that each ``define()`` can select, with the data that the physics
provider publishes for them, in SI units (see :ref:`isaacsim-libraries-conventions-stages`). For
what each output measures, see :ref:`isaacsim-sensors-physics-sensor`.

.. list-table:: Physics measurement outputs
   :header-rows: 1
   :widths: 12 26 20 42

   * - Sensor
     - Output
     - Type and shape
     - Unit
   * - Contact
     - ``ForceMagnitude`` (default)
     - float64, ``(1,)``
     - N
   * - Contact
     - ``InContact`` (default)
     - float64, ``(1,)``
     - None: 1.0 in contact, 0.0 otherwise
   * - Contact
     - ``Contacts`` (optional, composite)
     - float64, ``(N, C, 3)``
     - ``Position`` in m, ``Normal`` a unit vector, ``Impulse`` in N·s
   * - IMU
     - ``SpecificForce`` (default)
     - float64, ``(3,)``
     - m/s\ :sup:`2`
   * - IMU
     - ``AngularVelocity`` (default)
     - float64, ``(3,)``
     - rad/s
   * - IMU
     - ``Orientation`` (default)
     - float64, ``(4,)``
     - None: a unit quaternion in ``(x, y, z, w)`` order
   * - IMU
     - ``CoordinateAcceleration`` (optional)
     - float64, ``(3,)``
     - m/s\ :sup:`2`
   * - Joint state
     - ``Positions`` (default)
     - float64, ``(D,)`` for D degrees of freedom
     - rad for a revolute degree of freedom, m for a prismatic one
   * - Joint state
     - ``Velocities`` (default)
     - float64, ``(D,)``
     - rad/s, or m/s for a prismatic degree of freedom
   * - Joint state
     - ``Efforts`` (default)
     - float64, ``(D,)``
     - N·m for a revolute degree of freedom, N for a prismatic one (applied effort: the projected
       joint force). Invalid where the engine does not serve projected joint forces; a warning at
       creation says how to enable it.
   * - Raycast
     - ``PointCloud`` (default, composite), and its other channels
     - Not served
     - No provider produces it

``Contacts`` accepts ``Position``, ``Normal``, and ``Impulse``.
Selecting this output without a channel override selects all three channels. For example:

.. literalinclude:: snippets/physics_sensors.py
   :language: python
   :start-after: # [start-contacts-output]
   :end-before: # [end-contacts-output]

``PointCloud`` accepts ``Coordinates``, ``Distance``, ``HitNormal``, ``Flags``, ``ObjectId``,
``OriginWorld``, and ``EndPointWorld``. Its default channels are ``Coordinates``, ``Distance``,
``Flags``, and ``HitNormal``, in that order. Object IDs and world endpoints are optional.
IMU outputs and the two contact summary outputs do not accept channels.

Each RenderVar has ``sourceType="raw"``. Composite variables apply ``RenderVarChannelsAPI``
and store the selected names in the ``channels`` token array. Their ``dataType`` attribute
describes the primary position channel. It does not describe the types of all channels, nor the
float64 data that the physics provider publishes.

``PointCloud`` channels would retain one element per configured ray, in ray order: ``Distance``
along the ray, ``Coordinates`` and ``HitNormal`` in the configured output frame, and ``Flags`` with
bit 0 for an evaluated ray and bit 1 for a hit.

These APIs author requests only. Selecting an output does not change legacy configuration fields
such as ``reportHitPrimPaths``.

C++ consumers include ``isaacsim/client/prims/sensors/physics/Sensors.hpp`` and
use the ``isaacsim::client::prims::sensors::physics`` namespace. The C++ classes
provide the same operations with camel-case method names. The common physics interface is in
``isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp``. ``isaacsim::client::prims::sensors::OutputChannels``
maps source names to channel lists for both the physics and the rendered sensors. Their ``define``
methods take ``provider``, ``host``, ``enabled`` and ``frameRate`` as trailing optional parameters;
``provider`` defaults to the class's ``s_kDefaultProvider``.

Physics configuration setters validate inputs before writing. Multi-attribute setters such as
``set_filter_widths``, ``set_rays``, and ``set_ranges`` are not transactions. If the backend fails
during a write, earlier attribute writes can remain applied.

Schema registration preserves the contact, IMU, and raycast USD type names. Load only one compatible
sensor schema definition set in a process. Python registration and the OpenUSD adapter reject an
already registered legacy ``isaacSensorSchema`` plugin; remove that plugin and restart the process.
Old USD assets can still use the retained type names without loading the legacy schema plugin.
OVStage owns its population registry separately; do not register legacy sensor plugins into it.

.. _isaacsim-client-prims-render-authoring:

Render products and variables
=============================

``isaacsim.client.prims.render`` wraps USD ``RenderProduct`` and ``RenderVar`` prims, which carry the
outputs of the sensors above and of any other renderer client. Use ``define`` to create render prims, or
call the constructor to wrap existing ones. Wrapping and reading leave authored values unchanged. Getters
read batches directly from the backend, which determines schema defaults and missing-value behavior.

To get schema defaults in OVStage, author your scene in USD. Then transfer it to OVStage. If you
define prims directly in OVStage, schema defaults are not populated.

Setters accept an optional ``indices`` array to select prims. An empty selection writes nothing.
String setters validate the number of values before they create any attribute.

.. literalinclude:: snippets/render_products.py
   :language: python
   :start-after: # [start-define]
   :end-before: # [end-define]

``RenderProduct.define`` applies ``IsaacSensorPublicationAPI`` by default.
Pass ``applied_schemas=[]`` to omit it. An explicit list replaces the default list.
For example, ``applied_schemas=["IsaacSensorPublicationAPI", "CollectionAPI:selection"]`` applies both APIs.
The list applies to each product. Child RenderVars do not receive these schemas.
If a schema cannot be applied, the defined products are removed and the error is raised.
``set_publication(provider=, host=, enabled=, indices=)`` authors the sensor participant routing of
existing products, applying ``IsaacSensorPublicationAPI`` first: the provider token, such as a
renderer's ``RENDERER_ID``, the host, and whether participants serve them. An attribute it is not
given keeps its value.

Pass ``source_names`` to ``RenderProduct.define`` to create child RenderVars and connect
``orderedVars`` automatically. A flat list applies to every product. Nested lists supply different
sources for each product, or one list to broadcast. Each source names a direct child, such as
``/Render/A/LdrColor``, so names must be valid child prim names and unique within a product. Empty
lists create no RenderVars. The method authors all child prims and source names in batches.

.. literalinclude:: snippets/render_products.py
   :language: python
   :start-after: # [start-source-names]
   :end-before: # [end-source-names]

``RenderVar.define`` also accepts ``source_names``: supply one name per prim or a single string or
one-element list to broadcast. Unlike generated child names, these source strings can contain
arbitrary renderer expressions.

Resolutions use USD order **(width, height)**. A single numeric row or string broadcasts across the
selected prims. The ``set_ordered_var_paths`` method accepts one target list per product. One list
broadcasts, and ``[[]]`` clears all selected products. An empty camera path clears the camera
relationship. Targets can refer to prims that you will define later. The setters do not check their
schema types. Source names such as ``LdrColor`` are renderer-specific. These APIs author scene
description but do not start a renderer.

C++ consumers include ``isaacsim/client/prims/render/RenderProduct.hpp`` and
``isaacsim/client/prims/render/RenderVar.hpp`` and use the ``isaacsim::client::prims::render`` namespace, with
the same operations in camel-case method names.
