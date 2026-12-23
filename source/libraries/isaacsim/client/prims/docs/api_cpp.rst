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

.. _isaacsim-client-prims-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

All declarations are in the ``isaacsim::client::prims`` namespace.

Every wrapper takes a non-null simulation context
(``std::shared_ptr<isaacsim::common::interfaces::IContext>``) as its first argument and
throws ``std::invalid_argument`` for a null one. Create the context through its implementation, such
as ``isaacsim::context::usd::UsdContext``. Then pass it to every wrapper. The wrappers use only the
``isaacsim.common.interfaces`` types. They cast the context to ``IData`` to read and write attributes.
For prim and schema edits, they cast the context to ``IPrim``. For stage metadata,
references, and save operations, they cast it to ``IStage``. Failed context operations
throw ``isaacsim::common::interfaces::StatusError``.

.. code-block:: cpp

    #include <isaacsim/client/prims/Prim.hpp>
    #include <isaacsim/client/utils/Context.hpp>
    #include <isaacsim/context/usd/UsdContext.hpp>

    using namespace isaacsim::client::prims;
    using isaacsim::common::array::Array;

    auto stage = isaacsim::context::usd::makeUsdContext();
    isaacsim::client::utils::take(stage->create()); // throws StatusError on failure

.. _isaacsim-client-prims-api-cpp-prim:

Prim
====

``Prim`` wraps one or more USD prim paths and supplies batch operations for attributes, schemas, and
variant selections. Pass the paths as an ``isaacsim::common::interfaces::Paths``: a single path string or a
``std::vector<std::string>``. Unless ``resolvePaths`` is ``false``, the wrapper expands regular expressions against
the context. The wrapper getters and setters are ``const``: they change the prims, not the wrapper.

The first constructor argument of every wrapper is the simulation data context (stage context or
participant view). The static ``define``, ``areOfType`` and ``resolvePaths`` methods also take this
context as their first argument. Wrappers keep it and return it from ``getContext()``.
``getStage()`` returns an ``isaacsim::client::stage::Stage`` view over it:

.. code-block:: cpp

    std::vector<std::string> robotPaths{ "/World/Robot0", "/World/Robot1" };
    isaacsim::client::utils::take(stage->definePrim("/World/Cube", "Cube"));
    isaacsim::client::utils::take(stage->definePrim(robotPaths, "Xform"));
    Prim cube(stage, "/World/Cube");
    Prim robots(stage, robotPaths);

    // Query type and hierarchy
    auto names   = cube.getName();      // { "Cube" }
    auto parents = robots.getParent();  // { "/World", "/World" }

    // Read and write a custom attribute across all wrapped prims
    robots.createAttribute("mass", "float");
    robots.setAttributeValues("mass", Array(std::vector<float>{ 10.0f, 12.5f }));

    // Apply a USD API schema
    cube.applyApi("PhysicsRigidBodyAPI");

If both robots have an authored ``lod`` variant set with a ``high`` variant, you can read and change
their selections:

.. code-block:: cpp

    auto sel = robots.getVariantSelection();  // { {set -> variant}, ... }
    robots.setVariantSelection({ {"lod", "high"} });

.. _isaacsim-client-prims-api-cpp-xform:

Xform
=========

``Xform`` extends ``Prim`` with pose (position/orientation) and scale management in both world and
local frames. It also supplies visibility control. Transform operations on non-root articulation
links are not supported.

Poses and scales are computed in the client from the transform attributes that OVStage stores and
every context serves: the local matrix ``omni:xform``, the world matrix
``omni:fabric:worldMatrix``, and ``omni:resetXformStack``. The setters read the current matrices,
replace the given components, and write ``omni:xform``, so they work the same way on a stage, on a
simulation context, and through a remote context. A setter does not preserve shear, and
a mirroring transform reads as a negative scale on every axis.

The constructors of ``Xform`` and its derived classes in this module only wrap existing prims. If a
path does not exist or the prim has an incorrect type, the constructor throws an exception. To
create prims, call the static ``define`` method instead. This method defines the prims (and throws
an exception if any path already exists). It then applies the optional initialization arguments and
returns a wrapper. Because it applies the arguments after it defines the prims, an invalid argument
leaves the defined prims on the stage. ``define`` also resets the transform operation order, so it
requires the OpenUSD backend; on the OVStage backend it fails.
Sensor factories remove their new rigs if creation or validation fails.

.. code-block:: cpp

    #include <isaacsim/client/prims/Xform.hpp>
    #include <isaacsim/client/prims/shapes/Cube.hpp>

    Xform root = Xform::define(stage, "/World/Root"); // create
    Xform robotXforms(stage, "/World/Robot.*");       // wrap existing
    shapes::Cube boxShape = shapes::Cube::define(stage, "/World/Box", /*sizes=*/array::Array(2.0f));

.. _isaacsim-client-prims-api-cpp-camera:

Camera
======

``Camera`` extends ``Xform`` and wraps one or more ``UsdGeomCamera`` prims. It exposes batch get/set
methods for focal length, field of view, focus distance, aperture, f-stop, projection type, clipping range, shutter
timing, and stereo role.

Include: ``<isaacsim/client/prims/Camera.hpp>``

.. _isaacsim-client-prims-api-cpp-render:

Render products and variables
=============================

``RenderProduct`` and ``RenderVar`` extend ``Prim`` in the ``isaacsim::client::prims::render``
namespace. Their constructors wrap existing ``UsdRenderProduct`` and ``UsdRenderVar`` prims without
modifying them. ``define`` creates new prims and rejects paths that already exist. Getters read
batches directly from the backend, which determines schema defaults and missing-value behavior. To
get schema defaults in OVStage, first author your scene in USD. Then transfer it to OVStage. If you
define prims directly in OVStage, schema defaults are not populated.

.. code-block:: cpp

    #include <isaacsim/client/prims/render/RenderProduct.hpp>
    #include <isaacsim/client/prims/render/RenderVar.hpp>

    using namespace isaacsim::client::prims::render;

    auto color = RenderVar::define(stage, "/Render/Vars/Color", std::string("LdrColor"));
    color.setDataTypes("color4f");

    auto product = RenderProduct::define(stage, "/Render/Products/Main");
    product.setCameraPaths("/World/Camera");
    product.setResolutions(array::Array(std::vector<int32_t>{ 1280, 720 }));
    product.setOrderedVarPaths({ color.paths() });

``RenderProduct::define`` applies ``IsaacSensorPublicationAPI`` by default.
The optional ``appliedSchemas`` list replaces this default list.
An empty vector applies no API schemas. Use ``SchemaName:instance`` for multiple-apply schemas.
The list applies to each product. Child RenderVars do not receive these schemas.
The factory uses the existing ``applyApi`` mechanism and inherits backend validation behavior.
``RenderProduct::setPublication(provider, host, enabled, indices)`` authors the sensor participant
routing of existing products and applies ``IsaacSensorPublicationAPI`` first; an omitted attribute
keeps its value.

.. code-block:: cpp

    auto plain = RenderProduct::define(stage, "/Render/Plain", std::nullopt, std::vector<std::string>{});

Both ``define`` methods accept optional ``sourceNames``. ``RenderVar`` accepts a string or a string
vector. One value broadcasts to every prim. ``RenderProduct`` accepts a string vector for sources
shared across products, or a vector of string vectors for per-product sources (one inner list
broadcasts). Products create direct child RenderVars named after their sources and connect them
through ``orderedVars`` in the supplied order. Names must be valid child prim names and unique
within a product. Empty lists create no RenderVars.

.. code-block:: cpp

    auto products = RenderProduct::define(stage, std::vector<std::string>{ "/Render/A", "/Render/B" },
                                          std::vector<std::string>{ "LdrColor", "DepthSD", "NormalSD" });

Resolutions use USD order **(width, height)**. Numeric values broadcast across the selected prims.
``indices`` restricts a getter or setter to a subset. A single string broadcasts for string-valued
properties. For ordered variables, pass one target list per product, or one list to broadcast. An
empty inner list clears the relationship. An empty camera path clears the camera relationship. You
can author targets before you define the target prims. The setters do not check their schema types.

``RenderVar`` exposes source name, source type, and data type. ``RenderProduct`` exposes product
name and type, resolution, pixel aspect ratio, aperture fitting policy, normalized data window, and
depth-of-field and motion-blur disabling flags. The API passes renderer-specific tokens through
unchanged. Arbitrary attributes and relationship targets remain accessible through ``Prim``. These
APIs author scene description. The renderer owns execution and output capture.

.. _isaacsim-client-prims-api-cpp-mesh:

Meshes
======

The ``meshes`` namespace wraps ``UsdGeomPointBased`` prims. ``PointBased`` is the abstract base class that
extends ``Xform`` with points, normals, display colors, and extents. Point-based attributes are ragged, so its methods
and those of its subclasses take and return one array per prim rather than a single batched array.

- ``Mesh`` wraps ``UsdGeomMesh`` prims and adds face, crease, corner, and subdivision specifications. When it defines
  prims, it can generate the geometry of a set of built-in primitives (``Cone``, ``Cube``, ``Cylinder``, ``Disk``,
  ``Plane``, ``Sphere``, ``Torus``).
- ``Points`` wraps ``UsdGeomPoints`` prims and adds point widths and ids. Its extents include the point widths.
- ``TetMesh`` wraps ``UsdGeomTetMesh`` prims and adds tetrahedra. Setting them updates the outward-facing triangle
  surface faces.

Include: ``<isaacsim/client/prims/meshes/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-shapes:

Shapes
======

``Shape`` is the abstract base class that extends ``Xform`` with display color control and an
``updateExtents`` interface. Concrete subclasses (``Capsule``, ``Cone``, ``Cube``, ``Cylinder``,
``Plane``, ``Sphere``) author the corresponding ``UsdGeom`` prim, and their geometry setters write
the extents derived from the requested values (see
:ref:`the geometry setters <isaacsim-client-prims-geometry-setters>`).

Include: ``<isaacsim/client/prims/shapes/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-lights:

Lights
======

``Light`` is the abstract base class that extends ``Xform`` with intensity, color, exposure, and
shadow controls. Concrete subclasses (``CylinderLight``, ``DiskLight``, ``DistantLight``,
``DomeLight``, ``RectLight``, ``SphereLight``) wrap the corresponding ``UsdLux`` prim type. Their
``define`` methods take the type-specific values first, then the ``intensities`` and ``colors`` every light has.

Include: ``<isaacsim/client/prims/lights/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-composites:

Composites
==========

``GroundPlane`` extends ``Xform`` and wraps a composite prim made of a ``Plane`` (collision) and a
``Mesh`` (rendering) child. ``define`` creates the prims (its optional values are the sizes, the axes and then
the colors), while the constructor wraps existing ones. The collision methods forward to a
``physics::ColliderBody`` over the ``Plane`` children:

.. code-block:: cpp

    #include <isaacsim/client/prims/composites/GroundPlane.hpp>

    composites::GroundPlane ground = composites::GroundPlane::define(stage, "/World/GroundPlane", /*sizes=*/Array{100.f});
    ground.setOffsets(/*contactOffsets=*/Array{0.02f});
    ground.setEnabledCollisions(Array{true});

Include: ``<isaacsim/client/prims/composites/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-physics-scenes:

Physics scenes
==============

``PhysicsScene`` extends ``Prim``. It wraps one or more ``UsdPhysicsScene`` prims and exposes
gravity plus the ``NewtonSceneAPI`` settings such as ``newton:timeStepsPerSecond``. Its ``define``
method creates the prims and applies the ``NewtonSceneAPI`` schema to each of them.

.. code-block:: cpp

    #include <isaacsim/client/prims/physics_scenes/PhysicsScene.hpp>

    physics_scenes::PhysicsScene scene = physics_scenes::PhysicsScene::define(stage, "/World/physicsScene");
    // gravity is given as a vector in stage units per second squared
    scene.setGravities(array::Array(std::vector<float>{ 0.0f, 0.0f, -9.81f }));
    scene.setDeltaTimes(array::Array( 1.0f / 120.0f ));

``getGravities`` resolves the two sentinels that USD defines for these attributes. A zero
``physics:gravityDirection`` means the stage's down axis. A negative ``physics:gravityMagnitude``
(including its ``-inf`` default) means the standard gravity of 9.81 m/s² in stage units. The method
uses authored magnitudes unchanged because the schema documents them in ``distance/second/second``.

The ``define`` methods of the solver-specific subclasses also apply their own API schema. The
subclasses declare their own ``setDeltaTimes`` / ``getDeltaTimes``. ``setDeltaTimes`` writes the
solver's own attribute and calls the base implementation, so the delta time derived from
``newton:timeStepsPerSecond`` stays synchronized. ``getDeltaTimes`` reports the solver's own
attribute. If the solver schema is not applied, it reports the base attribute instead. These methods
are not virtual. The static type of the handle selects the method:

.. code-block:: cpp

    #include <isaacsim/client/prims/physics_scenes/NewtonMjcScene.hpp>
    #include <isaacsim/client/prims/physics_scenes/PhysxScene.hpp>

    physics_scenes::PhysxScene physx = physics_scenes::PhysxScene::define(stage, "/World/physxScene");
    physx.setSolverTypes("TGS");

    physics_scenes::PhysxGpuConfiguration configuration;             // unset fields are left untouched
    configuration.gpuMaximumPartitionCount = array::Array(std::vector<int32_t>{ 16 });
    physx.setGpuConfiguration(configuration);

    physics_scenes::NewtonMjcScene mjc = physics_scenes::NewtonMjcScene::define(stage, "/World/mjcScene");
    mjc.setIntegrators("implicitfast");

Before you construct ``NewtonMjcScene``, register the MuJoCo USD schemas in the running process.
Otherwise, its constructor throws an exception.

Include: ``<isaacsim/client/prims/physics_scenes/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-physics:

Physics prims
=============

The ``physics`` wrappers extend ``Xform``. Their constructors resolve existing prims through the supplied
context. To configure physics on prims, call the static ``apply``
method instead. This method applies the physics API schemas and initialization arguments. It returns
a wrapper over the prims. See :ref:`isaacsim-client-prims-physics` for an overview.

``physics::Articulation`` asks the context for one articulation root per wrapped prim.
Use its metadata accessors to read DOF, joint and link information from that context.

.. code-block:: cpp

    #include <isaacsim/client/prims/physics/Articulation.hpp>

    physics::Articulation robot(stage, "/World/Robot");

    // Inspect structure
    size_t dofs = robot.numDofs();
    auto   dofNames = robot.dofNames();

    // Drive gains and targets
    robot.setDofGains(/*stiffnesses=*/Array{800.f}, /*dampings=*/Array{40.f});
    robot.setDofPositionTargets(Array(std::vector<float>{ 0.f, 1.57f, 0.f }));

``physics::ColliderBody``'s ``apply`` method applies the ``PhysicsCollisionAPI``. The ``apply``
method can set the collision mesh approximation. You can update it later:

.. code-block:: cpp

    #include <isaacsim/client/prims/physics/ColliderBody.hpp>

    physics::ColliderBody mesh = physics::ColliderBody::apply(stage, "/World/Mesh", /*approximations=*/"convexHull");
    mesh.setCollisionApproximations("convexDecomposition");
    auto [contactOffsets, restOffsets] = mesh.getOffsets();

``physics::RigidBody``'s ``apply`` method applies the ``PhysicsRigidBodyAPI`` and
``PhysicsMassAPI`` schemas to one or more prims. Its optional parameters set initial mass and
density in one call:

.. code-block:: cpp

    #include <isaacsim/client/prims/physics/RigidBody.hpp>

    physics::RigidBody box = physics::RigidBody::apply(stage, "/World/Box", /*masses=*/Array{1.5f});
    box.setVelocities(/*linear=*/Array(std::vector<float>{ 0.f, 0.f, 1.f }).reshape({ 1, 3 }));
    auto [linear, angular] = box.getVelocities();

``physics::SurfaceDeformableBody`` and ``physics::VolumeDeformableBody`` share the
``physics::DeformableBody`` base. Their ``apply`` methods set up a triangle ``Mesh`` (surface) or a
``TetMesh`` (volume) as its own simulation mesh. They set up an ``Xform`` with a nested ``Mesh`` as an
auto-deformable hierarchy, whose meshes the physics engine generates when it cooks the body:

.. code-block:: cpp

    #include <isaacsim/client/prims/physics/SurfaceDeformableBody.hpp>
    #include <isaacsim/client/prims/physics/VolumeDeformableBody.hpp>

    auto cloth = physics::SurfaceDeformableBody::apply(stage, "/World/Cloth");  // a triangle Mesh
    auto block = physics::VolumeDeformableBody::apply(stage, "/World/Block");   // a TetMesh
    auto [simulationNodes, collisionNodes] = block.numNodesPerBody();

Each wrapper requests the fields it needs through its context. For example,
``isaacsim::context::physics::PhysicsContext`` supplies current body poses, velocities and
articulation state. A USD context supplies authored properties. A custom context can provide
a subset of these fields. The operation reports an error when its field is unavailable. The
example below also links ``isaacsim::context-physics``.

.. code-block:: cpp

    #include <isaacsim/context/physics/PhysicsContext.hpp>

    auto simulation = isaacsim::context::physics::makePhysicsContext();  // an engine must be active
    physics::RigidBody bodies(simulation, "/World/Box");
    bodies.applyForces(Array(std::vector<float>{ 0.f, 0.f, 10.f }).reshape({ 1, 3 }));

    physics::Articulation simulatedRobot(simulation, "/World/Robot");
    auto positions = simulatedRobot.getDofPositions();
    auto jacobians = simulatedRobot.getJacobianMatrices();

Include: ``<isaacsim/client/prims/physics/<ClassName>.hpp>``

.. _isaacsim-client-prims-api-cpp-materials:

Materials
=========

The material wrappers extend ``Prim``. Physics materials are in the
``materials::physics_materials`` namespace, visual materials are in ``materials::visual_materials``,
and ``NonVisualMaterial`` is in ``materials::non_visual_materials``. Their constructors only wrap
existing prims, without modifying them. To create materials, call the static ``define`` method
instead. This method returns a wrapper over the defined prims. See :ref:`isaacsim-client-prims-materials` for an overview.

``RigidBodyMaterial``, ``SurfaceDeformableMaterial`` and ``VolumeDeformableMaterial`` extend
``PhysicsMaterial``, and their optional ``define`` parameters set the initial material properties:

.. code-block:: cpp

    #include <isaacsim/client/prims/materials/physics_materials/RigidBodyMaterial.hpp>

    auto rubber = materials::physics_materials::RigidBodyMaterial::define(stage, "/World/Rubber", /*staticFrictions=*/Array{ 0.9f });
    rubber.setCombineModes(/*frictions=*/std::string("max"));
    auto [staticFrictions, dynamicFrictions] = rubber.getFrictionCoefficients();

``PreviewSurfaceMaterial``, ``OmniPbrMaterial`` and ``OmniGlassMaterial`` extend ``VisualMaterial``,
which sets and reads the shader inputs by name:

.. code-block:: cpp

    #include <isaacsim/client/prims/materials/visual_materials/OmniPbrMaterial.hpp>

    auto red = materials::visual_materials::OmniPbrMaterial::define(stage, "/World/Looks/Red");
    red.setInputValues("diffuse_color_constant", Array{ std::vector<float>{ 1.f, 0.f, 0.f } });
    auto shaders = red.getShaders().paths();

``NonVisualMaterial`` authors the SimReady non-visual material semantics and encodes them into
material IDs:

.. code-block:: cpp

    #include <isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp>

    auto sign = materials::non_visual_materials::NonVisualMaterial::define(stage, "/World/Looks/Sign", /*bases=*/std::string("aluminum"));
    auto ids = materials::non_visual_materials::NonVisualMaterial::encodeMaterialIds(stage, "/World/Looks/Sign");

Include: ``<isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp>``,
``<isaacsim/client/prims/materials/physics_materials/<ClassName>.hpp>`` or
``<isaacsim/client/prims/materials/visual_materials/<ClassName>.hpp>``

Sensor prims
============

``sensors::Sensor`` derives from ``Xform`` and supplies frame-rate access and
OmniSensor API application. Its ``getModelSchemas()`` method is pure virtual.
``sensors::rendered::RenderedSensor`` adds schema configuration and output prims.
The concrete rendered sensor classes derive from ``RenderedSensor``. See
:ref:`isaacsim-client-prims-rendered-sensors` for the class hierarchy and the distinction between generic
attribute access and schema-validated configuration.

The protected ``RenderedSensor`` and ``PhysicsSensor`` constructors accept optional required API schemas
and ``RenderVarRequirement`` entries. Each entry specifies a source name, data type, and source type
(``raw`` by default). Requirements apply to each product separately and permit additional variables
and custom prim names. Empty requirements add no metadata checks. Physics wrappers with no required
variables can also wrap legacy assets without products. Depth cameras require their three renderer
inputs; other current modalities have no required-variable entries.

Link the installed ``isaacsim::client-prims`` target and, when creating a local stage as below,
``isaacsim::context-usd``. The USD library registers its
bundled sensor schemas automatically:

.. code-block:: cpp

   #include <isaacsim/client/prims/sensors/rendered/Sensors.hpp>
   #include <isaacsim/context/usd/UsdContext.hpp>

   namespace rendered = isaacsim::client::prims::sensors::rendered;
   auto context = isaacsim::context::usd::makeUsdContext();
   if (!context->create().hasValue())
       throw std::runtime_error("Could not create the sensor stage");
   auto radar = rendered::RadarSensor::define(context, std::vector<std::string>{"/RadarA", "/RadarB"});
   radar.setFrameRates(isaacsim::common::interfaces::RationalRate{20, 1});
   auto radarProducts = radar.getRenderProducts();

The application retains the context and passes the authored products to its
renderer. Destroying a wrapper leaves the authored prims in the stage.
