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

.. _isaacsim-context-usd-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/context/usd/UsdContext.hpp``. Link ``isaacsim::context-usd``. All declarations
are in the ``isaacsim::context::usd`` namespace. APIs that only take a backend include
``isaacsim/context/usd/Backend.hpp``, which declares the ``Backend`` enum alone.

.. code-block:: cpp

    #include <isaacsim/context/usd/UsdContext.hpp>

    using namespace isaacsim::context::usd;

Creating a stage
================

``makeUsdContext`` constructs an uncreated stage for a backend. Create it once, empty or from a file
or serialized USD, before any other call:

.. code-block:: cpp

    auto stage = makeUsdContext(Backend::eOpenUsd);
    auto created = stage->create(std::string("/path/to/scene.usda"));
    if (!created)
    {
        // created.getError().code and created.getError().message describe the failure.
    }

    // Save back to the source file, or to another file or a string.
    // getValue() throws StatusError for a failure.
    stage->save().getValue();
    std::string text;
    stage->save(std::ref(text)).getValue();

Call ``close()`` to close the stage. The stage also closes when you destroy the object. You can
create it again after it closes. ``getStageId`` returns the backend stage identifier for direct
calls into the adapter. ``getStagePointer`` returns the backend's native stage object (a
``UsdStage`` for OpenUSD, an ovstage instance for OVStage). Native integrations, such as renderers,
use this object. Neither transfers ownership: do not close the stage through the backend.

``attach`` uses a stage that is already open in the backend, such as one from the OpenUSD stage
cache, instead of creating one. The object does not take ownership, so the stage stays open when the
object is destroyed:

.. code-block:: cpp

    auto borrowed = makeUsdContext(Backend::eOpenUsd);
    // stageId identifies a stage that other code keeps open.
    auto attached = borrowed->attach(stageId);  // instead of create()

Pass the object as the context of the ``isaacsim::client`` wrappers. It converts to
``std::shared_ptr<isaacsim::common::interfaces::IContext>``.

Authoring and data
==================

.. code-block:: cpp

    stage->definePrim(std::vector<std::string>{ "/World/A", "/World/B" }, "Cube").getValue();
    stage->write(std::vector<std::string>{ "/World/A", "/World/B" }, "size",
                 isaacsim::common::array::Array(std::vector<double>{ 1.0, 2.0 })).getValue();
    auto sizes = stage->read(std::vector<std::string>{ "/World/A", "/World/B" }, "size");

For numeric writes to a non-array scalar or vector attribute, the context broadcasts values
according to the declared attribute type. It writes a single value to every path. It splits flat
values into one row per path. The OVStage backend infers the type from the stored value. A single
string, or a one-element string list, is also written to every path. Array attributes are not
broadcast: their values hold one array per path along the first axis, such as ``(paths, K, 3)``
for a ``point3f[]``, and a write fails with ``INVALID_ARGUMENT`` when a path's array is not a whole
number of elements, such as five floats. OVStage also takes each path's elements flattened into one
row, such as ``(paths, 3K)``, matrices as ``(paths, K, 4, 4)``, and the ``(paths, K, 1)`` shape it
reads scalar arrays in; OpenUSD takes none of these. On OVStage, a write whose values name their
type (``Values::setTypeName``, such as ``matrix4d`` or ``float_array``) first creates the attribute
with that type on the prims that lack it. The broadcast is a divergence from the OV Sim reference,
which takes one row per path; the simulation context's documentation lists it with the other
differences from the reference.

A path-list read of a prim that does not exist, or that lacks the attribute's value, fails with
``StatusCode::eInvalidArgument``, as a shorter result would shift its rows. The failure names the
first such path and what was absent in its details, which
``isaacsim::common::interfaces::details::isAbsent()`` tests. Structural operations on a missing prim
keep ``StatusCode::eNotFound``, and a write to a missing prim fails with
``StatusCode::eNotSupported``, as a write does not create prims.

A path-list read returns one row per prim, so a read of an array attribute whose arrays differ in
length across the prims, such as the ``points`` of meshes with different vertex counts, fails with
``StatusCode::eInvalidArgument`` on either backend. Its details hold ``incompatible_rows``, which
``isaacsim::common::interfaces::details::isIncompatibleRows()`` tests, and the ``attribute``; read
such prims one at a time. On OVStage, a read over prims that store the attribute in different element
types or shapes, such as ``float3`` beside ``double3``, fails with ``StatusCode::eInvalidArgument``
and the ``attribute`` too; roles of one layout, such as ``point3f[]`` beside ``float3[]``, read
together.

Text reads name the stored type when every row stores the attribute with the same type, for one
prim or many, such as ``token``, ``asset`` or ``token_array``
(``isaacsim::common::interfaces::Values::getTypeName()``). On OpenUSD, an unauthored schema
attribute counts as its declared type, so a prim that shows only a schema's ``string`` fallback is
a string row. When rows store different text types, a Python ``read_typed()`` refuses the read with
``StatusCode::eInvalidArgument``, ``incompatible_rows`` and the ``attribute``, and ``read()``
returns the values with no type. On OVStage, a populated ``string`` beside a ``token`` of the same
name reads as ``token``, and on its own may read as ``uint64`` dictionary ids with no type (known
issues of OVStage strings).

``isA`` checks whether each prim is, or derives from, a schema type, and ``hasApi`` whether an API
schema is applied, one flag per path:

.. code-block:: cpp

    auto cubes = stage->isA("/World/A", "Cube");
    auto rigid = stage->hasApi("/World/A", "PhysicsRigidBodyAPI");

Reads and writes at an explicit time, and operations the backend does not supply, fail with
``StatusCode::eNotSupported``.

.. _isaacsim-context-usd-api-cpp-generated-attributes:

Generated attributes
====================

The context computes generated attributes from the stage. You do not author them. The read-only ones
are also readable on the pseudo-root ``/``:

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Attribute
     - Value
   * - ``usd-prim-type``
     - Type name (string, empty for the pseudo-root).
   * - ``usd-parent``
     - Parent path (string, empty for the pseudo-root).
   * - ``usd-children``
     - Child paths (string list).
   * - ``usd-schemas``
     - Applied API schemas (string list).
   * - ``xform:local:translation``, ``xform:local:orientation``, ``xform:local:scale``
     - Local transform, shaped (N, 3), (N, 4), and (N, 3). Readable and writable.
   * - ``xform:world:position``, ``xform:world:orientation``
     - World pose, shaped (N, 3) and (N, 4). Readable and writable.
   * - ``xform:op-order:reset``
     - Write-only: any value resets each prim to the canonical transform operation
       order. The pose is not preserved: values of removed rotation and matrix
       operations are discarded. Requires the OpenUSD backend; on OVStage the
       write fails.
   * - ``omni:xform``
     - Local transform matrix, shaped (N, 16). Readable and writable. OpenUSD
       backend only; OVStage stores it.
   * - ``omni:fabric:worldMatrix``
     - Local-to-world transform matrix, shaped (N, 16), honoring transform stack
       resets. Read-only, and also readable on the pseudo-root and on prims that
       are not Xformable. OpenUSD backend only; OVStage stores it.
   * - ``omni:resetXformStack``
     - Whether the prim ignores its ancestors' transforms, shaped (N, 1) bool,
       false for a prim that is not Xformable. Readable and writable: a write
       adds or removes ``!resetXformStack!`` in ``xformOpOrder``. OpenUSD backend
       only; OVStage stores it.

The ``xform:*`` attributes are extras of this context, which the OV Sim Data API does not define:
its data model has no transform operation stack. Use them with the OpenUSD backend for authoring.
The OVStage backend reads them, but a simulation running over its stage does not take them, so
code meant for either backend writes ``omni:xform`` and ``omni:resetXformStack`` instead.

The transform attributes apply to Xformable prims and use quaternions in xyzw order. Writes must use
the canonical transform operation order ``[translate, orient, scale]``. They broadcast a single
value. ``omni:resetXformStack`` is writable too: on OpenUSD a write adds or removes ``!resetXformStack!`` in
a prim's ``xformOpOrder``, and on OVStage it is an ordinary attribute that a writer seals together
with ``omni:xform``.

The ``omni:`` attributes give an OpenUSD stage the transform attributes that OVStage stores, so a
client reads and writes transforms the same way on either backend. Matrices are float64, row-major
in USD's row-vector convention, with the translation in the last row. A write of ``omni:xform``
factors each matrix into the translate, orient and scale operations and drops shear.

.. code-block:: cpp

    auto children = stage->read("/", "usd-children");

    // Pose writes require the canonical operation order: reset it first.
    auto reset = stage->write("/World/A", "xform:op-order:reset", isaacsim::common::array::Array(true));
    auto moved = stage->write("/World/A", "xform:world:position",
                              isaacsim::common::array::Array(std::vector<double>{ 0.0, 0.0, 1.0 }));

Parameters
==========

The ``stage`` provider exposes the stage metadata of the OpenUSD backend. Numeric parameters are
stored in single precision and read back as doubles:

.. code-block:: cpp

    stage->setParameter("stage", "time-codes-per-second", 30.0).getValue();
    stage->setParameter("stage", "up-axis", std::string("Z")).getValue();
    auto rate = stage->getParameter("stage", "time-codes-per-second");

Supported names are ``meters-per-unit``, ``kilograms-per-unit``, ``up-axis``, ``start-time-code``,
``end-time-code`` and ``time-codes-per-second``. Simulation stages are Z-up, in meters and
kilograms, so ``up-axis`` accepts only ``"Z"``, and ``meters-per-unit`` and ``kilograms-per-unit``
only 1. Other values fail with ``StatusCode::eInvalidArgument``.
