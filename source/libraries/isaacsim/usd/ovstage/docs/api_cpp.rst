..
   SPDX-FileCopyrightText: Copyright (c) 2026, NVIDIA CORPORATION. All rights reserved.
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

.. _isaacsim-usd-ovstage-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/usd/ovstage/Usd.hpp``. Link ``isaacsim::usd-ovstage``. All declarations are in
the ``isaacsim::usd::ovstage`` namespace.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/Usd.hpp>
    #include <cmath>

    using namespace isaacsim::usd::ovstage;

The :ref:`createStage <isaacsim-usd-ovstage-api-cpp-stage>` and :ref:`openStage
<isaacsim-usd-ovstage-api-cpp-stage>` functions return an opaque ``int64_t`` handle that identifies
the stage. Pass this handle to every subsequent call. A value of ``-1`` indicates failure or an
invalid stage.

.. _isaacsim-usd-ovstage-api-cpp-stage:

Stage
=====

``createStage`` and ``openStage`` return an opaque stage identifier. Every other function in this
section takes that identifier as its first argument. All prim paths are absolute ``SdfPath`` strings
(for example, ``"/World/Prim"``).

.. code-block:: cpp

    // Create a new, empty in-memory stage.
    int64_t stageId = createStage();

    bool valid = isStageValid(stageId);

Use ``openStage("/path/to/scene.usd")`` to load a scene into memory. Closing the stage discards
in-memory changes. To save an edited scene to disk, use :ref:`OpenUSD <isaacsim-usd-openusd-api-cpp-stage>`.

Simulation stage convention
---------------------------

A simulation takes only a stage that is Z-up, with ``metersPerUnit = 1`` and
``kilogramsPerUnit = 1`` (see :ref:`isaacsim-libraries-conventions-stages`). The stage holds this
metadata on its root prim, in the ``usd-metadata:upAxis``, ``usd-metadata:metersPerUnit`` and
``usd-metadata:kilogramsPerUnit`` attributes. ``openStage`` and ``importStageFromString`` copy them
from the source's root layer, with the USD fallbacks for fields that it does not author. A stage
from ``createStage`` holds none of them. Include ``isaacsim/usd/ovstage/StageConvention.hpp`` for
these functions:

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/StageConvention.hpp>

    // An empty stage that holds the convention, written and sealed at ordinal 1.
    int64_t simulationStageId = createSimulationStage();

    // The check of USD contexts and simulations: INVALID_ARGUMENT, and an error log,
    // for another stage.
    isaacsim::common::interfaces::Result<void> checked = checkSimulationStage(simulationStageId, "Stage");

    // The check of a stage parameter value of the USD contexts, before it is authored.
    isaacsim::common::interfaces::Result<void> unit = checkStageParameter("meters-per-unit", 0.01);
    closeStage(simulationStageId);

The check reads an absent attribute as the USD fallback: Y-up and ``metersPerUnit = 0.01`` are
refused, and ``kilogramsPerUnit = 1`` is accepted. It refuses an attribute that does not hold one
token, for the up axis, or one number, for a unit, as unreadable. Nothing checks the attributes
after a stage is made, so do not change them. Python has no binding for ``createSimulationStage``:
``make_usd_context(Backend.OVSTAGE).create()`` of ``isaacsim.context.usd``, without a source,
makes such a stage.

Population
----------

A physics engine registers the OVStage population descriptions of the data it reads under its name. Stages opened
or imported later hold that data from the start; ``applyPopulation`` populates it into a stage imported before,
which a simulation does for its physics engine when it starts.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/WorldState.hpp>

    // The descriptions are copied; owner keeps what they point at alive, or null for static data.
    registerPopulation("physx", ovphysx_get_physics_population_desc(), 1);

    // Rewrites the attributes the descriptions select from USD; false if already applied or the stage was created.
    bool populated = applyPopulation(stageId, "physx");
    std::vector<std::string> applied = getAppliedPopulations(stageId); // { "physx" }

    // As a simulation host does before it starts a participant's engine, with failures as a status.
    isaacsim::common::interfaces::Result<void> ensured = ensureStagePopulation(stageId, "physx");

    unregisterPopulation("physx");

Authoring prims
---------------

.. code-block:: cpp

    // Define a prim, creating any missing ancestors as untyped prims.
    definePrim(stageId, "/World/Prim", "Xform");

    // movePrim is not supported by OVStage and always throws std::logic_error.

    // Remove a prim; its descendants are kept and must be removed separately.
    bool removed = removePrim(stageId, "/World/Prim");

Traversal
---------

``traversePrim`` visits every prim in the subtree rooted at ``path``. Return ``false`` from the
callback to stop early:

.. code-block:: cpp

    traversePrim(stageId, "/World",
        [](const std::string& primPath) -> bool
        {
            // process primPath ...
            return true; // continue
        });

    // Find prims whose full path starts with a match of an ECMAScript regular expression.
    std::vector<std::string> matches =
        findMatchingPrimPaths(stageId, ".*Prim.*", /*traverse=*/true);

Stage representation
--------------------

``generateStageRepresentation`` produces a human-readable summary of the stage hierarchy. Supported
``mode`` values are ``"tree"`` (indented parent-child tree) and ``"list"`` (flat list of paths):

.. code-block:: cpp

    std::string tree = generateStageRepresentation(stageId, "tree");
    std::string list = generateStageRepresentation(stageId, "list");

.. _isaacsim-usd-ovstage-api-cpp-sdfpath:

SdfPath
=======

.. code-block:: cpp

    bool validPath = isValidPathString("/World/Prim");    // true
    bool invalidPath = isValidPathString("/World//Prim"); // false

.. _isaacsim-usd-ovstage-api-cpp-prim:

Prim
====

Validity and hierarchy
----------------------

.. code-block:: cpp

    bool exists   = isPrimValid(stageId, "/World/Prim");
    std::string name     = getName(stageId, "/World/Prim");   // "Prim"
    std::string typeName = getTypeName(stageId, "/World/Prim"); // e.g. "Xform"
    std::string parent   = getParent(stageId, "/World/Prim");   // "/World"
    std::vector<std::string> children = getChildren(stageId, "/World");

Schema type and API schemas
---------------------------

``isA`` tests whether a prim's type is or derives from a given schema type. ``hasApi``,
``applyApi``, and ``removeApi`` operate on applied API schemas. Pass a non-empty ``instanceName``
for multiple-apply schemas:

.. code-block:: cpp

    bool isMesh = isA(stageId, "/World/Mesh", "Mesh");

    bool hasPhysics = hasApi(stageId, "/World/Prim", "PhysicsRigidBodyAPI");

    // Single-apply API schema.
    applyApi(stageId, "/World/Prim", "PhysicsRigidBodyAPI");

    // Multiple-apply API schema (e.g. material binding).
    applyApi(stageId, "/World/Prim", "MaterialBindingAPI", "preview");
    removeApi(stageId, "/World/Prim", "MaterialBindingAPI", "preview");

    std::vector<std::string> schemas = getAppliedSchemas(stageId, "/World/Prim");

.. _isaacsim-usd-ovstage-api-cpp-attribute:

Prim Attribute
==============

Creating and removing attributes
---------------------------------

.. code-block:: cpp

    // Declare a "float" attribute named "mass" on the prim; it has no value until its first write.
    bool created = createPrimAttribute(stageId, "/World/Prim", "mass", "float");

    // Remove it.
    bool attributeRemoved = removePrimAttribute(stageId, "/World/Prim", "mass");

``createPrimAttribute`` records the declared type in a ``mass-type`` token attribute and writes no
value, so ``hasPrimAttributeValue`` is false and reads report the attribute absent until the first
write, which takes the declared type. ``removePrimAttribute`` removes the value and the record.

Inspecting attributes
----------------------

.. code-block:: cpp

    std::string attributeTypeName =
        getPrimAttributeTypeName(stageId, "/World/Prim", "mass"); // "float"

    std::vector<std::string> attrNames =
        getPrimAttributeNames(stageId, "/World/Prim");

``getPrimAttributeNames`` lists the values the prim holds, authored or populated, and leaves out
relationships, hidden names, and OVStage's storage of property metadata and declared types. Unlike
OpenUSD, it leaves out attributes without a value, lists values that OVStage and the rendering
domain store for their own use, such as ``omni:fabric:worldMatrix``, and always sorts by byte value,
ignoring an authored ``propertyOrder``. The header lists each difference.

Reading and writing values
---------------------------

``getPrimAttributeValues`` and ``setPrimAttributeValues`` operate on multiple prims in a single call
to minimize round trips:

.. code-block:: cpp

    std::vector<std::string> cubePaths = { "/World/Cube1", "/World/Cube2" };

    // Read "size" from both prims.
    auto values = getPrimAttributeValues(stageId, cubePaths, "size");

    if (auto* arr = std::get_if<array::Array>(&values))
    {
        // Numeric attribute - process arr ...
    }

    // Write new values to both prims.
    array::Array newSizes(std::vector<float>{ 1.0f, 2.0f });
    std::vector<bool> success = setPrimAttributeValues(stageId, cubePaths, "size", newSizes);

An ``extent``, which population stores as six doubles, reads and writes as the ``float3[]``
OpenUSD declares, two float points per prim:

.. code-block:: cpp

    // float32 of shape (2, 2, 3): each prim's minimum point, then its maximum.
    auto extents = std::get<array::Array>(getPrimAttributeValues(stageId, cubePaths, "extent"));
    std::string extentType = getPrimAttributeTypeName(stageId, "/World/Cube1", "extent"); // "float3[]"
    // Numeric points of that shape are stored as six doubles.
    setPrimAttributeValues(stageId, cubePaths, "extent", extents);

.. _isaacsim-usd-ovstage-api-cpp-xform:

Xform
=====

All Xform functions operate on **Xformable** prims (for example, ``Xform`` and ``Mesh``).
Translations and positions use ``[x, y, z]`` order. Orientations are quaternions in
``[x, y, z, w]`` order. Scale vectors use ``[sx, sy, sz]`` order.

Scales
------

.. code-block:: cpp

    std::vector<std::string> paths = { "/World/A", "/World/B" };
    for (const auto& path : paths)
    {
        if (!isPrimValid(stageId, path))
        {
            definePrim(stageId, path, "Xform");
        }
    }

    // Read local scales - returns an Array of shape (N, 3).
    array::Array scales = getXformLocalScales(stageId, paths);

    // Write local scales - preserves the existing local translation and rotation.
    array::Array newScales(std::vector<std::vector<double>>{ { 2.0, 3.0, 4.0 },
                                                             { 5.0, 6.0, 7.0 } });
    setXformLocalScales(stageId, paths, newScales);

Local poses
-----------

``getXformLocalPoses`` returns a tuple of two arrays: the translations (shape ``(N, 3)``) and the
orientations (shape ``(N, 4)``).

``setXformLocalPoses`` accepts optional translations and orientations. Pass ``std::nullopt`` to
leave a component unchanged. The function always preserves the existing local scale.

.. code-block:: cpp

    // Read local poses.
    auto [translations, orientations] = getXformLocalPoses(stageId, paths);
    auto t = translations.get<std::vector<std::vector<double>>>();  // [x, y, z]
    auto q = orientations.get<std::vector<std::vector<double>>>(); // [x, y, z, w]

    // Write both translation and orientation.
    array::Array newTranslations(std::vector<std::vector<double>>{ { 1.0, 2.0, 3.0 },
                                                                   { 4.0, 5.0, 6.0 } });
    array::Array newOrientations(std::vector<std::vector<double>>{ { 0.0, 0.0, 0.0, 1.0 },
                                                                   { 0.0, 0.0, 0.0, 1.0 } });
    setXformLocalPoses(stageId, paths, newTranslations, newOrientations);

World poses
-----------

``getXformWorldPoses`` returns the same tuple layout as ``getXformLocalPoses`` but in world space.
``setXformWorldPoses`` calculates the necessary local transform that puts the prim at the requested
world pose. The function preserves the existing local scale.

.. code-block:: cpp

    // Read world poses.
    auto [positions, worldOrientations] = getXformWorldPoses(stageId, paths);

    // Move both prims to new world positions, keeping their current orientations.
    array::Array newPositions(std::vector<std::vector<double>>{ { 10.0, 0.0, 0.0 },
                                                                {  0.0, 5.0, 0.0 } });
    setXformWorldPoses(stageId, paths, newPositions, std::nullopt);

    // Set world orientation only.
    const double s = std::sqrt(2.0) / 2.0;          // 90° around Z
    array::Array zRotation(std::vector<std::vector<double>>{ { 0.0, 0.0, s, s } });
    setXformWorldPoses(stageId, { "/World/A" }, std::nullopt, zRotation);

Transform matrices
------------------

``getXformLocalMatrices`` and ``getXformWorldMatrices`` return one row-major 4x4 matrix per prim
as an array of shape ``(N, 16)``, in USD's row-vector convention. The local matrix is the prim's
``omni:xform``, the identity without one. The world matrix composes the ancestors' local matrices
and honors ``omni:resetXformStack``, which ``getXformResetXformStacks`` reads and
``setXformResetXformStacks`` writes, skipping flags that already hold; a prim that is not Xformable
can only be set not to reset.
``setXformLocalMatrices`` writes ``omni:xform`` as given, shear included, and records it as an
authored transform. It refuses a matrix that is not finite, not affine (last column (0, 0, 0, 1)) or
singular; a generic write of ``omni:xform`` refuses the first two and stores a singular one. The
OpenUSD backend instead factors each matrix into translate, orient and scale ops.

.. code-block:: cpp

    array::Array locals = getXformLocalMatrices(stageId, paths);
    array::Array worlds = getXformWorldMatrices(stageId, paths);
    std::vector<bool> resets = getXformResetXformStacks(stageId, paths);
    setXformResetXformStacks(stageId, paths, resets);
    setXformLocalMatrices(stageId, paths, locals);

.. _isaacsim-usd-ovstage-api-cpp-world-state:

World state
===========

Include ``isaacsim/usd/ovstage/WorldState.hpp`` for ordinal-addressed reads and writes, used by
simulation hosts to exchange data between participants. A ``WorldState`` borrows an open stage: the
caller keeps the stage open for the lifetime of the ``WorldState``.

Every value is stored at an ordinal. It becomes readable when the write floor covers that ordinal.
OVStage keeps only the latest value of each attribute. A read at an ordinal older than a retained
later value returns ``eOutOfRange``. It does not return the newer value. HAS and applied-schema
predicates select prims by their current membership, also at an earlier ordinal, so such a selection
can include prims that gained the attribute or schema later and miss prims that lost it, were
removed or were retyped since. List the paths for the exact prims at that ordinal.

Reads and writes report failures as ``isaacsim::common::interfaces::Result`` values. They support
numeric and text values. Strings, tokens, prim paths, and assets use a list of strings. Arrays of
these types use a list of string lists. A string attribute holds a scalar unless you write an array
to it. Values that a native engine stored in GPU memory are copied to the host after their CUDA
work completes.

Declared string names
---------------------

OVStage population stores a ``string`` or ``string[]`` value as dictionary ids in the ``uint64``
layout, without a text semantic. The string names that Isaac's own schemas declare, listed in
``data/declared_strings.txt`` (``isaac:description``, ``isaac:namespace``, ``isaac:version``,
``isaac:source``, ``isaac:changelog``, ``isaac:nameOverride``, ``isaac:Description``,
``isaac:NameOverride`` and ``omni:sensor:modelName``), read as text on every prim:

- ``getPrimAttributeValues()`` and ``WorldState`` reads, including timestamped, changed-since and
  change reads, give strings, named ``string``, or string lists for ``isaac:changelog``, named
  ``string_array``. ``getPrimAttributeTypeName()`` names them ``string`` or ``string[]``.
- Id 0 reads as ``""``. A nonzero id that names no string of the stage fails with
  ``eInvalidArgument``, so a ``uint64`` that a user authored under one of these names reads as text
  only when it is a valid id.
- Byte strings, such as a value written as text after load, and ids of one name read together as
  one ``string`` result.
- The declared rank applies only to id rows: a name populated in the other rank, such as a scalar
  ``isaac:changelog``, reads as ``uint64`` ids, as before.
- Tables and array reads refuse these names as they refuse tokens. ``readCurrentColumns()``
  declines them.
- The ids are decoded from host memory, as other text is: a row of ids that a device holds fails
  with ``eNotSupported``. Writes stage these names on the CPU.
- On prims without the declaring schema, population keeps the first definition's form of a name:
  where one prim stores ``string`` and a later one ``token`` under a declared name, both read as
  ``string``; in the other order both read as ``token``. A prim with the declaring schema keeps the
  schema's ``string``, and a ``token`` authored under the name there is not populated.

Other populated strings keep their ids and read as ``uint64`` numbers without a type name.

Writes are unchanged. A declared name takes ``uint64`` ids and refuses text, so a value read as
text cannot be written back as text. ``getStoredPrimAttributeTypeName()`` names the stored layout,
``uint64``, by which writers lay out values.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/WorldState.hpp>

    namespace interfaces = isaacsim::common::interfaces;

    auto state = WorldState::create(stageId).getValue();
    const uint64_t ordinal = state->getWriteFloor().getValue() + 1;
    state->write(std::vector<std::string>{ "/World/A", "/World/B" }, "mass",
                 interfaces::Values(array::Array(std::vector<float>{ 1.0f, 2.0f })), ordinal).getValue();
    state->advanceWriteFloor(ordinal).getValue();

    // Rows follow the requested order, including repeated paths.
    auto masses = state->read(std::vector<std::string>{ "/World/B", "/World/A" }, "mass", ordinal);

    // Direct children of each prim, one list of paths per prim; the hierarchy is not versioned.
    auto childLists = state->read(std::string("/World"), WorldState::s_kChildrenAttribute, ordinal);

A running simulation has exclusive use of its stage. During this time, the library's
authoring functions throw ``std::logic_error``. The simulation calls ``registerRunAccess()``
(``RunAccess.hpp``) to register an ``IRunAccess`` for the stage. It supplies the ``WorldState``
that takes exclusive use and the simulation that marks activations. This simulation is the
owner passed to ``ActivationScope`` and ``markActivation()``.

While that ``WorldState`` has exclusive use, ``findRunInput()`` returns the registered access.
It can accept or reject attribute values as input to the run. Otherwise ``findRunInput()``
returns null, including when another ``WorldState`` publishes with ``publishExclusive()``.

Each period of exclusive use has a new ``runInputId()``. The stage structure stays fixed
during that period, so callers can reuse cached structure information while the ID stays
the same. Only one simulation can register access to a stage at a time. Registration ends
when the handle is reset or destroyed, the ``WorldState`` is destroyed, or the stage closes.

``lookupRunAccess()`` returns the registered access and the calling thread's activation
in any simulation state, including before startup and during a pause. A context or other
caller outside the simulation takes a ``RunLease`` for each call.

- Outside an activation, call ``IRunAccess::acquire()``. The lease prevents publication
  and delays the start of a new run while the simulation is idle.
- Inside an activation, call ``IRunAccess::enterActivation()``. This only counts the call
  so that ``close()`` waits for it.

``RunLease::isRunning()`` reports whether the run was in progress when ``acquire()`` took
the lease. If so, the engine can advance between calls. Only published data is consistent.

A pending publication takes priority over new leases. A thread with no lease for this
simulation waits in ``acquire()``. This prevents repeated requests from delaying publication
indefinitely. A thread that already holds a lease can acquire another without waiting for
the publication that needs its lease to end.

Release the lease before waiting for the simulation to start, pause, close, or perform
another operation.

Use ``readPublished()`` or ``readPublishedAttributes()`` to read the ``WorldState`` that
registered the access. Hold a lease or read inside an activation because native participants
can write directly to the stage. A native participant cannot make this call itself while
it has exclusive use of the stage.

Without a time, the functions read the latest sealed state. With a time, they read the state
after that time's activations. A timed read fails with ``StatusCode::eOutOfRange`` if any
of the following conditions apply.

- The simulation has yet to record a time mapping.
- The requested time is beyond the sealed state.
- A requested value changed after that time. ``WorldState`` keeps only the latest value.

The simulation calls ``RunAccessRegistration::recordTimeMapping()`` at startup and whenever
the pipeline grows. Each ``RunTimeSegment`` specifies a starting time, its ordinal, and the
number of pipeline positions from that point on. ``checkTimeMapping()`` validates the mapping.
The conversion functions are ``findRunSegment()``, ``getSegmentOrdinal()``,
``getRunCycleEnd()``, and ``getRunTimePoint()``.

``readPublished()`` also reports each value's publication time. It can read the progression
values ``__sp:timeZeroOrdinal`` and ``__sp:roleCount`` of ``/__sp`` directly from the
mapping without a lease. Use ``readProgression()`` to read only these values.

With ``RunPublication::eElsewhere``, only untimed reads of stage structure (``usd-`` attributes)
are available. For example, a joined participant can have a local copy of the stage while the
host publishes the run. Use ``toStageLayout()`` (``StageLayout.hpp``) to arrange returned
values in the same layout as a stage read.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/RunAccess.hpp>
    #include <isaacsim/usd/ovstage/StageLayout.hpp>

    if (const auto access = lookupRunAccess(stageId).access)
    {
        if (const auto lease = access->acquire())
        {
            std::vector<interfaces::Timestamp> published;
            auto masses = toStageLayout(readPublished(stageId, interfaces::Query(std::string("/World/A")), "mass",
                                                      interfaces::Timestamp{ 10'000'000 }, &published));
        }
    }

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/RunAccess.hpp>

    if (const auto run = findRunInput(stageId))
    {
        // Input to the run's next step; a time instead takes it then, and writeInputBatch() takes several at once.
        auto queued = run->writeInput(interfaces::Query(std::vector<std::string>{ "/World/A" }), "mass",
                                      interfaces::Values(array::Array(std::vector<float>{ 3.0f })), std::nullopt);
    }
    else
    {
        // No simulation takes the write: author the value directly, which throws while another WorldState
        // holds exclusive use.
    }

A write can wait for a publication to finish. A pause can wait for activations to end.
Both use ``runBlockingWait()`` (``BlockingWait.hpp``), which calls the hook installed with
``exchangeBlockingWaitHook()``.

Whichever Python module loads first, ``isaacsim.usd.ovstage`` or ``isaacsim.simulation``,
installs a hook that releases the interpreter lock during the wait. This lets a native
participant run Python while a Python caller waits for publication. Python subinterpreters
are unsupported.

- Before waiting, release any lock that a thread holding the interpreter lock might need.
- The run copies input values before waiting because another Python thread might change
  a Python-owned buffer. Client prim methods use array arguments in place across these waits.
  See :ref:`isaacsim-client-prims-stage-and-prims`.

The simulation marks participant calls with an ``ActivationScope`` (``ActivationScope.hpp``).
Its ``ActivationKind`` is exclusive for native participants, which have exclusive use of the
stage, and shared for other participants. ``markActivation()`` marks an application participant's
thread until its activation ends.

``findActivationOf()`` reports the calling thread's innermost activation for a simulation.
The simulation uses this information to reject a native participant's call if it would wait
for that same participant to return.

If participants publish body poses through a ``WorldState``, call ``recordTransformJournal()``
on that object before its first write. It then records each numeric ``omni:xform`` write at
its ordinal. Before sealing the ordinal, ``advanceWriteFloor()`` writes the recorded poses
to a transform journal. Renderers can read those poses directly from the journal.

A prim qualifies only if this ``WorldState`` last set ``omni:resetXformStack`` to true
and no ``WorldState`` on the stage has written the reset since then. A later reset excludes
the prim. Even a reset by the same object at a later unsealed ordinal excludes the prim
until that ordinal is sealed.

Renderers read omitted transforms from the stage. If a journal omits a written transform,
the stage input record marks a pose break at that ordinal. An ordinal gets no journal if the
list of prims is empty or names a prim twice.

The journal cannot detect the following changes by another writer. They are unsupported.

- Another ``WorldState`` writes the reset at the same ordinal as this object.
- A writer removes a journaled prim and defines it again.
- A writer clones a prim onto the journaled path.

.. _isaacsim-usd-ovstage-api-cpp-stage-input-record:

Stage input record
------------------

Call ``recordStageInputs()`` on the ``WorldState`` the host uses to seal writes.
Renderers use the record to check whether an incremental read could miss changes since
their last read.

Each seal that advances the write floor stores the record at the sealed ordinal, after the
transform journal and before advancing the floor. The typeless prim ``/_IsaacSimStageInputs``
holds the record in ``_isaacsim:stageInputWatermarks``, an ``int64[5]`` with shape ``[1, 5]``.

.. list-table::
   :header-rows: 1
   :widths: 10 25 65

   * - Index
     - Value
     - Meaning
   * - 0
     - Version
     - ``1``; a record of version ``0`` was abandoned with its seal and holds nothing to rely on.
   * - 1
     - Sealed ordinal
     - The ordinal of the seal that wrote the record. A reader relies on the record only within the
       bounds of the reader rule below.
   * - 2
     - Range break
     - The newest ordinal of a write that change-range reads may miss, such as a population update.
   * - 3
     - Pose break
     - The newest ordinal of a write that changes scene input other than by continuing the run's
       transform journal. A ``WorldState``'s own transform writes and transform journals raise it;
       only native outputs recorded as ``ForeignWriteKind::eContinuedTransformJournal`` leave it
       unchanged.
   * - 4
     - Structure break
     - The newest ordinal of a write that may add or remove a prim, give a prim an attribute's first
       value, or change a type, schema or parent.

Each break ranges from zero to the sealed ordinal. The range break cannot exceed either
the pose break or the structure break.

**Writes through WorldState.** A scene input write raises the pose break. It also raises
the structure break if the stored attribute name starts with ``usd-`` or the object cannot
confirm that every affected prim already has a value for that attribute.

The object can confirm that a prim and attribute pair has a value from a sealed value or
its own write. A clone target's values remain unknown until written. The following events
can invalidate what the object knows about existing values.

- A foreign write that raises the structure break, except ``eRecreatedValues``.
- Authoring, a seal that may cover any writer, or a native floor advance that no writer recorded.
- The start of exclusive use, or a clone or removal by another ``WorldState``.

**Pending changes.** A clone can copy a value written at a later ordinal. Until the floor
advances to cover the clone, every write at or after the clone's ordinal that raises the
pose break also raises the structure break. This includes writes reported later through
``recordForeignWrites()``. The same rule applies to removals and to foreign writes or
authoring that can remove pairs.

Clones and removals raise the structure break. An object's first transform journal also
raises it because the journal can create a prim. This applies again to the first journal
after a clone, removal, or other change that may invalidate the object's knowledge of
existing values.

**Arrays and outputs.** Canceling a multi-array sample of scene input with ``cancelArrays()``
counts as a removal. A later sample supplies the pair's first value. The record tracks retained
multi-array values through their native token column. Resolve the tokens through ``WorldState``
to read those values.

Writes to attributes that contain no scene input raise no breaks. Examples include rendered
frames, sensor frames or outputs, and viewport picks. Canceling samples only for these
attributes also raises no breaks.

**Other writers.** Pass an ``isaacsim::common::ovstage::ForeignWriteKind`` to
``recordForeignWrites()`` to describe what a writer outside ``WorldState`` may have changed.

- ``eStructure`` and ``eRecreatedValues`` raise the pose and structure breaks.
- ``eExistingValues`` raises the pose break. It can also raise a structure break if
  a pending clone copied the value before the writer reported the change.
- ``eContinuedTransformJournal`` and ``eNoSceneInput`` raise no breaks.
- A write without range history raises all three breaks.

Authoring operations such as ``definePrim()`` raise the pose and structure breaks. They
raise the range break only if a change-range read can miss the update, as with population.

**Seals.** A seal that may cover any writer (``SealedWrites::eUnknown``), a native floor
advance that no writer recorded, and the first seal after ``beginExclusiveUse()`` each
raise all three breaks. The first appearance of the record itself raises the structure break.

Use ``eRecreatedValues`` when the writer updates pairs that had values when it read its
input but may have lost them since. The write can restore those pairs. It removes none.

``hasPresenceChangeSince()`` checks for writes that could remove pairs at or after a given
ordinal, including writes awaiting a seal. It covers clones, removals, authoring, seals that
may cover any writer, and native floor advances that no writer recorded. It also covers
foreign ``eStructure`` writes, writes without range history, and every ordinal until the
first seal after ``beginExclusiveUse()``.

Both the simulation host and a process that joins a remote simulation perform this check
for native outputs that report ``eExistingValues`` or a continued transform journal.
Start the check at the beginning of the input window for the participant's first activation
after its previous output that wrote scene input. Include activations that published nothing
or reported no native writes.

If the check detects a possible removal, the host records the output as ``eRecreatedValues``.
For example, a pose update from physics can recreate a prim that another writer removed.
Other output kinds keep their original classification. Since the update removes nothing,
it does not by itself cause another participant's next output to count as ``eRecreatedValues``.

Before submitting a foreign write at ordinal ``M``, seal every ordinal below ``M`` that
a clone or removal can use. A clone can copy a value written at a later ordinal. If the
clone is sealed before the write is reported, it cannot count that value as its first.

- In ``LocalExecution``, native activation at ``M`` starts only after the simulation seals
  input ``M - 1``. Clones publish under the publication lease.
- A process that joins a remote simulation seals each activation's input on its own stage
  before ``executeNative()``. It records the participant's initialization or output before
  sealing that ordinal.

A reader that last read the scene at ordinal ``P`` and reads it now at ``N`` follows this rule:

1. Read the write floor ``F0``, then the record, then the write floor ``F1``.
2. Rely on the record only when it is well formed, ``F0 <= sealed <= F1``, and
   ``sealed >= N > P``. A record above ``F1`` is of no seal that happened, such as one whose
   floor advance failed. Seals that write no record, such as a seal whose record write failed, a
   seal through a ``WorldState`` that did not call ``recordStageInputs()``, authoring and native
   seals, leave an older record visible, which says nothing about the ordinals after it and is
   below ``F0``.
3. A read of the writes in ``(P, N]`` stays complete when the breaks it depends on are at most
   ``P``.
4. Keep ``N``, the ordinal the scene was read at, as the last read, not the record's sealed
   ordinal, so the next read checks the record from the point the scene was read at.

The record indicates which writes a read of ``(P, N]`` could miss. Check separately whether
OVStage retains the history for that interval. OVStage keeps changes for a limited number
of seals. If the interval spans more seals than OVStage retains, read the entire scene.
This can happen if several participants seal every activation or the reader runs less often
than the writers.

If the record write fails, the seal normally continues. Readers can distinguish the current
record from an older one. If the stage already has a record at that same ordinal, the seal
fails instead. Readers could mistake the previous record for the current one.

If the floor fails to advance after the record write, the library rewrites the record with
version ``0``. If this also fails, the library blocks publication on the stage as
``blockPublication()`` does. All subsequent seals fail, including those already waiting.

Only seals create the record. ``openStage()`` and ``importStageFromString()`` reject a USD source
that defines ``/_IsaacSimStageInputs`` and return ``-1``, since a record it holds is no seal's.
``WorldState`` writes, clones and removals refuse the prim and the attribute with
``StatusCode::eInvalidArgument``, and this library's authoring functions with
``std::invalid_argument``.

Attribute names that start with ``isaacsim:input:`` are reserved for simulation input in the same
way: ``WorldState`` writes and ``checkWrite()`` refuse them with ``StatusCode::eInvalidArgument``,
this library's authoring functions with ``std::invalid_argument``, and ``openStage()`` and
``importStageFromString()`` reject a source that authors one and return ``-1``. Reads of such names
are not refused. Content that reaches the OVStage instance by other means, such as native OVStage
calls outside this library, is not checked.

The record covers a write only if no seal on the stage overlaps it, the same object's own seals
included: seals may overlap each other, but the caller must not let a write overlap any seal. A
simulation's host serializes all writes and seals of its stage, and so does a process that joined
a simulation hosted elsewhere on its own stage.

The record holds only under this writer contract: during a run on an opted-in stage every stage
write goes through Isaac (WorldState, application publications, or native participants inside
activations that report their writes); raw native writes, scoped floor advances, non-default
admission policies and selective history on that stage are unsupported and may yield stale images.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/WorldState.hpp>

    using isaacsim::common::ovstage::ForeignWriteKind;
    using isaacsim::usd::ovstage::SealedWrites;

    state->recordStageInputs();
    // A native engine changed only the values of existing attributes at the ordinal.
    state->recordForeignWrites(ordinal, false, ForeignWriteKind::eExistingValues);
    // Writes the record at the ordinal, then seals it.
    state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly).getValue();

.. _isaacsim-usd-ovstage-api-cpp-attributes:

Read and write several attributes
=================================

``readAttributes()`` reads several attributes of the given prims with one native read at one sealed
ordinal, so the rows form one consistent state. Prims that do not hold an attribute are left out of
that attribute's rows instead of failing the read; ``AttributeRows::paths`` names the prim of each row.
With a change range, only rows published after ``changedAfter`` are returned, together with the prims
whose attribute was removed in the range; a range the stage no longer retains is refused with
``StatusCode::eOutOfRange``.

``readChanges(after, through, skip)`` reads what was published in a range of ordinals without naming
the prims or attributes: one ``AttributeRows`` per changed attribute that is not hidden or in
``skip``, with the prims each was removed from in ``AttributeRows::removedFrom``. Skipped attributes
are not converted. Runtime multi-array attributes are not read. A caller that knows which
attributes can have changed passes them as ``attributes``, and only those are read, hidden or not.
An empty range is refused with ``StatusCode::eInvalidArgument``, and a range that ends above the write
floor or that the stage no longer retains with ``StatusCode::eOutOfRange``.

``readPhysicsBodyPaths(state, ordinal)`` lists the prims with ``PhysicsRigidBodyAPI`` applied, sorted
by path: articulation links carry it, and kinematic and disabled bodies are included. Static
colliders and plain transforms are not listed. The selection reflects the stage's current structure,
so call it at the current write floor, for example at initialization. A renderer in another process
declares these prims as its inputs.

``writeAttributes()`` validates and converts every attribute before storing any of them at one ordinal.
Seal the ordinal with ``advanceWriteFloor()``, or write inside ``publishExclusive()``, so readers see
every attribute at once. Pass ``SealedWrites::eWorldStateOnly`` to either when only ``WorldState``
objects write the sealed ordinals, so reads of publication ordinals keep older values exact.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/WorldState.hpp>

    using isaacsim::usd::ovstage::AttributeWrite;
    using isaacsim::usd::ovstage::WorldState;

    // Two stages the caller owns; the destination already holds the prims.
    auto source = WorldState::create(sourceStageId).getValue();
    auto destination = WorldState::create(destinationStageId).getValue();

    const auto floor = source->getWriteFloor().getValue();
    auto rows = source->readAttributes({ "/World/Body", "/World/Marker" },
                                       { "omni:xform", "physics:mass" }, floor).getValue();

    // Store the prims' local transforms and masses on the other stage as one publication.
    std::vector<AttributeWrite> writes{
        { rows[0].paths, rows[0].attribute, rows[0].values },
        { rows[1].paths, rows[1].attribute, rows[1].values } };
    auto written = destination->publishExclusive(
        [&](uint64_t ordinal) { return destination->writeAttributes(writes, ordinal); });

Values name their declared type, such as ``matrix4d`` or ``color3f``, when native storage identifies
it; a write that declares a type creates new attributes with it.

Pass ``publicationOrdinals`` to ``read()`` to get the publication ordinal for each prim's
value. The stage's ``WorldState`` objects record their own writes, so they can report
exact ordinals even for old values.

Other writers, such as native engines, do not keep this record. Native change reads can
identify their writes while the stage retains the history of which prims changed. For a
value that a native writer may have written before that history, the read reports an upper
bound.

Even within retained history, a write that change reads may miss can limit precision.
This includes a write recorded as such or a native floor advance that no writer recorded.
The upper bound applies to every earlier value, up to the latest change in its column.

By default, ``advanceWriteFloor(ordinal)`` assumes any writer, including population, may
have written at the ordinals it seals. The same upper bound applies to older values.
To preserve exact ordinals for older values when you know all the writers, first record
each foreign writer's ordinal with ``recordForeignWrites()``. Then use
``SealedWrites::eWorldStateOnly``. Each foreign writer counts as having written every
attribute at its ordinal. Its ``ForeignWriteKind`` affects only the
:ref:`stage input record <isaacsim-usd-ovstage-api-cpp-stage-input-record>`.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/WorldState.hpp>

    using isaacsim::common::ovstage::ForeignWriteKind;
    using isaacsim::usd::ovstage::SealedWrites;

    // A native engine wrote at the ordinal; change-range reads miss none of its writes.
    state->recordForeignWrites(ordinal, false, ForeignWriteKind::eStructure);

    // Only WorldState objects and the recorded engine wrote the ordinals this seal covers.
    state->advanceWriteFloor(ordinal, SealedWrites::eWorldStateOnly).getValue();

.. _isaacsim-usd-ovstage-api-cpp-animation:

USD animation
=============

Include ``isaacsim/usd/ovstage/UsdAnimation.hpp``. ``makeUsdAnimation(config)`` creates a ``UsdAnimation``
participant that plays the time-sampled USD animation of a stage imported from USD. Attach it to a simulation before
physics and rendering, at the physics rate, and suspend it together with physics. Initialization samples the start
time; each activation samples the start time plus its own simulation time, so animation and physics stay aligned,
including at time zero. Every time-sampled attribute in the stage's USD population scope advances, such as
transforms, mesh points, visibility and light properties.

Without ``UsdAnimationConfig::startTimeSeconds``, initialization starts at the stage's authored ``startTimeCode``
divided by its ``timeCodesPerSecond``, which population holds on the root prim as ``usd-metadata:startTimeCode`` and
``usd-metadata:timeCodesPerSecond``. Set the start explicitly for a stage that authors ``framesPerSecond`` but not
``timeCodesPerSecond``: OpenUSD then uses ``framesPerSecond``, while the imported metadata holds 24.

.. code-block:: cpp

    #include <isaacsim/usd/ovstage/UsdAnimation.hpp>

    using isaacsim::usd::ovstage::makeUsdAnimation;

    // Sample at the physics rate from the stage's authored start; check the result before use.
    auto animation = makeUsdAnimation({ isaacsim::common::interfaces::RationalRate{ 60, 1 } }).getValue();
    simulation->attachParticipant("usd_animation", animation, 1).getValue();

Close the stage
===============

After the simulation and any borrowed views have released the stage, close the stage you opened:

.. code-block:: cpp

    bool closed = closeStage(stageId);
