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

.. _isaacsim-usd-ovstage:
.. _isaacsim-usd-ovstage-overview:

====================
isaacsim.usd.ovstage
====================

Use ``isaacsim.usd.ovstage`` in C++ to open and close stages, edit prims, query schemas,
and read and write attributes. Its stable binary interface uses integer stage handles and
standard C++ types. You can call it without linking directly to OVStage or passing
``ovstage_instance_t`` or ``ovx_primpath_t`` instances across the interface.

``isA`` and ``UsdContext::isA`` check the prim's exact type, then its populated
``usd-ancestor-types``. When ancestry metadata is absent, they use a built-in
parent table, which includes the OmniSensor types. A present empty ancestor list
is authoritative. Directly authored external types outside the table match only
themselves. Type changes through ``setPrimAttributeValues`` replace stale ancestry
with the new type's ancestors from the table. Assigning the same type preserves the ancestry
metadata. Native writes outside this setter must maintain ancestry metadata themselves.

``isA`` and query predicates on ``usd-prim-type-hierarchy`` use OVStage data and
the fallback table. API hierarchy predicates on ``usd-schemas-hierarchy`` report
``NOT_SUPPORTED``. Literal API membership remains available through ``hasApi``
and ``usd-schemas`` queries. This backend does not link or import application-owned
OpenUSD; population uses OVStage's internal USD runtime.

Applied API schemas
-------------------

To check which API schemas a prim uses, call ``hasApi`` or ``getAppliedSchemas``.
These calls combine two sets of names. ``WorldState`` reads and ``contains`` queries
on ``usd-schemas`` return the same combined set.

* ``usd-schemas`` stores registered schemas from stage population and names applied
  with ``applyApi``.
* ``usd-metadata:apiSchemas`` includes imported names even if the schemas are unregistered,
  such as ``IsaacRobotAPI`` when it is unregistered.

Native readers outside this library, including sensor providers and renderers, see only
``usd-schemas``. If you import an unregistered name or write it directly to
``usd-metadata:apiSchemas``, use ``applyApi`` to make the name visible to those readers,
even if ``hasApi`` already returns true. Both ``applyApi`` and ``removeApi`` update both
sets. Removing ``usd-schemas`` removes both sets.

At startup, stage population reads the schema sets that native code edited before it
writes any changes. If it cannot read a set or determine whether a prim exists, it
fails without writing. A later application retries the operation. ``hasApi`` and
``getAppliedSchemas`` treat an unreadable set as empty.

Prim selection and attributes
-----------------------------

When you select prims by type, with HAS, or without a predicate, ``WorldState`` returns
prims that have a type. These selections never include the root.

When loading USD or calling ``definePrim``, OVStage assigns the reserved type name
``__ovstage_population_untyped__`` to prims without a type. This includes them in selections.
You can select them by that name, but ``usd-prim-type`` returns an empty string.

A ``contains`` predicate on ``usd-schemas`` can also match a prim that has the schema but
no type attribute. In that case, a read of ``usd-prim-type`` reports a missing attribute.

``hasPrimAttributeValue`` checks values stored in the native stage, including zero,
false, empty arrays, and defaults copied during population. It does not resolve
schema defaults absent from directly authored prims.

``createPrimAttribute`` declares an attribute's type. For most names, it stores the type in
a separate token attribute called ``<attribute>-type``. This record uses OV Sim Data API
names such as ``float3_array``. Other World State servers can ignore this convention.

* Before the first write, ``getPrimAttributeTypeName`` returns the declared type,
  ``hasPrimAttributeValue`` returns false, and reads report a missing value.
* On the first write through ``setPrimAttributeValues`` or ``WorldState``, untyped values
  take the declared type. The write fails if the supplied type or element type differs.
* ``removePrimAttribute`` removes both the value and its type record.

Names that start with ``usd-`` or contain ``-``, such as property metadata fields, are an
exception. For these names, ``createPrimAttribute`` stores a zero value of the declared
type without a separate type record.

Population stores a prim's ``extent`` as six doubles in one row, its minimum point then
its maximum, because the rendering domain populates it in that type and both domains must
agree on a shared stage. Every reader and writer of this facade presents it as OpenUSD
does: ``getPrimAttributeValues`` and ``WorldState`` reads return float32 values of shape
``(prims, 2, 3)``, ``getPrimAttributeTypeName`` returns ``float3[]``, and ``WorldState``
names the values ``float3_array``. Writes take numeric points of that shape (``WorldState``
takes floating-point ones, and float32 ones declared ``float3_array``), or the stored
``(prims, 6)`` rows, and store six doubles, so the renderer reads the same
bytes. The stored layout identifies the pin, so other ``float3[]`` attributes are
unaffected.

On OVStage, a read that selects prims storing the attribute together with prims that show an
unauthored schema fallback of another type can return the fallback's bytes read as the stored type,
or read that prim as if it had no value. Read such prims separately.

``getPrimTypeHierarchy``, ``getSchemaHierarchy``, ``canApplyApiSchema``,
``getSchemaAttributes``, and ``getDeclaredAttributeTypes`` have matching OpenUSD
declarations but throw ``std::logic_error`` in OVStage. ``UsdContext`` maps
unsupported backend operations to ``NOT_SUPPORTED``.
Per-prim ancestry remains available through ``isA``. It does not supply a
registry-level lookup by type name. Both adapters use the backend-neutral
``SchemaAttribute`` result type from the common interfaces.

Before it creates or imports the first stage, this backend registers its bundled
PhysX, Newton, OVRTX, and physics sensor schema resources with ``ovstage_population_register_usd_schemas``.
This registration uses OVStage's own USD implementation. It discovers ``plugInfo.json``
files recursively under the ``third-party-schemas`` and ``ovstage-schemas`` directories
beside the loaded library, once before first use. CMake controls which schema resources are
packaged. Registration does not depend on their package names or internal directory layouts.
OVPhysX registers the same resources before physics population can initialize the shared
OVStage schema registry. This permits later rendering imports in the same process without
late plugin registration. It does not import host OpenUSD.

Both file and string population add a selector generated from the packaged OVRTX
plugin manifests. It matches concrete types, single-apply APIs, and multiple-apply
families and selects their declared properties, including fallback values. This includes
sensor configuration, lens distortion, dome lights, light shaping, physical lighting,
projectors, runtime textures, NuRec types, playback, semantics, and RTX settings.
Particle-field definitions are included under ``ovstage-schemas`` because they are necessary for
OVStage's internal USD. Host OpenUSD registers only ``third-party-schemas`` and uses its own
``usdVol`` ParticleField definitions. Built-in rendering properties remain owned by the
rendering domain. The OVRTX selector imports physical camera ``exposure:*`` properties only when
authored, but a camera on an OVStage stage can still carry ``exposure:*`` fallback values populated
outside that selector; authoring them explicitly sets camera exposure.

Each physics engine describes which USD data to load into OVStage. It registers this
description under its own name with ``registerPopulation`` (``register_population`` in Python).
OVPhysX registers its description when it activates. Newton registers its description when it
registers a simulation. Registration validates the description on a scratch stage. This lets
OVStage reject an invalid description before it can cause subsequent imports to fail.

``openStage`` and ``importStageFromString`` load rendering data, the properties selected by
the OVRTX selector, and each prim's composed ``apiSchemas`` metadata. This metadata preserves
applied names such as ``IsaacRobotAPI`` even when no registered schema declares them. Both
functions apply all registered descriptions in the same pass and record which ones they applied.

OVStage cannot derive the same column twice in one pass. This restriction includes
``__INSTANCE_NAME__`` templates that can produce another column's name. The first engine
registered derives the column. If a later engine specifies different rules, a warning names
the first engine. OvPhysX and Newton share only ``material:binding:physics``. OvPhysX covers
every prim Newton covers for this column and resolves the binding the same way.

If you register an engine after import, call ``applyPopulation`` to load its data onto the
stage. A simulation does this for each physics participant before it plans the initialization
ordinals. This applies to ``isaacsim.simulation`` and participants that join through
``isaacsim.context.remote``. The simulation fails to start if the engine has no registered
description.

``PhysicsManager.initialize()`` uses the stage as imported. The manager refuses to attach
an engine if the stage lacks its data. The error identifies the engine. Load that engine before
you open or finalize the stage.

**Which values change.** Applying a description reloads only the selected attributes from
USD. This resets direct edits to those physics attributes between import and startup. Direct
edits to rendering data remain in place. A stage created with ``createStage`` has no USD
source, so repopulation has no effect.

**Which native edits survive.** Before sealing the population ordinal, the library repeats
the following edits at that ordinal. Readers at sealed ordinals never see the intermediate
state during a successful update.

- It restores applied schema sets changed by ``applyApi``, ``removeApi``,
  ``removePrimAttribute``, ``createPrimAttribute``, ``setPrimAttributeValues``, or
  ``WorldState`` writes.
- It repeats removals made with ``removePrim``, ``WorldState::removePrims``, or
  ``removePrimAttribute``. It skips a removal if a native writer has since written the
  prim or attribute. This includes writes by transform setters.

Do not edit the stage through native calls while the library applies a description.
The library cannot restore edits made after it reads the edited schema sets. The simulation
and the joined host apply descriptions at startup before participants run. Avoid making edits
from another application thread during startup.

**If population fails.** The library still attempts to restore the edits before sealing the
ordinal. If restoration fails, the library logs the failure and reports it with the population
error. It keeps any applied schema sets it could not write. The next ``applyPopulation``
call that allows repopulation retries the edits at a separate ordinal, even for an already
applied description. With ``allowRepopulation`` set to false, the call only checks the stage.

**Later USD updates.** Repopulation replaces the set of data that OVStage tracks for USD
time and change updates. OVStage cannot extend that set. If an engine repopulates the stage
at startup, subsequent updates cover only that engine's description and exclude rendering data.

``WorldState`` reads several properties of the given prims at one sealed ordinal and writes them
to another OVStage as one publication. See
:ref:`Read and write several attributes <isaacsim-usd-ovstage-api-cpp-attributes>`.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python

Physics sensor population includes defaults from the contact, IMU, and raycast APIs,
including their common ``OmniSensorAPI`` fields. Direct writes do not resolve defaults.
