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

.. _isaacsim-context-local:

===========================
isaacsim.context.local
===========================

Use ``LocalContext`` from ``isaacsim.context.local`` to edit a stage in OpenUSD and then
run a simulation with OVStage and physics. The context implements the stage interface
(``isaacsim::common::interfaces::IStage``). C++ calls report failures through ``Result``.
Python calls raise ``StatusError`` on failure.

Prepare the stage
-----------------

Before ``finalize``, all operations go directly to OpenUSD. To prepare for simulation,
call ``finalize``. This exports the OpenUSD layer stack, loads it into OVStage, and closes
the OpenUSD stage. If the context borrowed the stage, it detaches from it instead.

Check these requirements before you call ``finalize``.

* Save any layers that references or payloads target. OVStage resolves these references
  and payloads from files, including remote assets that OpenUSD cannot open. The targets
  cannot be anonymous layers or layers with unsaved changes.
* Set the stage's own metadata to Z-up, ``metersPerUnit = 1``, and ``kilogramsPerUnit = 1``.
  See the :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`.
  If the metadata does not meet these requirements, ``finalize`` reports ``INVALID_ARGUMENT``
  and the context stays in the authoring phase.

Read attributes after finalization
----------------------------------

Individual attribute operations try the physics context (``isaacsim.context.physics``)
first. If physics returns a failure with the ``physics_owned`` detail, the context returns
that failure to the caller. For example, this can happen for an attribute that physics
handles or for a call from an engine callback during an active physics call. Other failures
can fall back to OVStage. Reads of ``usd-prim-type`` and ``isA`` always use OVStage.

For some prims, such as lights, OVStage stores only authored attributes. If an attribute
has no stored value, an untimed read returns its schema default (the fallback), as OpenUSD
does. Reads of published state also return fallbacks, including reads at an explicit time.
``read_with_timestamps`` reports time zero for a fallback or a value published before time zero.

A numeric fallback uses the same shape and element type as a stored value of its type in
the same read or table. For example, a ``float[]`` can have shape ``(prims, elements, 1)``.
This lets you combine fallback and stored values of the same shape.

Read several prims together
^^^^^^^^^^^^^^^^^^^^^^^^^^^

For untimed stage reads and reads of published state, a request for several prims can
fail with ``INVALID_ARGUMENT`` and the details ``attribute`` and ``incompatible_rows``.
This happens if a schema declares a fallback type that differs from the row's type or if
the context cannot determine a prim's declaration. The check skips comparisons with prims
whose schemas do not declare the attribute. If a prim stores a different type from its
declared type, read it separately. Do this before ``finalize`` too, because OpenUSD uses
the first row's type for all rows.

A filtered read checks the selected prims by comparing values. It reports
``FAILED_PRECONDITION`` if the prims or values change during the check. It cannot detect
a change of prims that leaves the values unchanged.

The context does not convert all schema fallbacks to a single type. A table of published
state rejects a column in either of these cases.

* A stored value has a different type from the one its prim declares.
* A missing value has a fallback that the first stored row's type cannot represent.
  For example, a read of ``[/X, /D]`` fails if ``/X`` stores an integer and ``/D`` is a
  light with a floating-point fallback.

A stage table reads such a column one prim at a time. These checks exclude
``read_columns`` with articulation data columns and rows that physics serves.
The context gets declared types from the schema registry on first use. If registration
of the bundled schemas fails, it raises an exception.

The checks have these limits.

* A concurrent change to a prim's type or schemas can go undetected.
* A published table cannot distinguish a scalar from a one-element array or a tuple from
  an array of equal length if the column has no type name. The same limit applies to a
  column with an array type name when the first stored row is a one-element array.
* A table can accept unnamed ``float2[]`` and ``float3[]`` cells in the same column.

Write attributes after finalization
-----------------------------------

Reads report ``INVALID_ARGUMENT`` for a missing prim or a missing attribute with no fallback.
When you write such an attribute, the context creates it with its declared type on each
prim that lacks it. If the write fails, the context removes the new attribute. Other
operations on this context's OVStage stage wait until the write finishes. If another
context or participant changes the stage, removal can fail and leave an attribute with no value.

Before the first start, :ref:`some writes become input at time zero
<isaacsim-context-local-prestart>`. After the simulation starts, it queues stage writes
at the earliest available input position, before any participant runs. This also applies
while paused. You can read the new values after the next simulation step. The simulation
creates missing attributes from the supplied values and keeps them if a later write fails.

You can edit the stage structure after ``finalize`` and before the first start. Once the
simulation starts, structural edits such as ``define_prim`` and ``create_prim_attribute``
fail with ``NOT_SUPPORTED``. Close the simulation to edit the structure again.

For untyped writes, including batches, the context supplies the schema type if the values
fit that type and preserve the expected shape. Use text or one or more numbers per row,
with one row per prim. Each row holds one value or a whole number of values for an array.

* A velocity with shape ``(prims, 3)`` creates a ``vector3f``. A display color with shape
  ``(prims, 1, 3)`` creates a ``color3f[]``.
* Floating-point values convert to the declared type. If you supply integers for a
  floating-point attribute during a run, the context omits the type name and the run
  creates an integer array. Outside a run, the context converts the integers.

For a ``write_batch`` column with several numbers per row, the context supplies the schema
type only if no prim stores that attribute with a different type. This keeps one mismatch
from affecting other columns. If a stored type conflicts with the declared type and the
run rejects the typed write, the context sends the original values. The run then infers
the type for prims that lack the attribute. For example, text can create a string where
the schema declares a token.

If the conflict occurs in a text column or a column with one number per row, the context
sends the entire batch as supplied. Even columns with several numbers per row lose the
schema type name. A velocity then creates a ``float[]``, and a display color with shape
``(prims, 1, 3)`` fails. Write these columns separately to retain their schema types.

Synchronize with the simulation
--------------------------------

When a simulation (``isaacsim.simulation``) uses the stage, the context synchronizes each
attribute read and write with the simulation. This applies in every run state, before
the call accesses the engine, stage, or published state. It includes ``read_with_timestamps``.
The exceptions are ``read`` and ``read_columns`` calls for progression values, described below.

* **Inside an activation**, the simulation counts each call and waits for it during
  ``close``. This includes participant callbacks and calls that an application participant
  makes between activation and ``step``.
* **Outside an activation**, a call acquires a lease on the simulation. It waits for any
  publication in progress. It also waits for a pending publication, such as a physics step
  waiting for earlier calls, unless its thread already holds the lease. Until the call
  returns, the simulation cannot start a run with ``play``, ``step``, ``step_to``, or
  ``run_until``. During a run, the native participant waits for the call before its next step.
* **During shutdown**, calls wait for the simulation's ``close`` to finish. They then
  access the stage directly. If a native participant fails to close, calls raise
  ``PRECONDITION_FAILED`` until you retry ``close``. Calls from a participant's own
  ``close`` raise ``PRECONDITION_FAILED``. Read any data you need during the last activation.

The waits release the Python interpreter lock. Nested calls on the same thread reuse
the outer call's lease. A participant that joins a simulation in another process uses
its local stage as if no simulation were running.

.. _isaacsim-context-local-run-states:

Data sources by run state
-------------------------

Unless you specify a time, the result depends on when you call the context and whether
you request stage attributes or :ref:`engine data <isaacsim-context-local-engine-data>`.
After ``pause``, the running rules still apply until the simulation pauses. Use
``wait_until_paused`` to wait for this change.

.. list-table::
   :header-rows: 1

   * - Caller or operation
     - Result
   * - Inside a participant's activation
     - The context reads the engine and stage between physics steps. The values match the
       activation's step. For stage attributes, ``read_attributes`` reports the activation
       time. Physics applies engine commands before its next step.
   * - Reading before the first start, while paused, or after ``stop`` and before ``close``
     - The context reads the engine and stage directly. For stage attributes,
       ``read_attributes`` reports time zero before the first start and the latest completed
       time while paused. Concurrent writes can cause columns to reflect different states.
   * - Writing before the first start
     - Writes normally take effect immediately. See :ref:`exceptions for missing attributes
       and batches <isaacsim-context-local-prestart>`.
   * - Writing while paused after the first start
     - Stage writes become input to the next simulation step. Until then, a read returns
       the previous value or schema default. If neither exists, the read fails. Physics
       applies engine commands before its next physics step.
   * - Writing after ``stop`` and before ``close``
     - If the simulation ran, engine writes now go directly to the engine. Close the
       simulation before editing the stage. For example, writing a cube's ``size``
       can still reach the ended run and fail with ``PRECONDITION_FAILED``. If you stopped
       the simulation before its first start, you can edit the stage directly.
   * - Outside a participant during ``play``, ``run_until``, or a step on another thread
     - :ref:`Reads <isaacsim-context-local-running-reads>` use published state or the local
       engine. :ref:`Stage writes <isaacsim-context-local-stage-writes>` become input to
       the next simulation step. Physics applies :ref:`engine commands
       <isaacsim-context-local-engine-writes>` before its next physics step, which can be later.
   * - Any state, at an explicit time
     - :ref:`Reads <isaacsim-context-local-timed-reads>` use retained published values.
       Writes raise ``INVALID_ARGUMENT``, even inside an activation.

For direct reads inside an activation or while the simulation is idle, you own the
copies of engine values on the engine's device. The context reads ``rigid-body:transforms``
from the engine or derives poses from stage transforms. Untimed pose writes go to the
engine or stage. To publish a packed pose, a participant must write it through its view.
The context reads that published pose only during a run, at an explicit time, or through
``read_with_timestamps``.

.. _isaacsim-context-local-prestart:

Write before the first start
^^^^^^^^^^^^^^^^^^^^^^^^^^^^

An untimed write normally updates the stage immediately, even through a server in
another process. You can read the new value, and participants use it when they initialize.
The call reports errors immediately. The context checks all selected prims regardless
of their order or the value type.

* If no selected prim declares or holds the attribute and physics does not own it,
  the write becomes input at time zero. A second write raises ``WRITE_CONFLICT``.
* If only some prims have the attribute, or any prim lacks the requested engine data,
  the write changes nothing. It raises ``PRECONDITION_FAILED`` without a registered
  engine or ``NOT_FOUND`` with PhysX loaded.
* For names the stage converts to stored attributes, such as mass fields or masked
  articulation fields, the write behaves as it would without a simulation. If any
  selected prim lacks the attribute, nonnumeric values raise the missing attribute error.

For a batch, the context checks each column. A batch selected by path lists becomes input
at time zero if no selected prim has any of the attributes and no column contains engine
data, a world pose, or a name the stage converts.

If only some prims have an attribute, the batch fails with ``NOT_FOUND``, even for
engine data. Otherwise, the context handles the batch as it would without a simulation.
Physics handles batches it can serve in full. For other batches, the error includes
the scalar-fallback detail and reports ``NOT_SUPPORTED`` with PhysX loaded or
``PRECONDITION_FAILED`` without a registered engine. Write those columns individually.

.. _isaacsim-context-local-running-reads:

Read outside a participant during a run
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

For stage data, the context reads the latest values in World State. They can be one step
behind the live stage. The result has the same shape as a stage read. It includes schema
fallbacks and structure (``usd-`` attributes). For rigid-body poses, the context uses a
published packed pose if available. Otherwise, it derives the pose from published transforms.

Generated transforms (``xform:local:*``, ``xform:world:*``) raise ``NOT_SUPPORTED`` with
the ``unpublished`` detail. Read ``omni:xform`` or ``omni:fabric:worldMatrix`` instead.
A query with a ``has`` predicate that only the stage resolves raises ``NOT_SUPPORTED`` without
that detail. For example, ``has("xform:local:translation")`` selects every Xformable
prim on the stage. List those prims by path instead.

**Read engine data**

For an untimed read, list the prim paths and request only engine data. If a physics
participant in this process simulates the stage, you get the state after its last step,
including engine writes applied since then. Each call holds a lease that prevents a
physics step from overlapping the read. A waiting physics step takes priority over new
calls outside participants, even if several threads keep calling the context.

You own the copies of the values. During a run, a single read returns them on the CPU. A batch
(``read_batch`` or ``read_attributes``) returns them on the engine's device. A batch
reads one engine state, and a table reports the engine's data time. Separate calls can
return values from different states. For distinct prims, the context can reuse current
:ref:`physics outputs <isaacsim-context-local-physics-state>`.

Select the same engine that the simulation schedules. Reads do not support switching
engines during a run. For an engine that reports no stage, use only one physics run
per engine in the process.

**Handle unsupported reads**

* Untimed engine reads raise ``PRECONDITION_FAILED`` with the ``simulation_running``
  detail if there is no local physics participant, physics cannot serve the selection
  or group in one call, you use a query, or you mix stage and engine data.
* A table cannot contain text or several arrays per prim. Such tables and reads of
  write-only masked fields raise ``NOT_SUPPORTED`` in any state. The first rejected column
  determines the error. If the engine cannot identify rows by prim path, that error
  takes precedence.
* A single read of articulation topology that the engine does not publish raises
  ``NOT_SUPPORTED`` while physics simulates the articulation.
* Reads at a time or with publication times follow the
  :ref:`published data rules <isaacsim-context-local-timed-reads>`.

.. _isaacsim-context-local-engine-writes:

Write engine commands
^^^^^^^^^^^^^^^^^^^^^

When a local physics participant attaches, it can bind engine writes to the engine it
steps. A write of engine data or a world pose that this engine does not take from the
stage becomes a command. The context checks the write and prepares it for that engine,
regardless of the selection in ``PhysicsManager.switch_physics_engine``.

From the start of the run to its end, physics applies pending commands in order before
each physics step. This includes commands sent while paused, inside an activation, or
while physics is suspended. A read in the same activation still returns the previous
value. A simulation step without a physics step does not apply the command.

**Replace a pending command**

A later command normally replaces a pending one with the same attribute name, ordered
path list, data type, and shape. The replacement moves to the end of the queue. This
assumes each setter overwrites its own field independently. In PhysX Direct GPU scenes,
the resulting articulation state can differ from applying every write by floating-point
rounding.

* The same rule applies to one-step forces (``forces``, ``apply-forces``, wrenches,
  and forces at a position). Different names, partly overlapping selections, or writes
  to a link through both rigid-body and articulation views remain separate commands.
* Physics keeps every masked write and every action whose values select the bodies
  (``wake-up``, ``put-to-sleep``).
* A later state write cannot replace one that precedes a pending force command. The force
  depends on the state when physics applies it.
* Physics keeps every change to ``disable-simulations`` or ``physics:rigidBodyEnabled``.
  A command after that change cannot replace any command before it.

**Apply forces**

PhysX and Newton accumulate forces until integration. In PhysX Direct GPU scenes, a
later force replaces the force on each body it names, and a link wrench replaces the
whole articulation's link forces. Masked writes and partial poses merge with current
values. For setters that overwrite a value, the last applied write wins.

Direct ``PhysicsContext`` writes call the engine immediately and use its accumulation
rules. For ``UsdContext``, see :ref:`writes during a run
<isaacsim-context-usd-writes-during-a-run>`.

A one-step force the bound engine cannot apply raises ``NOT_SUPPORTED`` unless every
selected prim declares or stores a stage attribute with that name. For example, Newton
accepts ``apply-forces`` and ``apply-forces-and-torques-at-position`` but rejects
``forces`` and ``wrenches``.

This check applies to unscoped and entity-scoped names such as ``rigid-body:forces``.
It excludes ``controller:forces`` and names exposed only by a factory without a catalog.
The check applies during the run, including pauses and activations. It does not apply
before the first step, after the run, or when physics runs in another process.

**Handle command failures**

An engine write during a run raises ``PRECONDITION_FAILED`` with the ``simulation_running``
detail if physics cannot serve the prims or no local physics participant has bound the
writes. For example, a write of ``velocities`` to both points and a body fails. The
stage cannot accept that combination either.

The same error can occur before physics attaches, after it detaches, when it runs in
another process, or when the engine reports no simulation. World poses have a
:ref:`stage fallback <isaacsim-context-local-stage-writes>`. Other physics errors
pass through unchanged.

Some setters reject values only when physics applies the command. Examples include
non-finite values, invalid limits, masses or inertias outside the supported range, and
a zero quaternion on PhysX. Only that write fails, so part of a batch may have taken
effect. The run counts failures and logs the first for each attribute and error code.
It does not restore a command that the failed command replaced. When the run ends or
physics detaches, the run discards and counts pending commands.

.. _isaacsim-context-local-stage-writes:

Write stage attributes during a run
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

The next simulation step takes stage writes as input. A second write to the same
attribute on the same prim before that step can raise ``WRITE_CONFLICT``. For numeric
values, supply one row per path. Any other count raises ``INVALID_ARGUMENT`` to prevent
the simulation from repeating a single row.

**Write a world pose**

If physics cannot serve a single world pose (``rigid-body:transforms`` or
``articulation:root-transforms``), the context can submit it as stage input. For example,
the prim may be a transform without a rigid body, or physics may run in another process.

* For a whole pose, the context uses the latest published state at the time of the call,
  even during a step. It submits the pose at the earliest open input position.
* For a position or orientation alone, it uses the completed state and submits the edit
  at the position immediately after that state. If the simulation has sealed that
  position, the call raises ``OUT_OF_RANGE``.

The write changes stage transforms (``omni:xform`` or a published packed pose). Each
call uses the published state independently. If you write a parent's pose and then a
child's before the simulation takes the first write, the child uses the parent's
published transform. A later stage input can override the pose.

**Submit a batch**

``write_batch`` checks columns in order. The first rejected column determines the error.
The simulation then checks the values of the entire batch, including their types.

* Stored stage columns form one input. Engine columns alone form one command for the
  next physics step, including mass properties and articulation attributes in the engine
  catalog. A mixed batch fails with ``PRECONDITION_FAILED`` and the ``simulation_running``
  detail without applying any changes.
* If physics cannot serve every engine column at every listed path, the batch fails with
  ``PRECONDITION_FAILED`` and the ``simulation_running`` detail. There is no scalar-fallback
  detail because separate writes could take effect at different steps. If the setters
  cannot commit together, the batch raises ``NOT_SUPPORTED`` and applies nothing.
  This also applies while paused.
* Without a local physics participant, a batch of world poses can still form one stage
  input. Each pose follows the single-write rules. If any pose contains only position
  or orientation, the whole batch uses the position after the completed state. A sealed
  position raises ``OUT_OF_RANGE`` for the batch. A column that also changes the prim's
  transform or an ancestor's transform raises ``INVALID_ARGUMENT``.
* Structure raises ``INVALID_ARGUMENT``, as for a single write. For an articulation
  property absent from every engine catalog, the context converts a whole or masked
  write into joint and link attributes. An unconverted masked field raises
  ``INVALID_ARGUMENT`` if submitted as stage input.
* Other conversions, such as an articulation attribute's shape or arrays of different
  lengths, raise ``NOT_SUPPORTED`` with the scalar-fallback detail. Write these
  columns separately.

**Write articulation properties**

For a property such as armature or maximum velocity, the context uses the current stage
values to select which attributes to rewrite. It cannot see pending per-axis or legacy
values, so those values can still override the write.

An unconverted masked field such as ``articulation:dof-positions:masked`` is write-only.
It raises ``INVALID_ARGUMENT`` if sent as stage input. This can happen while paused
without local physics to apply it, or during a run without a registered local engine.
If an engine is registered locally but simulates the stage in another process, the
running simulation rejects the masked field as engine data just like the whole field.

.. _isaacsim-context-local-timed-reads:

Read a specific step
^^^^^^^^^^^^^^^^^^^^

During a run, an untimed stage read outside a participant returns the latest published state.
If you need data from a specific step as it runs, use a participant. A native participant
cannot read published data through its own context call. That call raises
``PRECONDITION_FAILED``.

World State keeps only the latest value of each attribute. A request for a time before
the first start, after the latest publication, or before a value's latest change raises
``OUT_OF_RANGE``. Without a simulation, ``read_with_timestamps`` raises ``NOT_SUPPORTED``.
The stage rejects calls that specify a time.

Published reads have the same shape as stage reads. World State always reports
``usd-children`` from the latest hierarchy. ``read_with_timestamps`` returns publication
times even if you omit the time argument.

If you call ``read_with_timestamps`` on engine data without specifying a time during
a run, the call raises ``PRECONDITION_FAILED`` with the ``simulation_running`` detail.
For example, this applies to ``physics:velocity``.

Other reads of engine data at an explicit time or with publication times raise
``NOT_SUPPORTED`` with the ``unpublished`` detail. This error also applies to generated
transforms and to rigid-body poses if the physics participant attached in this process
disables ``PhysicsConfig.publish_transforms``.

For names such as ``velocities``, the context needs the selection at the requested time
to identify engine data. An unavailable time raises ``OUT_OF_RANGE`` first. Names such
as ``physics:velocity`` identify engine data by themselves. An explicit time always
gives ``NOT_SUPPORTED`` for these names.

A timed read of an articulation property requires a published column with that name.
The context cannot derive the property from the joint and link attributes it writes.
Without that column, the read fails as engine data if the engine catalog lists the
property. Otherwise, it reports the property as absent.

A context call has no participant identity. Both ``write`` and ``write_batch`` at an
explicit time raise ``INVALID_ARGUMENT`` before making any changes. Omit the time or
write participant output through the participant's view.

HAS and applied-schema predicates always use current membership. Even when you specify
an earlier time, they can include prims that gained an attribute or schema later and miss
prims that lost it, changed type, or disappeared. To select the exact prims for an
earlier time, list their paths. A prim that matches only now still affects how the
context classifies the selection.

World State stores an empty type for typeless prims loaded from USD or created with
``definePrim``. If a prim has no stored type at all, an explicit World State read of
``usd-path`` or ``usd-prim-type`` reports the value as absent. The stage returns the
path and an empty type in this case.

Read rigid-body poses separately. ``read_attributes`` rejects them with ``NOT_SUPPORTED``.

.. _isaacsim-context-local-engine-data:

Identify engine data
^^^^^^^^^^^^^^^^^^^^

Engine data includes rigid-body schema fields such as ``physics:velocity``, even if
an engine reads a field from the stage, as Newton does for ``physics:rigidBodyEnabled``.
It also includes mass properties, articulation topology, entity types
(``physics-entity-types``), and scoped names in the engine catalogs.

An unscoped name such as ``velocities`` can identify different data.

* On a rigid body or articulation root whose catalog lists it, it identifies engine
  data. Physics serves an articulation through its root, not the root's parent.
* If the prim neither stores the attribute nor declares it through its type or applied
  schemas, the name can refer to engine data exposed by a factory without a catalog.
* On other prims, such as points that declare ``velocities``, it is a stage attribute.

The context uses engine catalogs and schema rules to identify engine data. It chooses
the first applicable source in this order.

1. Physics participants attached to this stage in the current process. Their rules
   apply regardless of which engine ``PhysicsManager.switch_physics_engine`` selects.
2. The active engine, if there is a single active engine.
3. All engines registered in this process.
4. If no engine is registered, only names that identify engine data on their own count.
   These include rigid-body schema fields, articulation topology, and entity types.
   This can happen when physics runs in another process.

To check engine data and schema fallbacks, the context looks up each prim's type and
applied schemas in published state. It caches the result so several reads of the same
prim can share one lookup. It repeats the lookup after a new publication or while a
change to a prim's type, applied schemas, or existence awaits sealing.

For writes through this library or outputs reported to the simulation, cached results
match fresh lookups except between a native write and its seal or report, or when tests
inject native faults. The context cannot track direct native writes outside this contract.
For example, if you hold a write map open on a structure column through a stage pointer,
the context continues to return the last sealed structure.

Read progression values
^^^^^^^^^^^^^^^^^^^^^^^

In any run state, ``read`` gets ``__sp:timeZeroOrdinal`` and ``__sp:roleCount`` on
``/__sp`` directly from the simulation's mapping without taking its lease. Before the
first start, these reads raise ``OUT_OF_RANGE``. Other protocol values on ``/__sp``
are absent. Progression values have no selectable columns. Other reads of these values
synchronize as described above.

Check articulation order
^^^^^^^^^^^^^^^^^^^^^^^^

Before physics simulates an articulation, degrees of freedom (DOFs), joints, and links
follow the stage's USD namespace order. OpenUSD and OVStage can use different orders.
Once physics simulates the articulation, the order can change again to match the engine.
After ``finalize`` and again after starting physics, look up indices by name using
``articulation:dof-names``, ``articulation:joint-names``, or ``articulation:link-names``.

Read ``articulation:dof-paths``, ``articulation:dof-types``, ``articulation:joint-paths``,
``articulation:joint-types``, and ``articulation:link-paths`` before ``finalize`` and
match them by name. Engines do not publish these attributes. For a simulated articulation,
a direct read raises ``NOT_SUPPORTED`` with the ``physics_owned`` detail. Published
reads follow the :ref:`engine data rules <isaacsim-context-local-running-reads>`.

Concurrent calls and shutdown
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

During authoring, make one call at a time on the context. After ``finalize``, multiple
threads can call the context concurrently. Keep ``create``, ``finalize``, and ``close``
separate from all other calls.

A concurrent read can combine data from before and after another thread changes or removes
a prim. For example, the read can return a schema fallback for a prim that held a value.

**Concurrent physics calls**

All contexts in a process share the physics engine. It handles one call at a time.
Other threads wait without holding the Python interpreter lock. Physics batch reads
(``read_attributes`` and ``read_batch``) cannot see a partial write, but a table built
from the stage can.

An engine callback on the calling thread cannot wait for the call that invoked it.
If physics handles the context, a nested call raises ``UNAVAILABLE`` with the
``physics_owned`` detail and skips the OVStage fallback, unless the engine catalogs
rule out the attribute. If the engine simulates another stage, the call fails immediately
with ``PRECONDITION_FAILED``.

Do not wait inside an engine callback for a data call on another thread. Do not drive
the simulation from that callback, for example by starting or stopping the run.
A waiting call can block the simulation.

**Handle failures and close the context**

If both physics and OVStage fail, the context returns the OVStage error for a physics
failure that indicates absence, ``NOT_FOUND``, ``NOT_SUPPORTED``, or
``PRECONDITION_FAILED``. For other failures, it returns the physics error.

Physics reports ``PRECONDITION_FAILED`` for all attributes if there is no single active
engine or if the engine has attached another stage. This prevents access to bodies at
the same paths on a different stage. The context still uses an engine that reports no
stage, such as a Newton participant. The context returns the precondition failure only
if the stage and any schema fallbacks for a read also lack the attribute.

Initialize, step, and invalidate the physics manager with the OVStage stage. Invalidate
the manager before you call ``close`` or destroy the context. Calling ``close`` returns
the context to authoring. After ``finalize``, ``save`` fails with ``NOT_SUPPORTED``
because OVStage stages cannot be saved or serialized.

.. _isaacsim-context-local-physics-state:

Physics state in the stage during a run
---------------------------------------

When PhysX runs in the same process as the context and publishes to the stage,
it can include these values at each output.

* Body velocities (``physics:velocity`` and ``physics:angularVelocity``) use ``vector3f``
  in the world frame. Linear velocity uses stage units per second. Angular velocity uses
  degrees per second.
* Joint state (``articulation:dof-positions``, ``dof-velocities``,
  ``dof-projected-joint-forces``, and ``root-velocities``) uses one row per prim, with
  the articulation's own degrees of freedom in engine order. Physics keeps joint forces
  as an input and does not publish them.

During a run, a read outside a participant that gets one of these values from the engine
adds the selected prims and attribute to future physics outputs. Publication continues
until 600 outputs pass without a read of that selection or the context closes. Other
engine data stays in the engine.

A later read can use the published rows if the stage still holds the rows physics wrote
and no tracked write, step, or restart has changed the engine. These rows match an
engine read at the same state in value, shape, element type, type name, and table time.
A single read of articulations with different DOF counts goes to the engine.
Reads inside an activation do not change.

The context tracks changes across the process. An engine write or step in any run
makes the rows on every stage in that process stale. With several runs in one process,
most reads therefore go to the engine.

Changes made directly through the engine API bypass this tracking. Until the next physics
output, a read can return published rows that differ from the current engine state.

What else sees these rows:

- Views, joined hosts and the app host's World State read the rows as stage values, so during a
  run they see physics' velocities and joint state as of its last output, for the prims and names
  physics writes. A row physics stopped writing, because no read asked for it for 600 outputs or
  its reader closed, or never wrote, keeps its last written or authored value.
- A participant's or a view's write of an output name, and a write taken before physics started,
  are stage values until physics' next output. They are never served as the engine's state: a
  context read meanwhile is read from the engine.
- Once a run initializes the local engine, the simulation rejects stage input for these
  output names with ``PRECONDITION_FAILED`` until the engine closes. This includes
  ``UsdContext`` writes. On prims that physics simulates, an untimed ``LocalContext``
  write sets engine state instead. Joint forces (``articulation:dof-actuation-forces``)
  remain an engine input.
- After the run the stage keeps the last velocity physics wrote for each body, as it keeps a body's
  last pose: ``physics:velocity`` and ``physics:angularVelocity`` then hold that world-frame value,
  in stage units per second and degrees per second. A later setup read, or physics attached again to
  the same stage, sees that velocity rather than the authored one; a body physics never wrote keeps
  its authored velocity.

Declared string names
---------------------

The string names that Isaac's own schemas declare, such as ``isaac:description``,
``isaac:changelog`` and ``omni:sensor:modelName`` (the list ``isaacsim.usd.ovstage`` installs),
read as text, named ``string`` or ``string_array``, in every state: before finalize, from OpenUSD;
after it, before the first start, paused, at a time, timestamped and after the run, from OVStage.
Other populated strings keep OVStage's dictionary ids. For these names:

- Writes are unchanged. Where OVStage stores a declared name as dictionary ids, after finalize, it
  takes ``uint64`` ids and refuses text, so a value read as text cannot be written back as text
  until text writes are supported; joined input and output sync of these names is not supported
  for the same reason. Before finalize, OpenUSD holds the stage and takes text.
- A dense read of prims that store a declared name as text beside a number, such as a ``float``,
  fails with ``INVALID_ARGUMENT``, without the ``incompatible_rows`` detail; read the prims apart.
- The declared rank applies to dictionary ids only. On prims without the declaring schema, OVStage
  population keeps a name's first definition: a ``string`` stored before a ``token`` under one name
  makes both read as ``string``, and the other order makes both read as ``token``. A prim with the
  declaring schema keeps the schema's ``string``, and a ``token`` authored under the name there is
  not populated.
- A ``uint64`` that a user authors under one of these names reads as text when it is a valid id,
  as ``""`` for 0, and fails with ``INVALID_ARGUMENT`` otherwise.

Read and write attributes together
----------------------------------

* Use ``read_batch(paths, attributes)`` to get one value per attribute, as with individual
  physics calls to ``read``.
* Use ``read_attributes(paths, attributes)`` to get a table whose rows can have different shapes.
* Use ``write_batch([(paths, attribute, values), ...])`` to submit edits together.
  A batch of one write behaves like that write in every state.

**Choose a selection**

``read_batch`` and ``write_batch`` require a path list. ``read_attributes`` also accepts
a filtered selection. A ``write_batch`` with an explicit time raises ``INVALID_ARGUMENT``.

The simulation handles the following calls through its published state or its inputs.
See :ref:`isaacsim-context-local-run-states` for the exact conditions.

* Reads at an explicit time.
* Reads outside a participant during a run.
* Writes to stage attributes outside a participant during a run.
* Batches of attributes that the stage lacks before the first start.

For these reads, specify distinct attribute names and, for a path list, distinct paths.
For these writes, specify each prim and attribute pair at most once.

Otherwise, after ``finalize``, untimed batches use live physics views if each column
has an explicit path list and physics handles its attribute at every listed path.
Physics also handles columns with an empty path list.

**Read a stage table**

If published state classifies all requested attributes as stage attributes,
``read_attributes`` builds the table from the stage. Pass an empty attribute list
with ``read_attributes(paths, [])`` to list the selected prims.

Each column contains the values that ``read`` would return. The call holds one lease
across all columns. It reads prims individually if they store different types, have
arrays of different lengths, or lack values. Each row keeps the prim's own type.
The context fills missing rows with schema fallbacks. If stored types differ, each
fallback keeps its schema type. The rows are CPU copies.

Use distinct names and paths. The lease prevents a run from starting, but other writers
can still make changes. A concurrent write can appear in some columns and not in others.
The table's ``time`` is the latest published time before the context reads the columns.
It gives a lower bound on the data time.

**Check column types**

A column names the type its prims store unless physics returns a different type.
Columns hold only numbers. Text and tokens raise ``NOT_SUPPORTED``.

OVStage stores USD strings as dictionary IDs with the layout of ``uint64`` or ``uint64[]``.
String attributes declared by Isaac Sim schemas read as text, so their columns raise
``NOT_SUPPORTED``. Tables return other strings as unnamed ``uint64`` numbers, just as
``read`` and published tables do.

A published table rejects a column if a stored row differs from its prim's declared type.
It also rejects a fallback that the first stored row's type cannot represent. A stage
table reads such a column one prim at a time.

A published table cannot distinguish a scalar from a one-element array or a tuple from
an array of equal length in either of these cases.

* The column has no type name.
* The column names an array type and its first stored row is a one-element array.

A published table can also accept unnamed ``float2[]`` and ``float3[]`` cells together.

**Write while paused**

After the first start, you can call ``write_batch`` outside a participant while the
simulation is idle. If physics handles none of the columns when checked individually,
the simulation takes the entire batch as input to the next step or rejects it all.
Each column uses the same planning, conversion, and typing rules as a single ``write``.

Structural edits and writes to transforms generated by the stage raise the same errors
as individual writes. A column of arrays of different lengths raises ``NOT_SUPPORTED``
with the scalar-fallback detail.

**Handle unsupported batches**

Other unsupported batches raise ``NOT_SUPPORTED`` with the scalar-fallback detail before
any edits take effect. Examples include batches before ``finalize``, ``read_batch`` or
``write_batch`` with a filtered selection or a stage attribute outside the cases above,
and ``read_attributes`` that mixes stage and engine attributes. Read or write the
attributes one at a time instead.

The context passes physics failures through unchanged. For example, physics reports
``PRECONDITION_FAILED`` if no engine is active, several are active and none is selected,
or the engine simulates another stage.

Differences from the OV Sim reference
-------------------------------------

**Physics and schema fallbacks**

In the reference client, ``create`` copies every attribute into World State. Physics
publishes ordinary attributes, such as ``physics:velocity``, as a participant.
The reference reads velocities and joint state from World State.

``LocalContext`` first tries physics through entity-view attributes such as ``transforms``.
It can fall back to OVStage and supply schema defaults at read time for attributes that
stage population left unauthored. Physics wrappers such as ``RigidBody`` can change their
behavior depending on whether an engine backs them. The reference forbids this distinction.

During a run, a read of velocities or joint state outside a participant returns the
engine's state after its last step if physics simulates the stage in this process.
Otherwise, the read fails with ``PRECONDITION_FAILED`` and the ``simulation_running``
detail. Physics applies untimed writes as commands before its next step. The reference
also queues untimed writes for the next step.

**Stage lifecycle**

The reference copies the source into a stage once. It cannot reload, attach, or borrow
a stage. In ``LocalContext``, ``finalize`` moves the stage from OpenUSD to OVStage.
You can still edit the stage structure until the simulation starts. You can also create
a stage again after closing the context or borrow a stage that another owner opened.

**Broadcasting values**

The reference requires one row per path. In Isaac Sim, some writes can repeat a single
value across multiple paths.

* The stage context and World State repeat one string or a list of one string for every
  path. For stored non-array attributes, they can also repeat the numbers of a single
  value based on its declared type.
* When writing numbers to a running simulation or submitting them as run input,
  ``LocalContext`` requires one row per path. It checks the layout at write time.
  World State uses the layout at publication time. An earlier write that creates the
  attribute with a different layout can therefore change how a later write is laid out.
* The physics context broadcasts values to match the shape of the entities' values.

A future release will remove automatic broadcasting. Stage reads will then identify
the declared type so clients can broadcast values themselves.

**Python exceptions**

``LocalContext`` raises ``isaacsim.common.exceptions.StatusError``. Check its ``code``
to identify the failure. The reference maps each code to a Python exception class,
such as a lookup error for ``NOT_FOUND`` and a value error for ``INVALID_ARGUMENT``.
See Appendix G of the OV Sim design. A future release will align these exceptions
with the reference.

Borrow a stage
--------------

Use ``make_local_context(stage_id, backend)`` to borrow a stage that another owner,
such as a ``UsdContext``, has opened. Specify the backend that opened the stage.
Stage identifiers are unique only within a backend.

* A borrowed OpenUSD stage starts in the authoring phase. Calling ``finalize`` detaches
  the borrowed stage and loads its contents into an OVStage stage that the context owns.
* A borrowed OVStage stage starts in the simulation phase. This lets an application
  populate its own stage and pass it to code that takes a ``LocalContext``.

Keep the borrowed stage open while the context uses it. Calling ``close`` or releasing
the context detaches the borrowed stage without closing it. If a physics manager uses
a borrowed OVStage stage, the owner must invalidate the manager before closing the stage.

See the :ref:`Python <isaacsim-libraries-example-context.borrowed_stage.python>` and
:ref:`C++ <isaacsim-libraries-example-context.borrowed_stage.cpp>` examples.

.. literalinclude:: snippets/borrow.py
   :language: python
   :start-after: # [start-borrow]
   :end-before: # [end-borrow]

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
