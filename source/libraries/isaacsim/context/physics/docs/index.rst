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

.. _isaacsim-context-physics:

========================
isaacsim.context.physics
========================

Pass a ``PhysicsContext`` from ``isaacsim.context.physics`` to physics entity wrappers
to read and write physics data by attribute name. The engine determines the entity type.
The wrappers use the common stage interface (``isaacsim::common::interfaces::IStage``)
and do not keep an engine view. C++ calls return a ``Result`` on success or failure.
The Python bindings raise ``StatusError`` on failure.

Use the physics manager to initialize, step, and invalidate physics. The context only
provides data access. The only supported stage or prim operation is ``finalize``, which
succeeds without changing the context.

Choose how to connect to the active engine.

* ``make_physics_context()`` uses the engine regardless of which stage it has attached.
* ``make_physics_context(stage_id)`` uses the engine if it reports the specified stage
  or reports no stage, as a Newton participant does. Data calls raise ``PRECONDITION_FAILED``
  if the engine has attached a different stage or cannot report its stage. The check applies
  even if another call holds the engine. This lets a local context use its own stage instead
  of accessing bodies at the same paths on a different stage.

Without an active engine, data calls raise ``PRECONDITION_FAILED``.

A ``PhysicsContext`` write is the live path during a run: it changes the engine, not the stage.
A stage edit of a physics attribute after attach waits for the next attach, and angles in engine
attributes, such as ``articulation:dof-position-targets``, are in radians where the stage attribute
is in degrees; see :ref:`stage edits after attach <isaacsim-context-usd-writes-during-a-run>`.

Reading and writing several attributes
======================================

Use ``read_batch(paths, attributes)`` to read several attributes from one engine snapshot, in
attribute order. Each element is what ``read(paths, attribute)`` returns, so it can be text, such as
view metadata or ``prim-paths``, or a tuple of arrays for a multi-buffer attribute. Arrays retain
the engine device and stay valid after another read or simulation step. Use
``read_attributes`` for CPU snapshots with per-prim row shapes, missing values, and a simulation
timestamp in nanoseconds. Both operations take explicit prim paths. Writes take numbers on any
device: physics moves a single array to the device the engine's setter takes. Values for a
multi-buffer setter are passed as given. Access the context between
physics steps, or during your participant's activation while the host is running the simulation.
Every context in a process shares its physics engine, which takes one data call at a time, so a
``read_batch`` or ``read_attributes`` snapshot never observes a partial update. A call on another
thread waits for the active call, without holding the Python interpreter lock. A call from an engine
callback, on the thread of the operation that invoked it, cannot wait for that operation:

- When the applicable engine catalogs omit a field, such a ``read`` reports it as absent
  (``INVALID_ARGUMENT`` with the absence detail) and such a ``write`` reports ``NOT_FOUND``.
  Scoped fields use the named entity's catalog.
- Every other such call, including a batch call, reports ``UNAVAILABLE`` with the
  ``physics_owned`` detail, and so do the unpublished articulation topology fields
  (``articulation:dof-paths``, ``dof-types``, ``joint-paths``, ``joint-types`` and ``link-paths``)
  although the catalogs omit them, since only the views can tell whether physics simulates the prim.

An engine callback must not wait for a data call that another thread makes, nor drive the
simulation, such as by starting or stopping its run, since a waiting call may hold off the
simulation. A context made over a stage that the engine does not simulate raises
``PRECONDITION_FAILED`` for every data call instead, without waiting for a call in progress.

An empty ``write_batch`` succeeds without touching the engine. For absolute literal prim paths, rows
follow the requested path order in single and batch operations alike. A row belongs to the requested
path that is its prim or its nearest ancestor, so an articulation selected by a prim above its root
still lines up. A path listed more than once repeats the row of its first listing, and several rows
for one prim report ``NOT_SUPPORTED``. A literal path that owns no row is absent. For path patterns,
rows follow the engine's order; read ``prim-paths`` to pair them.

A view whose rows the engine does not identify by prim path serves a ``read``, ``read_batch`` or
``write`` of one path, or a ``write`` of values that repeat one row for every path, in the engine's
order, since those values cannot land on the wrong prim. Other calls, including ``read_attributes``,
report ``NOT_SUPPORTED``. When the engine's order differs from the requested paths, reads reorder
prim paths and tensors whose getter has one leading row per entity, and writes reorder values for a
setter with one leading row per entity and fixed other dimensions. A scoped numeric field such as
``articulation:dof-limits`` can also use the supplied tensor's shape for dynamic trailing dimensions
when its rank and known extents match.
Other operation values, such as multi-buffer operations, report
``NOT_SUPPORTED`` instead. Shape mismatches for a fixed-shape setter report ``INVALID_ARGUMENT``
in either order.

Engine-view names such as ``transforms`` and ``physics-entity-types`` are Isaac Sim specific.
In a ``read_attributes`` table, getters that guarantee uniform, unpadded rows read a whole selection
at once. For other getters, the table reads each prim separately to preserve its shape, including
articulations with different numbers of links. A getter of one value per prim, such as
``rigid-body:disable-simulations``, gives rows of one element. ``read`` and ``read_batch`` return
the engine's tensor for the whole selection instead.

A rigid body exposes ``physics:velocity`` in stage units per second and ``physics:angularVelocity``
in degrees per second. Both refer to the world-frame velocity. Request both together to fetch the
engine's packed velocity tensor once. Writing both components for every selected body uses one
setter. Writing only a subset also reads the packed tensor to preserve the other components.
This example continues the :ref:`Python usage <isaacsim-context-physics-python-usage>`, which creates ``context`` and ``paths``:

.. literalinclude:: snippets/read_write.py
   :language: python
   :start-after: # [start-batch-velocity]
   :end-before: # [end-batch-velocity]

``write_batch`` can also combine disjoint path groups for one fixed-shape numeric engine attribute.
The context validates and packs the values before calling the native setter. A batch that requires
independent engine setters fails with ``NOT_SUPPORTED``. Once dispatched, the engine owns the
setter's failure behavior.

Rigid-body fields with USD schema names map to operations of the engine's rigid-body view, one
row per body:

.. list-table::
   :header-rows: 1

   * - Context field
     - Engine operation
   * - ``physics:velocity``, ``physics:angularVelocity``
     - ``velocities``, split into linear and angular components
   * - ``physics:rigidBodyEnabled``
     - ``disable-simulations``, inverted
   * - ``physxRigidBody:disableGravity``
     - ``disable-gravities``
   * - ``rigid-body:masses``, ``rigid-body:inv-masses``, ``rigid-body:densities``
     - ``masses``, ``inv-masses``, ``densities``, as ``(N, 1)`` columns

Only a supported engine operation serves these names. When an engine registers the operation
without supporting it, as Newton does for ``disable-simulations``, the context reports the field
as missing without the ``physics_owned`` detail, so a local context reads or writes the stage
attribute instead, while nothing runs or inside a participant. During a run, a local context
treats these fields outside a participant as engine data by name for every engine: it reads them
from the engine where the engine simulates the stage in its process, refuses what physics does not
serve, and refuses them elsewhere (see isaacsim.context.local).

Reading and writing articulation fields
=======================================

Use ``articulation:<field>`` to request data in the articulation's DOF or link order,
including when a root also serves rigid-body attributes. For example,
``articulation:masses`` gives one mass per link and ``articulation:dof-limits`` gives
the lower and upper limit of each DOF. The ``:shape`` suffix returns each articulation's
field dimensions. To learn the DOF order, read ``articulation:dof-names``.

Engines do not publish the paths or types of an articulation's DOFs, joints, and links. For an
articulation that physics simulates, ``articulation:dof-paths``, ``articulation:dof-types``,
``articulation:joint-paths``, ``articulation:joint-types``, and ``articulation:link-paths`` raise
``NOT_SUPPORTED`` with the ``physics_owned`` and ``read_form`` details. The stage lists them in its own order, which
can differ from the engine's order of names and DOF columns. Read them before the simulation
starts, and pair them by name with ``articulation:dof-names``, ``articulation:joint-names``, and
``articulation:link-names``.

To update selected elements of a numeric articulation field, write
``articulation:<field>:masked``. Append a final axis of length two to the full field shape.
Each pair contains the new value and a selection flag, with 1 selecting the value and 0
preserving it. For example, ``articulation:dof-limits:masked`` takes an array shaped
``(articulations, DOFs, 2, 2)``. The context merges selected values into the current field
before calling its setter. Full-field writes take the regular field name and shape.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
