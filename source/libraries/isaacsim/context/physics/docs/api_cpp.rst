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

.. _isaacsim-context-physics-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Include ``isaacsim/context/physics/PhysicsContext.hpp``. Link
``isaacsim::context-physics``. All declarations are in the
``isaacsim::context::physics`` namespace.

.. code-block:: cpp

    #include <isaacsim/context/physics/PhysicsContext.hpp>

    using namespace isaacsim::context::physics;

Reading and writing
===================

Attributes are named after the data of an entity view, such as ``transforms``. The
physics manager's active engine resolves the entity types, such as ``articulation`` or
``rigid-body``, whose views can wrap a selection. The first of them, in the engine's
order, whose view serves the name handles the access, so when several types serve a
name, such as ``masses`` for an articulation root that is also a rigid body, the
earlier type wins. Reading ``physics-entity-types`` returns the resolved types, the
same list for each given path. Paths can be regular expressions, which the engine
expands. For patterns, values have one row per entity of the view, in its order. For
absolute literal prim paths, each row belongs to the given path that is its prim or
its nearest ancestor, and values have one row per given path, in their order; a path
listed more than once repeats the row of its first listing, and several rows for one
prim fail with ``StatusCode::eNotSupported``. A literal path that owns no row is
absent. When the two orders differ, reads reorder prim paths and tensors whose getter
has one leading row per entity, and writes reorder values for a setter with one
leading row per entity and fixed other dimensions. A scoped numeric field can also
use the supplied tensor's shape for dynamic trailing dimensions when its rank and known
extents match. Other operation values, such as multi-buffer operations, fail with
``StatusCode::eNotSupported``. A shape mismatch for a fixed-shape setter fails with
``StatusCode::eInvalidArgument`` in either order.

.. code-block:: cpp

    auto context = makePhysicsContext();
    const std::vector<std::string> paths{ "/World/envs/env_.*/Cube" };
    auto transforms = context->read(paths, "transforms");
    auto written = context->write(paths, "velocities", velocities);

The context caches the resolved entity types by engine and exact path list, and
views by engine, entity type, and exact path list. Later accesses with equal paths
in the same order use them again. When you initialize or invalidate the physics
manager, the context clears the cache.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Name
     - Value
   * - ``prim-paths``
     - Read-only resolved prim path of each row (string).
   * - ``<operation>:shape``
     - Read-only shape of one entity's value of a tensor operation, without the
       leading entity dimension (int64, one row like the values).
   * - A tensor operation, such as ``transforms``
     - The operation's data. Multi-buffer operations use ``Values::ArrayList``.
   * - A metadata entry, such as ``num-dofs`` or ``dof-names``
     - Read-only, repeated for each row like the values: an (N, 1) array for a
       scalar, an (N, K) array for an integer list, a string, or a string list.

Accesses fail with ``StatusCode::ePreconditionFailed`` unless exactly one
physics engine is active. A context made with ``makePhysicsContext(stageId)`` also
fails them with ``StatusCode::ePreconditionFailed`` while the engine reports that it
is attached to another stage, or cannot report its stage. It uses an engine that
reports no stage, as 0. Reads of names that no resolved entity view serves, including
every name when the engine has no entity-type resolver, fail as absent, with
``StatusCode::eInvalidArgument`` and the absence detail; writes of them fail with
``StatusCode::eNotFound``, and writes to read-only names with
``StatusCode::eInvalidArgument``. Reads and writes at an explicit time, and
stage, prim and parameter operations, fail with
``StatusCode::eNotSupported``. ``finalize`` has no transition and succeeds.

Every context shares the process's physics engine, which takes one data call at a time, including
``hasAttribute``. A call on another thread waits for the active one through
``isaacsim::usd::ovstage::runBlockingWait()``, so a Python caller does not hold the interpreter lock
meanwhile. A call made on the thread of the active call, such as from its engine callback, cannot
wait for it and fails with ``StatusCode::eUnavailable`` and the ``g_kPhysicsOwnedDetail`` detail.
When the applicable engine catalogs omit a field, such a ``read`` fails as absent
(``StatusCode::eInvalidArgument`` with the absence detail), such a ``write`` fails with
``StatusCode::eNotFound``, and such a ``hasAttribute`` returns false. Scoped fields use the named
entity's catalog. The unpublished articulation topology fields (``articulation:dof-paths``,
``dof-types``, ``joint-paths``, ``joint-types`` and ``link-paths``) fail with
``StatusCode::eUnavailable`` although the catalogs omit them, since only the views can tell whether
physics simulates the prim. An engine callback must not wait for a data call that another thread
makes, nor drive the simulation, such as by starting or stopping its run, since a waiting call may
hold off the simulation. A context made with ``makePhysicsContext(stageId)`` over a stage that the
engine does not simulate fails every data call with ``StatusCode::ePreconditionFailed`` instead,
without waiting for a call in progress.

A view whose rows the engine does not identify by prim path serves a ``read``,
``readBatch`` or ``write`` of one path, or a ``write`` of values that repeat one row, in
its own order, since their values cannot be misplaced. Other calls, including
``readAttributes``, fail with ``StatusCode::eNotSupported``. Failures of a name that a
view serves carry the ``g_kPhysicsOwnedDetail`` detail, except a missing name or prim,
so a caller such as a local context does not retry them on the stage; ``isPhysicsOwned``
checks for it.
