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

.. _isaacsim-libraries-concepts-scene-and-data:

========================
Reading and writing data
========================

Application code uses a context to read and write stage data. Before the first start, you
can edit the stage as described in :doc:`authoring-and-runtime`.

During a run, the simulation schedules components called **participants**, such as physics
and controllers. Each time a participant runs is an **activation**. At the end of an activation,
the simulation publishes the participant's output to World State. Most reads then return
published values. See :doc:`simulation-runtime` for how the simulation orders activations.

.. figure:: ../images/isim_7.0_base_concepts_scene_and_data.svg
   :alt: Application code uses client prims, such as RigidBody and Articulation, which read and write
         through a context such as LocalContext. In the simulation area, the simulation runs on the
         OVStage stage and activates the participants, which publish into World State. During a run,
         the context reads from World State. Where physics runs in the same process, its engine data
         calls go to physics: reads get the engine's state, and writes are commands that physics
         applies before its next step.
   :align: center
   :width: 100%

   Where a ``LocalContext`` call goes during a run.

.. _isaacsim-libraries-concepts-scene-and-data-world-state:

World State
===========

World State stores published values on the OVStage stage. The runtime reports a publication
time for each value. World State keeps only the latest value of each attribute, so a read
at an earlier time fails after a later value replaces it.

* **Writers.** Participants publish their writes at the end of each activation. Participants with
  their own engine, such as physics, write the stage directly. PhysX in the same process also
  publishes the outputs that contexts read during a run, as :ref:`First and later reads
  <isaacsim-libraries-concepts-scene-and-data-first-reads>` explains.
* **Readers.** Participants read the published values during their activations. Code outside the
  simulation reads them through a context during a run.

.. _isaacsim-libraries-concepts-scene-and-data-contexts:

Contexts
========

Choose a context based on where your code runs:

* Use ``LocalContext`` to author a stage or access a simulation in your process. It can
  also use an OVStage stage that another owner opened.
* Use ``RemoteContext`` to access a scheduled simulation served by
  :doc:`another process <processes-and-deployment>`.
* Inside a participant, use its ``SimulationView`` to access data during an activation.

``LocalContext`` uses ``UsdContext`` for stage data and ``PhysicsContext`` for physics data.
Let ``LocalContext`` route reads and writes to the right place as the simulation runs.
The ``Simulation`` object controls the run and has no data calls.

The client prims, such as ``RigidBody``, ``Articulation``, and ``Xform``, take a context as their
first argument and read and write through it. The same client code operates on each context. A call
fails with ``NOT_SUPPORTED`` when the context does not support it.

Stage contexts implement the interfaces in ``isaacsim.common.interfaces``. ``IData`` reads and
writes attributes for a batch of prims, ``IPrim`` edits prims, and ``IStage`` creates, opens,
and saves stages.

.. _isaacsim-libraries-concepts-scene-and-data-calls:

What a call reads and writes
============================

The result of a ``LocalContext`` call depends on the state of the simulation and on the caller:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Caller
     - Reads
     - Writes
   * - A participant, during its activation
     - The engine and the stage, exact for that activation
     - The stage. An engine write is a command that physics applies before its next step, so a read
       in the same activation gets the value from before the write.
   * - Other code, before the first start
     - The engine and the stage
     - An untimed write to an existing stage attribute usually takes effect immediately,
       even through a simulation server. If no selected prim has the attribute and physics
       does not own it, the write can become input at time zero.
   * - Other code, paused after the first start
     - The engine and the stage
     - A stage write takes effect at the next simulation step. Until then, a read returns
       the previous value or a schema default. If neither exists, the read fails.
       Physics applies engine commands before its next physics step.
   * - Other code, after ``stop`` and before ``close``
     - The engine and the stage directly
     - If the simulation started, call ``close()`` on it before editing stage attributes.
       If you stopped it before its first start, you can still edit the stage directly.
   * - Other code, during a run
     - The latest values in World State. For listed prims, physics in the same process returns
       the engine state after its last step.
     - Stage writes become input to the next simulation step. Physics in the same process
       applies engine commands before its next physics step, which can come later.
   * - Any code, at an explicit time
     - The values published at that time, if World State still has them. Engine data fails.
     - Fails with ``INVALID_ARGUMENT`` in every state, also inside an activation. A context's caller
       has no participant identity, so it cannot set a simulation time. A participant writes its
       output at its activation time through its view.

If you write the same stage attribute on the same prim twice before the next step, the
second write can fail with ``WRITE_CONFLICT``. A second engine command can replace a pending
command if the attribute, ordered list of paths, data type, and shape match. Some commands,
such as masked writes, remain separate.
See :ref:`engine writes <isaacsim-context-local-engine-writes>`.

The physics engine owns data such as the velocity of a rigid body. During a run, calls that
access engine data outside the cases above generally fail with ``simulation_running``.
See the :ref:`run state table <isaacsim-context-local-run-states>` for exceptions such as
world poses.

During a run, ``UsdContext`` writes only to the stage. The physics engine might ignore
the change. Use ``LocalContext`` to update the engine state.

.. _isaacsim-libraries-concepts-scene-and-data-first-reads:

First and later reads
=====================

Suppose you read a body's velocity through a ``LocalContext`` outside a participant activation.
If PhysX runs in the same process and no current value is available in World State, the context
reads the engine. Physics then includes that body's velocity in its next output.

.. figure:: ../images/isim_7.0_base_concepts_first_read.svg
   :alt: LocalContext reads a velocity from PhysX and requests publication. After physics
         publishes its next output, LocalContext reads the current velocity from World State
         without calling the engine.
   :align: center
   :width: 100%

   The velocity can change between the two reads.

The context checks for changes since the last publication. Direct calls to the engine API
can bypass this check. In that case, a read can return an older value until the next physics output.
For the supported outputs and when publication stops, see
:ref:`Physics state in the stage during a run <isaacsim-context-local-physics-state>`.

.. _isaacsim-libraries-concepts-scene-and-data-example:

Example
=======

This example authors a stage from a USD string, loads it into OVStage, and reads a rigid-body
transform through physics. The snippet file also defines ``usda_text`` and imports
``isaacsim.physics_engines.physx``, which loads the engine:

.. literalinclude:: ../../../../../source/libraries/isaacsim/context/local/docs/snippets/simulate.py
   :language: python
   :start-after: # [start-simulate]
   :end-before: # [end-simulate]

.. _isaacsim-libraries-concepts-scene-and-data-related:

Related pages
=============

* :ref:`isaacsim.usd.ovstage <isaacsim-usd-ovstage>` documents the OVStage C++ API.
* :ref:`Data and stage rules <isaacsim-simulation-data-rules>` gives the data and stage rules of a
  simulation.
* :ref:`Local contexts <isaacsim-context-library>` lists the contexts for code in the simulation
  process.
* The :ref:`run state table <isaacsim-context-local-run-states>` of ``isaacsim.context.local`` gives
  the data that a call reads or writes in each run state.
* :ref:`Common interface concepts <isaacsim-common-interfaces-concepts>` explains the shared
  interfaces.
* :ref:`Client prims <isaacsim-client-prims>` documents the typed prim wrappers.
