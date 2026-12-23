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

.. _isaacsim-physics-registration:

=============================
isaacsim.physics.registration
=============================

Use this module to register physics simulation callbacks and tensor factories with the
backend-neutral physics runtime.

Threading
---------

Contexts call an engine's entity factories, type resolvers and views one data call at a time for the
whole process, from any thread: an activation, a helper thread, a server's thread that reads for a
remote client, or the physics participant's thread when it publishes after a step. Entity views and
scene queries that users drive directly are not serialized with these calls. A Python engine's
callbacks run with the Python interpreter lock taken. During a run, a ``LocalContext``'s engine
writes reach the engine only through physics: the engine's setters run on the physics participant's
thread, before each step, for the writes it filed, and must change engine state only. Direct
``PhysicsContext`` and entity-view writes run the setters on the caller's thread: inside a
participant's activation they never overlap a step or physics' apply, and from outside an activation
they are outside this contract, as before, and race physics' apply. While a call holds the engine, a
data call that needs the engine and that one of its callbacks makes through a context on the same
thread fails instead of waiting. A callback must not wait for another thread's data call or drive
the simulation.
See :ref:`the engine contract <isaacsim-physics-manager-engine-contract>`.

Participant hierarchy configuration
-----------------------------------

``PhysicsConfig.hierarchy_computation_model`` selects how a physics participant derives body and
descendant world transforms. See :ref:`isaacsim-physics-manager-participants` for application usage.

An ``EngineExecution`` receives the choice through ``setHierarchyComputationModel`` before
``initialize``. A Python execution object returned by ``SimulationBackend.execution_factory`` or
``EngineConfig.create_execution`` can provide ``set_hierarchy_computation_model(model)``. The
callback receives ``"auto"``, ``"cpu"``, or ``"gpu"`` once before initialization and keeps the
selection for that execution. It does not change other executions or the physics device.

``PhysicsConfig.publish_transforms`` reaches an ``EngineExecution`` through
``setPublishTransforms`` before ``initialize``, and a Python execution object through an optional
``set_publish_transforms(enabled)`` method. When disabled, the execution solves without writing any
transform, ``execute`` reports no output, and ``getOutputs()`` names no transform attribute.
``PhysicsParticipant`` still reports each step with a scheduled output, so an in-process host keeps
triggering reactive participants. Without an output rate, every step has one. An execution without
the override or method accepts enabling and rejects disabling with ``NOT_SUPPORTED``.

An execution that updates OVStage population during a run reports each such output through
``lastOutputWroteWithoutRangeHistory``, or a Python execution object through an optional
``last_output_wrote_without_range_history()`` method, so the simulation's stage input record tells a
renderer whose window holds it to reread the stage rather than only the window's range history.

An execution reports what each output wrote through ``lastOutputWrites``, or a Python execution
object through an optional ``last_output_writes()`` method: an output that may add or remove
prims, give a prim an attribute's first value, or change a prim's type, applied schemas or parent
must be reported as structure. Without a report, an output counts as writing values of attributes
its prims already held.

A C++ ``EngineExecution`` can also override ``getOutputs()`` to name every attribute it writes; a
host whose stage is a copy in another process then reads and sends only those. Python executions
do not declare outputs, so every changed attribute is read.

An execution without this optional callback accepts ``"auto"`` and rejects explicit requests
with ``NOT_SUPPORTED``. Callback failures fail participant initialization and keep the first
failure; the host must still close the execution. Explicit CPU or GPU evaluation must fail
initialization or publication if it cannot complete, rather than use another model.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
