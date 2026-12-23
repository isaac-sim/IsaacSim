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

.. _isaacsim-physics-registration-api-python:

==============================
Python guide and API reference
==============================

.. currentmodule:: isaacsim.physics.registration

The registration package contains the shared simulation callback structures, registry operations,
subscriptions, and tensor registration vocabulary.

Run a Python engine as a physics participant
============================================

Assign ``SimulationBackend.execution_factory`` before registering the simulation to support
``isaacsim.physics.manager.make_physics()``. The factory returns a fresh execution with these methods:

* ``initialize(stage_pointer, stage_id, input_ordinal, output_ordinal)`` borrows the stage pointer, for
  example with :func:`isaacsim.usd.ovstage.borrow_stage`, and prepares the engine from the input snapshot. It
  returns ``None``.
* ``execute(time_ns, elapsed_ns, input_ordinal, output_ordinal)`` advances physics and returns a Python ``bool``
  (not ``numpy.bool_``) reporting whether it wrote output. The first activation has zero elapsed time and must not advance physics.
* ``close()`` releases the borrowed stage and returns ``None``. It must also handle partial initialization.

An execution that supports a separate participant output rate declares the boolean attribute
``supports_output_rate = True``. On an activation without a scheduled output, its
``execute`` method receives ``None`` for ``output_ordinal``. It advances physics and returns
``False`` without writing to the stage.

An execution can also provide ``set_hierarchy_computation_model(model)`` and
``set_publish_transforms(enabled)``, which receive the participant's ``PhysicsConfig`` choices once
before ``initialize``. Without ``set_publish_transforms``, the participant cannot turn transform
publication off. An execution that updates OVStage population in ``execute`` must also provide
``last_output_wrote_without_range_history()``, which returns ``True`` after such an output, so the
simulation's stage input record tells a renderer whose window holds it to reread the stage. The
method must have no side effects, since it may also be asked between outputs. Anything but
``False`` is taken as ``True``; a malformed value or an exception goes to ``sys.unraisablehook``
and does not fail the participant.

An execution can also provide ``last_output_writes()``, which reports what its latest output
wrote: ``"existing_values"`` for values of attributes the prims already held, ``"structure"`` for
an output that may add or remove prims, give a prim an attribute's first value, or change a prim's
type, applied schemas or parent, ``"none"`` for an output that wrote nothing, or
``"continued_transform_journal"`` for an output that wrote only the transform journal, the
transforms of the prims it lists and the world matrices derived from them, and listed the same
prims as the output before it. An execution whose outputs may change structure must report
``"structure"`` for them. The simulation asks after every ``execute`` that may publish output and does
not fail, also one that returns ``False``; the output of ``initialize`` always counts as
``"structure"``. Without the method, every output counts as
``"existing_values"``. The method must have no side effects. A value that is not a ``str``
(``TypeError``), any other string (``ValueError``) or an exception counts as ``"structure"``, goes
to ``sys.unraisablehook`` and does not fail the participant.

Write only at the assigned output ordinal. The simulation host seals output after each call;
the engine must not advance the stage's write floor. Exceptions from the other methods fail the
participant and are reported through the simulation's status error. Assign ``None`` to disable participant support.

To create a backend from configuration instead, subclass ``EngineConfig`` and implement
``create_execution(engine)``. Pass this configuration as ``PhysicsConfig.engine_config``. The method
must validate the engine name and return an execution with the same methods listed above. Its
``close()`` must also release registrations and other backend resources, including when initialization
never ran. On creation failure, release any resources created before raising. On cleanup failure,
retain the resources needed to retry ``close()``. The physics manager does not import specific engines.

.. automodule:: isaacsim.physics.registration
    :members:
    :undoc-members:
    :show-inheritance:
