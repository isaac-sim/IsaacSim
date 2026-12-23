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

.. _isaacsim-common-interfaces-api-python:

==============================
Python guide and API reference
==============================

The Python API exposes the simulation data and stage interfaces that other libraries implement or
consume. Implementations such as ``isaacsim.context.usd.UsdContext`` derive from these interfaces.
You can pass their objects as contexts to Python APIs. Failures raise
``isaacsim.common.exceptions.StatusError``.

.. _isaacsim-common-interfaces-python-summary:

Summary
=======

* ``Query`` and ``PrimPaths``
* ``ISimulation``
* ``SimulationState`` and ``SimulationTiming``
* ``RationalRate``, ``Period``, ``Cadence``, and ``SimulationViewContext``
* ``IParticipant``, ``IViewParticipant``, and ``ParticipantActivation``
* ``IContext``, a context that client APIs operate on
* ``IData``, batched data access, and ``TypedRead``, values read with their stored type
* ``IStage``, stage creation, configuration and authoring
* ``IExecutionEndpoint``, an opaque handle to one participant's execution

Simulation participants and rates
=================================

The shared participant base classes and timing utilities are available here without importing the
local simulation host. ``isaacsim.simulation`` re-exports the same classes and adds ``Simulation``,
``SimulationView``, and ``PythonParticipant``. For application setup and participant examples, see
:ref:`isaacsim-simulation-python-guide`.

.. autoclass:: isaacsim.common.interfaces.IParticipant
    :members:

.. autoclass:: isaacsim.common.interfaces.IViewParticipant
    :members:

.. autoclass:: isaacsim.common.interfaces.ParticipantActivation
    :members:

.. autoclass:: isaacsim.common.interfaces.RationalRate
    :members:

.. autoclass:: isaacsim.common.interfaces.Period
    :members:

.. autoclass:: isaacsim.common.interfaces.Cadence
    :members:

.. autoclass:: isaacsim.common.interfaces.SimulationViewContext
    :members:

Reusable selections
===================

For repeated access to the same selection, create a ``Query`` once. It keeps its implementation
cache between calls. A predicate query evaluates current content each time. Its membership can
change. For fixed membership, use ``PrimPaths``. This preserves path order and repetitions:

.. literalinclude:: snippets/data_access.py
   :language: python
   :start-after: # [start-selections]
   :end-before: # [end-selections]

Single strings and path lists remain convenience inputs. ``PrimPaths([])`` selects nothing.
``Query()`` selects all prims. Query builders describe selections without executing them.
Unsupported operators raise ``StatusError`` with ``NOT_SUPPORTED`` when used. For data writes, use a
path-list query. Predicates cannot write.

USD authoring and local runtime reads support conjunctions of:

* ``has(attribute)`` for value presence, including zero, false, and empty values.
* ``in_("usd-path", paths)`` and literal ``prefix("usd-path", prefix)``.
* ``contains`` on ``usd-prim-type`` (substring), ``usd-schemas`` (exact member), and
  ``usd-prim-type-hierarchy`` or ``usd-schemas-hierarchy`` (registered schema membership).

Negation, numeric comparisons and other operator/attribute combinations return ``NOT_SUPPORTED``.
The physics tensor adapter supports explicit path-list selections. Client prim wrappers retain their
resolved path-list queries, including indexed selections, so C++ and Python accessors reuse the same
cache.

.. autoclass:: isaacsim.common.interfaces.Query
    :members:

.. autofunction:: isaacsim.common.interfaces.PrimPaths

.. _isaacsim-common-interfaces-python-context:

IContext
========

The base class of the simulation objects that client APIs, such as ``isaacsim.client.stage.Stage``, operate on: stage
contexts and simulation views (``ISimulationView``). A simulation (``ISimulation``) is not one, so client APIs refuse
it with ``TypeError``. It declares no operations: each
implementation binds the methods of the capabilities it provides, such as data access (``read()`` and ``write()``),
prim authoring or stage operations. You cannot construct the type directly.
The example uses a USD context from the ``isaacsim-context`` wheel.

.. literalinclude:: snippets/contexts.py
   :language: python
   :start-after: # [start-is-context]
   :end-before: # [end-is-context]

.. autoclass:: isaacsim.common.interfaces.IContext

.. _isaacsim-common-interfaces-python-data:

IData
=====

``read()`` returns one value per path: a ``warp.array`` for numeric attributes, or ``list[str]`` and
``list[list[str]]`` for text attributes. The implementation defines what ``write()`` accepts for
numeric attributes: USD attributes accept any array-like, such as a list or a NumPy array, and a
context casts numbers written to a floating-point engine tensor to its dtype. You cannot construct
the type directly:

.. literalinclude:: snippets/data_access.py
   :language: python
   :start-after: # [start-read-write]
   :end-before: # [end-read-write]

.. autoclass:: isaacsim.common.interfaces.IData
    :members:

``read_typed()`` returns a ``TypedRead``: the values as ``read()`` returns them, their stored type
name, such as ``token`` or ``token_array``, and, with ``timestamps=True``, each path's publication
time. A read of the stage without a time refuses prims that store an attribute as different text
types, such as a token beside a string, with ``INVALID_ARGUMENT`` and the ``incompatible_rows``
detail; read them separately. For reads at a time, a genuine text mix is not detected. type_name is
None locally and may be the wire's ``string`` remotely. On OVStage, on prims without a schema that declares the
name, population keeps a name's first definition: a populated ``string`` defined after a ``token`` of the same name
reads as ``token``, and one defined before it makes both read as the ``string`` does. A populated ``string`` reads as
text when Isaac's schemas declare its name, and otherwise as ``uint64`` dictionary ids (known issues of OVStage
strings).

.. autoclass:: isaacsim.common.interfaces.TypedRead
    :members:

.. _isaacsim-common-interfaces-python-prim:

IPrim
=====

An abstract base class for objects that author prims. Python binds each implementation with ``IContext`` as its base, so
the operations, such as ``define_prim()`` or ``apply_api()``, are methods of each implementation. Contexts and
``ISimulationView`` register with it. This example uses the ``isaacsim-context`` wheel.

.. literalinclude:: snippets/contexts.py
   :language: python
   :start-after: # [start-define-prim]
   :end-before: # [end-define-prim]

.. autoclass:: isaacsim.common.interfaces.IPrim

.. _isaacsim-common-interfaces-python-stage:

IStage
======

An abstract base class for stages: creation, saving, references and parameters. Python binds each implementation
with ``IContext`` as its base, so the operations, such as ``create()``, ``save()`` or ``set_parameter()``, are methods of
each implementation. Contexts register with it.

.. autoclass:: isaacsim.common.interfaces.IStage

ISimulationView
===============

A participant worker calls ``step()`` to publish its output and wait for its next activation.
Supported prim edits use ``clone_prim`` and ``remove_prim``. They become visible after
publication. The local implementation is ``isaacsim.simulation.SimulationView``.

.. autoclass:: isaacsim.common.interfaces.ISimulationView
    :members:

ISimulation
===========

An explicitly constructed implementation supplies lifecycle control; it has no data access.
``step(duration)`` uses integer nanoseconds. ``state`` is a ``SimulationState``. The interface
itself does not create or import a local runtime.

.. autoclass:: isaacsim.common.interfaces.ISimulation
    :members:

.. autoclass:: isaacsim.common.interfaces.SimulationState
    :members:

.. autoclass:: isaacsim.common.interfaces.SimulationTiming
    :members:

Participants in other processes
===============================

``IExecutionEndpoint`` is an opaque handle to one participant's access to the execution that
schedules it. A host gets one from ``Simulation.bind_endpoint()`` of ``isaacsim.simulation``
to serve the participant to another process, and the participant's process makes a view over one,
such as a ``RemoteExecutionEndpoint`` of ``isaacsim.context.remote``, with ``SimulationView.create()``.

.. autoclass:: isaacsim.common.interfaces.IExecutionEndpoint
    :members:
