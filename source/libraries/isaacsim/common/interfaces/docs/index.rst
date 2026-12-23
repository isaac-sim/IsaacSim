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

.. _isaacsim-common-interfaces:
.. _isaacsim-common-interfaces-overview:

==========================
isaacsim.common.interfaces
==========================

The header-only C++ interfaces in ``isaacsim.common.interfaces`` let components read and
write simulation data and schedule work. Calls report failures without throwing exceptions.
A ``Result<T>`` contains either a value or a ``Status``. Each ``Status`` includes a
``StatusCode``, a message, and typed diagnostic details.

Use ``Result`` for asynchronous operations or operations across threads or processes. Also use it
for operations that run every simulation step or must not throw. Synchronous authoring APIs that
throw use :ref:`isaacsim.common.exceptions <isaacsim-common-exceptions>`. To convert a failed
``Result`` into an exception at such a boundary, call ``getValue()`` or throw ``StatusError`` with
the failed ``Status``. Checked value access also applies to ``Result<void>``. Python bindings
translate ``StatusError`` to ``isaacsim.common.exceptions.StatusError``.

.. _isaacsim-common-interfaces-concepts:

Concepts
--------

Time
    ``Timestamp`` is a signed 64-bit count of simulation nanoseconds. ``Duration`` is ``std::chrono::nanoseconds``.

Simulation data
    ``IData`` reads and writes one attribute for a batch of prims, at the current time or an explicit
    ``Timestamp``. ``Paths`` selects the prims and ``Values`` holds one value per prim.

    For several attributes at one instant, ``read_batch(paths, attributes)`` returns one value per
    attribute in the requested order, each what ``read()`` returns for it. A provider without its
    own batch read returns numeric arrays whose leading dimension follows the explicit path list. A
    ``RemoteContext`` batch has two exceptions. First, without a time it is not one state, in two
    cases. While the host's run is paused, the host's table reads its columns live and not
    atomically, so a write while they are read can show in one column and not the other. A batch the
    host's table refuses as not supported, such as one of text or of poses the host derives, is read
    column by column from the host, so its columns can come from different states while paused or
    during a run. With a time, every column is read at that time. Second, a batch the host's table
    serves packs the rows of that table as the client reads it (its ``read_attributes()``), so a
    column can be laid out as those rows are rather than as ``read()`` gives it. On OVStage, a read
    that selects prims storing the attribute together with prims that show an unauthored schema
    fallback of another type can return the fallback's bytes read as the stored type, or read that
    prim as if it had no value. Read such prims separately.
    Use ``read_attributes()`` when some prims may lack an attribute or have differently shaped rows.
    It returns a CPU table with a row for every selected prim. To submit several changes together, call
    ``write_batch()`` with a sequence of ``(paths, attribute, values)`` entries. Each provider determines
    which groups it can publish atomically.

Retained array values
    ``Values::ArrayList`` holds several numeric arrays, each with a leading dimension for the
    selected prims. Python represents these values as a tuple of arrays. Local OVStage reads keep
    CPU or CUDA allocations. Producers must not mutate published storage. Remote contexts transfer
    array contents using their transport. Publication times use the existing ``readWithTimestamps``
    interface, which a remote context serves only when its service serves publication times, and
    historical reads use ``read(time=...)``. See :ref:`isaacsim-common-frames` for
    the render-output convention.

Prim authoring
    ``IPrim`` describes scene edits (variants, API schemas, prims and attributes),
    subtree cloning, and schema queries. Stages apply supported operations immediately. Views
    publish supported edits with their activation output. Unsupported capabilities report
    ``NOT_SUPPORTED``. ``IStage`` declares stage creation and saving, references, and named
    configuration parameters only. A stage implementation, such as a context, also implements
    ``IData`` and ``IPrim``.

Simulation view
    ``ISimulationView`` combines data access and prim authoring with a worker's activation loop.
    ``step()`` publishes the previous activation's output and waits for the next activation. Python
    exposes the same interface. The local ``SimulationView`` implements it. ``IData``
    remains limited to attribute reads and writes.

Simulation control
    A simulation backend implements ``ISimulationControl`` so that a host can inspect
    ``SimulationTiming``, step to a target time, or step asynchronously, run until a time or
    until stopped without waiting, and pause. An asynchronous step returns an ``IWaitHandle``
    that cancels the wait.

Participant
    ``IParticipant`` is the base of an engine or adapter that a host schedules on its own worker
    thread. It reports ``getNextActivationTime()``, and the host finally closes it with ``close()``.
    The host drives it through a capability. ``IViewParticipant`` is the view capability. The host
    calls ``initialize(view)`` with the participant's ``ISimulationView``. Then it calls
    ``execute()`` at each activation, and ``onPublished()`` once that activation's output is
    published in the host's process. In a process that joins a remote run, ``onPublished()`` follows
    the host's acceptance of the output instead, which may precede publication. Every write
    through the view is a publication that triggers the participant's reactive consumers. Other
    capabilities, such as OVStage's ``IOrdinalParticipant``, are implemented alongside
    ``IParticipant``. When you attach a participant, a host rejects it if the host cannot drive any
    of its capabilities.

Simulation state
    ``SimulationState`` is one of ``eUnspecified``, ``eCreated``, ``eRunning``, ``ePaused``, ``eCompleted``, or
    ``eFailed``.

View context
    ``SimulationViewContext`` holds a component identity, an optional rate, and an optional output latency. A
    component without a rate is reactive: it activates when a producer publishes output rather than on a fixed
    cadence. Set ``rate`` to an exact ``RationalRate`` such as 30000/1001. In Python, use
    ``RationalRate.from_hz()`` to convert a decimal frequency before you create the context.

.. _isaacsim-common-interfaces-status-codes:

Status codes
------------

Each ``StatusCode`` names the category of a failure so callers can react without parsing messages.

.. list-table::
   :header-rows: 1
   :widths: 30 30 40

   * - C++
     - Python
     - Meaning
   * - ``eInvalidArgument``
     - ``INVALID_ARGUMENT``
     - An argument is malformed or outside its domain.
   * - ``eNotFound``
     - ``NOT_FOUND``
     - A referenced entity does not exist.
   * - ``eAlreadyExists``
     - ``ALREADY_EXISTS``
     - The entity to create already exists.
   * - ``eWriteConflict``
     - ``WRITE_CONFLICT``
     - A write collides with another write.
   * - ``eOutOfRange``
     - ``OUT_OF_RANGE``
     - A value lies outside the supported range.
   * - ``ePreconditionFailed``
     - ``PRECONDITION_FAILED``
     - The system is not in the necessary state for the operation.
   * - ``eTimeout``
     - ``TIMEOUT``
     - The operation did not complete in time.
   * - ``eNotSupported``
     - ``NOT_SUPPORTED``
     - This implementation does not support the operation.
   * - ``eInternalError``
     - ``INTERNAL_ERROR``
     - An unrecoverable implementation failure occurred.
   * - ``eDataLoss``
     - ``DATA_LOSS``
     - Data was lost or corrupted.
   * - ``eCancelled``
     - ``CANCELLED``
     - The caller cancelled the operation.
   * - ``eUnavailable``
     - ``UNAVAILABLE``
     - The service or endpoint is not available, for example closed or unreachable.
   * - ``eResourceExhausted``
     - ``RESOURCE_EXHAUSTED``
     - A bounded resource is full, or a request exceeds a size limit.
   * - ``eAmbiguousWrite``
     - ``AMBIGUOUS_WRITE``
     - The outcome of a write could not be determined.
   * - ``eFenced``
     - ``FENCED``
     - The endpoint stopped serving its participant after a failure it could not contain.
   * - ``eStopped``
     - ``STOPPED``
     - The run stopped normally, so the operation can no longer take effect.

The ``isaacsim.common.exceptions`` module exports the Python ``StatusCode`` enumeration.

Python exposes ``ISimulation``, ``IData``, ``IPrim``, ``IStage``, ``IContext``, and ``SimulationState`` from
``isaacsim.common.interfaces``. ``IContext`` is the base class of stage contexts and views; ``IPrim`` and
``IStage`` are abstract base classes that implementations register with. Implementations bind their operations
themselves. ``ISimulation`` declares lifecycle control only.
Before you pass an implementation to consumers, construct it explicitly.

See :doc:`api_cpp` and :doc:`api_python` for language-specific usage.

Selecting columns from one numeric field
========================================

Use ``read_columns(paths, attribute, columns)`` for a subset of axis one of a numeric field.
For example, ``read_columns(["/Robot"], "articulation:dof-limits", [2, 0])`` returns the lower
and upper limits of DOF 2 followed by those of DOF 0. Negative indices count from the end,
and repeated indices repeat the corresponding member in the result. The USD articulation
provider reads the selected joints or links directly. Providers with a dense field gather
the columns from the full array.

.. toctree::
    :maxdepth: 2

    api_cpp
    api_python
