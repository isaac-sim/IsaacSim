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

.. _isaacsim-simulation-python-guide:

============
Python guide
============

Import the simulation owner, participants, and rates from ``isaacsim.simulation``.
The module also exposes the shared contracts from ``isaacsim.common.interfaces``.
``SimulationView`` is a context (``isaacsim.common.interfaces.IContext``), so client APIs accept it,
and binds data access to stage input and output only: it serves no engine data apart from some body
fields, as :ref:`What a participant's view serves <isaacsim-simulation-view-data>` describes. Its
``read()`` returns a ``warp.array`` for numeric values. Its ``write()`` accepts the inputs that the
owning participant accepts. ``Simulation`` handles the lifecycle only: it is no context and has no
data access. Code
outside the simulation reads and writes the stage's data through a context over the stage, such as a
``LocalContext`` from ``isaacsim.context.local``, as :ref:`Data and stage rules
<isaacsim-simulation-data-rules>` describes; :ref:`isaacsim-simulation-owner-data-migration` lists
where each former data call moves. The module re-exports
``StatusError`` and ``StatusCode``. Times and durations are integers in nanoseconds.

.. _isaacsim-simulation-python-summary:

Summary
=======

* ``make_simulation``
* ``Simulation``
* ``SimulationView``
* ``SimulationViewContext``, ``RationalRate``, ``Period``, and ``Cadence``
* ``FrameClock``
* ``IParticipant``
* ``IViewParticipant`` and ``PythonParticipant``
* ``ParticipantActivation``, ``SimulationState``, and ``SimulationTiming``
* ``StatusError``
* ``StatusCode``

.. _isaacsim-simulation-python-usage:

Usage
=====

Use the owner as a context manager so ``close()`` runs on exit. Read progress through the
``simulation.state``, ``simulation.current_time``, and ``view.current_time`` properties:

.. literalinclude:: snippets/usage.py
   :language: python
   :start-after: # [start-usage]
   :end-before: # [end-usage]

Attach an application participant that must publish state before time zero with
``simulation.attach_participant("setup", position=3, initialization=True)``. Its view's first
``step()`` returns the initialization activation, where ``view.current_time`` is -1. Its second
``step()`` returns the activation at time zero. See :ref:`Application workflow
<isaacsim-simulation-workflow>` for the initialization order.

A context's ``write_batch()`` and ``read_attributes()``, such as those of a ``LocalContext`` over
the stage, access several attributes together; :ref:`Data and stage rules
<isaacsim-simulation-data-rules>` shows both, when a batch needs a time, and how to give a run its
starting values. The methods
``suspend_participant``, ``resume_participant``, and ``is_participant_suspended`` hold and release
a participant; see :ref:`Suspending participants <isaacsim-simulation-suspend>`.

.. _isaacsim-simulation-python-errors:

Errors and shutdown
-------------------

Failed calls raise ``StatusError``, whose ``code`` is a ``StatusCode`` and whose ``details``
dictionary holds diagnostics such as the failing participant:

.. literalinclude:: snippets/errors.py
   :language: python
   :start-after: # [start-errors]
   :end-before: # [end-errors]
   :dedent: 4

When you release an unclosed simulation, it releases the GIL before it joins the workers. At
interpreter exit, open simulations close before the non-daemon threads join. As a result,
application workers blocked in ``view.step()`` wake up. If a ``with`` block already raises an
exception, a ``close()`` failure becomes a ``RuntimeWarning``. The warning does not replace the
original exception. The Python example is :ref:`Python component rates and data-dependent
orchestration <isaacsim-libraries-example-simulation.multirate.python>`.

Participants in other processes
-------------------------------

Python binds a remote participant with ``simulation.bind_endpoint(context)`` and makes a binder
with ``simulation.endpoint_binder(rate)``. In the participant's process,
``SimulationView.create(endpoint)`` makes its view. See :ref:`Participants in other processes
<isaacsim-simulation-remote-participants>` for the concept. The Python example is :ref:`Multiprocess
orchestration <isaacsim-libraries-example-simulation.multiprocess.python>`.

.. _isaacsim-simulation-python-context:

SimulationViewContext
=====================

Pass ``rate`` as a ``RationalRate`` for a fixed-rate component. Omit it for a reactive component:

.. literalinclude:: snippets/context.py
   :language: python
   :start-after: # [start-context]
   :end-before: # [end-context]

To convert a decimal frequency or specify other fractions, see :ref:`Specifying a rate
<isaacsim-simulation-rates>`.

``SimulationState`` and ``SimulationTiming`` are shared with
``isaacsim.common.interfaces``. See :doc:`isaacsim-simulation/api_python` for their members.

.. _isaacsim-simulation-python-participants:

Implement a participant
=======================

``IParticipant`` is the base of every engine that a host schedules on its own worker thread. You do
not subclass it directly. Native engines, such as the Physics participant, supply a native
OVStage capability instead. If a host cannot drive any capability of a participant, it rejects that
participant at attachment.

Subclass ``IViewParticipant`` to implement such an engine in Python. Call ``super().__init__()``.
Define ``initialize(view)``, ``get_next_activation_time()``, ``execute(activation)``, and
``close()``. ``initialize(view)`` receives the participant's
:class:`~isaacsim.common.interfaces.ISimulationView`. Its reads see the input of the current
call. The host publishes the writes made through the view as the participant's output when the call
returns. The view carries stage input and output only; to read or command physics, use the process's
own context (:ref:`isaacsim-simulation-view-data`). Every write triggers the participant's reactive
consumers. The host holds the Python Global Interpreter Lock (GIL) only during each call. Python
thread-local state persists until the worker exits, when its finalizers run on that worker.
``close()`` runs on the closing thread after worker exit and cannot access the worker's thread-local
state. Close the simulation before interpreter shutdown. Raise
``isaacsim.common.exceptions.StatusError`` to report a specific ``StatusCode``. Any other exception
fails the run with ``StatusCode.INTERNAL_ERROR``.

.. literalinclude:: snippets/engine.py
   :language: python
   :start-after: # [start-engine]
   :end-before: # [end-engine]

Rates and exact activation times
================================

``RationalRate`` describes a frequency. Equivalent fractions compare and hash equally. ``Period``
validates that frequency once and gives immutable time and index calculations from time zero.
``Cadence`` tracks accepted activations using the same native implementation as simulation views and
renderers. Reading its next time does not advance it.

.. literalinclude:: snippets/rates.py
   :language: python
   :start-after: # [start-rates]
   :end-before: # [end-rates]

Use ``Period.time_at(index)`` to calculate an exact deadline. Use
``Period.index_at_or_after(time_ns)`` to find an activation. These always use time zero and never
change when a cadence advances. For a single explicit cadence interval, pass ``interval_ns`` to
``next_time`` and then ``explicit_interval=True`` to ``accept``. For acceptance, the first time must
be zero. Subsequent times must strictly increase. Invalid times leave the schedule unchanged.
Timeline overflow raises ``OverflowError``. If you repeatedly add a rounded nanosecond period, drift
occurs. Use ``rate.period_s`` only for wall-clock pacing.

Pace an explicit simulation loop
================================

Use ``FrameClock`` to get exact step durations without maintaining a frame counter. Pass each
``clock.next_interval_ns()`` result to ``simulation.step()``. The first call returns one nanosecond
to activate time zero. A clock created after earlier steps still returns one nanosecond first and
keeps the existing time offset. Later calls return differences between exact period deadlines.
The clock does not advance the simulation or change participant rates.

.. literalinclude:: snippets/frame_clock.py
   :language: python
   :start-after: # [start-frame-clock]
   :end-before: # [end-frame-clock]

For an interactive loop, set ``realtime=True`` and call ``next_interval_ns()`` immediately before
each simulation step. The clock starts pacing on its first call and then waits until absolute
deadlines one interval apart, so frame work and oversleeps do not slow the average rate while
frames start within one interval of their deadline. A frame that starts more than one interval
late resets the deadline to its actual start time without catch-up bursts or skipped simulation
steps. With pacing disabled, the clock never reads wall time or sleeps. The application keeps its
own stop conditions. Use a separate clock for each loop and call it from one thread.

Run Python code as a participant
================================

``PythonParticipant`` runs a generator once per activation. The application attaches it alongside
physics and rendering participants. The runtime owns execution, ordering, failure handling and
generator cleanup. Each yield finishes an activation. A return completes the task. The generator
receives only its activation-scoped data context.

.. literalinclude:: snippets/python_participant.py
   :language: python
   :start-after: # [start-control]
   :end-before: # [end-control]
   :dedent: 4

Read ``value``, ``done`` and ``result`` at completed execution boundaries. The application decides
whether to suspend the finished participant and other participants after the task completes. Until
suspended, a finished ``PythonParticipant`` still receives scheduled activations and returns without
advancing the generator. For example, after a completed simulation step, call
``simulation.suspend_participant("controller")`` when ``controller.done`` is true. You should
import native extensions before simulation starts. Python thread-local state persists between
activations, but you must finish thread-affine context managers before you yield. Closing an
unfinished generator can unwind it on the owner's thread after the worker exits.

To run a participant at 120 Hz and publish at 30 Hz, pass ``output_rate`` when you attach it:

.. literalinclude:: snippets/python_participant.py
   :language: python
   :start-after: # [start-output-rate]
   :end-before: # [end-output-rate]
   :dedent: 4

The generator runs every 8.33 ms of simulated time. Check that the view's ``output_time`` is not
``None`` before writing; a write on an activation without an output time raises ``StatusError``. The
first activation after any initialization has output time zero, and every fourth activation after
that owns the next output. Omitting ``output_rate`` allows output on every activation.

``PythonParticipant`` receives an :class:`~isaacsim.common.interfaces.ISimulationView`. Its
generator can read, write, clone and remove prims within an activation. Yield to finish an
activation. Do not call ``view.step()`` because the scheduler owns advancement.

Subclass ``IViewParticipant`` for the same view access with an explicit callback lifecycle, or use
``PythonParticipant`` for a generator. These callbacks must not block on external requests. The
owner ``close()`` joins workers before participant cleanup. Optional ``on_stopped()`` cancels
requests when the worker exits. The optional ``on_published()`` callback runs after activation
output is sealed, even when the owner pauses before the next activation; in a process that joins a
remote run, it runs once the host accepted the output, which may precede sealing. It may
acknowledge receipts but must not access activation data. Close the simulation to release its
participants and cancel pending application requests. An application worker thread is not
necessary.

See :doc:`isaacsim-simulation/api_python` for the complete Python API reference.
