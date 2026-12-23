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

.. _isaacsim-libraries-concepts-simulation-runtime:

=====================
How a simulation runs
=====================

A simulation schedules participants such as physics, sensors, and controllers. Each time
a participant runs is an **activation**. A participant can run at a fixed rate or when
another participant publishes output. The simulation assigns the activation time to
the output it publishes.

.. _isaacsim-libraries-concepts-simulation-runtime-parts:

The simulation and its participants
===================================

Open the :doc:`stage <authoring-and-runtime>` before you create a ``Simulation``. Keep it
open until you close the simulation. Only one simulation can use a stage at a time.
Participants exchange data through that stage.

A participant attaches to the simulation with an identity and a pipeline position. The position is a
unique number that orders participants that activate at the same time. There are three kinds of
participants:

* **Application participants.** Your code drives a ``SimulationView`` from its own thread. Each
  ``view.step()`` call completes the previous activation and waits for the next one.
* **Participants the simulation runs.** The simulation runs the participant on a worker thread of
  its own. The physics participant, the renderer participant, the sensor participant, and
  ``PythonParticipant`` run this way.
* **Remote participants.** A participant in a client process steps through an endpoint that a
  simulation server supplies, and the host process sets its rate. A client process can also attach a
  participant that steps through a view, such as a ``PythonParticipant``, to its remote context's
  ``simulation``. Refer to
  :doc:`processes-and-deployment`.

.. _isaacsim-libraries-concepts-simulation-runtime-activations:

Activations
===========

An activation is one run of a participant at a time and a position. Activations run one at a time,
in order of time and then of position. A participant activates in one of two ways:

* **Fixed rate.** The participant activates at time zero and then at each exact multiple of its
  period. A ``RationalRate`` gives the rate as a fraction, so a rate such as 30000/1001 Hz does not
  drift.
* **Reactive.** The participant has no rate. It activates at time zero, and then each time a
  participant that it watches publishes output. An activation that writes nothing does not trigger a
  reactive participant.

A participant can also have an initialization activation before time zero. The simulation publishes
the writes of that activation before time zero.

.. figure:: ../images/isim_7.0_base_concepts_timeline.svg
   :alt: A timeline from 0 to 100 milliseconds with three rows. The producer, at 60 Hz and position 1,
         activates seven times and writes output at 0, 33.3, 50, 66.7, and 100 milliseconds, but not
         at 16.7 and 83.3 milliseconds. The reactive controller, at position 2, activates at time zero and at
         the four later producer publications. The reporter, at 30 Hz and position 3, activates at 0, 33.3,
         66.7, and 100 milliseconds and writes no output.
   :align: center
   :width: 100%

   The activations of the :ref:`multirate example <isaacsim-libraries-example-simulation.multirate.python>`
   during a 100 ms run. At a shared time, the producer activates first, then the controller, then the
   reporter.

.. _isaacsim-libraries-concepts-simulation-runtime-data:

Inputs and outputs
==================

During an activation, a participant reads the outputs that the simulation published at earlier times
and positions. It does not see its own writes of that activation. The simulation publishes the writes
of an activation at the time and position of that activation, when the activation completes.

The simulation keeps the published values in World State, on the OVStage stage. World State keeps only
the latest value of each attribute. For this reason, activations run in time and position order: an
activation starts only after all the outputs that it can read are published. Refer to
:doc:`scene-and-data`.

.. _isaacsim-libraries-concepts-simulation-runtime-time:

Simulation time
===============

Simulation time is an integer number of nanoseconds. The simulation does not pace simulation time to
wall-clock time: a run goes as fast as its participants permit. To pace a loop in Python, use
``FrameClock`` with ``realtime=True``.

.. _isaacsim-libraries-concepts-simulation-runtime-states:

Run states
==========

A simulation is in one of these states: ``CREATED``, ``PAUSED``, ``RUNNING``, ``COMPLETED``, or
``FAILED``. ``COMPLETED`` and ``FAILED`` are terminal. A new run needs a new simulation. A reader
that cannot get the state, such as a remote context's ``simulation`` in some cases, reports
``UNSPECIFIED``.

.. figure:: ../images/isim_7.0_base_concepts_run_states.svg
   :alt: CREATED goes to PAUSED with create(). PAUSED goes to RUNNING with play(), step(),
         step_to(), or run_until(). RUNNING goes back to PAUSED when the run reaches its target, or
         after pause(). From any nonterminal state, stop() gives COMPLETED and fail() gives FAILED.
         An error or timeout can also end the run in FAILED.
   :align: center
   :width: 100%

   The run states and the calls that change them.

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Call
     - Result
   * - ``create()``
     - Moves a new simulation from ``CREATED`` to ``PAUSED``.
   * - ``step(duration)``, ``step_to(time)``
     - Runs to a target time and waits. The simulation pauses at the target.
   * - ``run_until(time)``
     - Starts or extends a run to a target time and does not wait.
   * - ``play()``
     - Runs until ``pause()`` or ``stop()``, and does not wait.
   * - ``pause()``
     - Stops the run at the earliest time that it can. The state stays ``RUNNING`` until the run
       reaches that time.
   * - ``stop()``
     - Ends the run. The state becomes ``COMPLETED``. A ``FAILED`` simulation stays ``FAILED``.

The first start runs the initialization activations. After the first start, a single-process
simulation can still attach and remove fixed-rate controllers. The simulation has exclusive access to
the stage until you close it.

.. _isaacsim-libraries-concepts-simulation-runtime-example:

Example
=======

This example attaches one application participant at 60 Hz and runs the simulation for 100 ms:

.. literalinclude:: ../../../../../source/libraries/isaacsim/simulation/docs/snippets/usage.py
   :language: python
   :start-after: # [start-usage]
   :end-before: # [end-usage]

.. _isaacsim-libraries-concepts-simulation-runtime-related:

Related pages
=============

* :ref:`isaacsim.simulation <isaacsim-simulation>` documents the ``Simulation`` owner, its views, and
  participants.
* :ref:`Specify a rate <isaacsim-simulation-rates>` explains participant rates.
* :ref:`Runtime-owned participants <isaacsim-simulation-participants>` explains the participants that
  the runtime owns.
* :ref:`Python guide <isaacsim-simulation-python-guide>` shows how to write a participant in Python.
* :ref:`Physics participants <isaacsim-physics-manager-participants>` explains the physics
  participant.
* :ref:`Data and stage rules <isaacsim-simulation-data-rules>` gives the rules for writes and
  publications.
