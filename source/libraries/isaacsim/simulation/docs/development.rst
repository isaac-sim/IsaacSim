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

.. _isaacsim-simulation-development:

===============================
isaacsim.simulation development
===============================

This page describes how the local scheduler works and how to test and diagnose it. For task-first
usage, start with the :doc:`overview <index>`.

.. _isaacsim-simulation-architecture:

Architecture
============

.. _isaacsim-simulation-boundaries:

Execution and data boundaries
-----------------------------

The owner hides cadence, ordering, publication, and confirmed progress. Every activation has an
input ordinal, just before its own (time, position) coordinate, and an output ordinal at it. Reads
observe the stage as of the input: every output published at earlier coordinates, but not the
activation's own writes. The host copies and publishes writes at the output ordinal after the
activation completes. Because the stage keeps only the latest value of each attribute, an
activation starts only after the host publishes every output that it could observe. Every earlier
reader must also finish first.

In practice, activations run in timestamp and position order. Workers run asynchronously to
external control calls. The host does not pace virtual time to the wall clock.

Views keep their closed execution state so failures remain observable after the owner closes. They
do not keep the ``Simulation`` owner alive or prolong execution. The user-level rules for writes,
stage access, and timeouts are in :ref:`Data and stage rules <isaacsim-simulation-data-rules>`.

.. _isaacsim-simulation-protocol-mapping:

Participant roles and the protocol mapping
------------------------------------------

The local scheduler orders participant activations, reads their input from an internal world store,
and publishes their writes in ordinal order. It reserves the last position of the role count for
the control participant. The initial role count, ``N = max(position) + 2`` over the participants
attached at the first start, is the protocol mapping that ``getTimeMapping()`` reports for the whole
run. A participant attached later at a higher position grows only the internal storage mapping,
whose control participant then moves to its new last position.

.. _isaacsim-simulation-epochs:

Suspension timelines and epochs
-------------------------------

Each participant reports times on its own timeline, which equals simulation time until it is first
resumed. If simulation time passed the participant's next activation during suspension, the
timeline moves forward when the participant resumes. The activation runs at the next coordinate
that is not yet complete. It has the time and elapsed time that it would have had, and its epoch
increases.

Trigger producers of reactive participants can be suspended. When a producer's timeline moves, the
epoch of each reactive participant that it triggers, directly or through other reactive
participants, increases. The increase lands on the first activation that the producer's output
triggers, directly or through other reactive participants, after the move. The reactive participant
can use the increase to restart state that it builds from one activation to the next. A participant
with another producer that kept running sees the increase at that same activation, not before. If
the producer or a reactive participant in between publishes nothing, the increase waits for its
next publication.

Native participants see the epoch in ``ParticipantActivation.epoch`` or ``NativeActivation.epoch``,
and views in ``SimulationView::getEpoch()`` (Python ``epoch``). If suspension occurs before the
first activation, the epoch can be nonzero at that activation. It can increase by more than one
between activations.

The first activation after resumption reads every input that producers published during
suspension. A native participant's input ordinal range includes the complete suspension. Other
participants can change the state of a participant during suspension. For example, they can move
the bodies of a physics engine. Such a participant uses an epoch change to reload that state. It
does not assume continuity.

The owner's ``getCurrentTime()`` and a context's reads and writes use simulation time. View times,
view reads at an explicit time, and activation times use the participant's timeline.

.. _isaacsim-simulation-slot-placement:

Placement of dynamically attached participants
----------------------------------------------

The scheduler grows its ordering map automatically when a new position needs more space; no
capacity setup is required. Existing stored coordinates keep their meaning across growth. If the
new ordering cannot represent an already accepted future time, attachment fails without changing
the run. Positions share a finite 64-bit ordering range with simulation time, so very large
position values reduce the maximum future time the simulation can schedule.

A new participant starts its own timeline at zero. The scheduler places its work at the first free
slot after existing simulation progress, which need not fall on the existing participants' cadence.
A host-driven participant initializes in that slot, so its local time zero maps one nanosecond
later. An application view has no initialization, and its time zero takes the slot itself. A
position that grows the ordering map is placed after any initialization already reserved for
another new participant, so attachment order can shift it by a step. Existing participants keep
their timelines and ordering. The initially attached participants must finish startup before
another participant can join.

Removal waits for admitted work and its output to finish, then releases that participant's
scheduling obligations. Retired identities and endpoint records remain allocated until the
simulation closes.

.. _isaacsim-simulation-development-tests:

Tests
=====

The C++ tests of the scheduler internals and of ``Simulation`` run in the
``tests-isaacsim-simulation`` target. The Python tests and the binding surface check run through the
module's Python test target. Each program in ``docs/snippets`` runs in the
``tests-snippets-isaacsim_simulation`` CTest. The examples in
``source/examples/libraries/isaacsim_simulation`` have their own example tests. The repository's
``TESTING.md`` describes how to build and run these targets.

.. _isaacsim-simulation-diagnostics:

Diagnostics
===========

A failed run keeps its failure. ``inspect_timing()`` reports it with the state, confirmed time,
active target, and next open input time in one observation, and the exception that a control call
raises carries the same status. ``StatusError.details`` names the failed participant, and for an
exception raised in a Python participant it includes the original traceback. Startup and activation
timeouts name the participant that did not respond. The default timeouts are
``g_kDefaultStartupTimeout`` (60 seconds) and ``g_kDefaultActivationTimeout`` (15 seconds). Pass
others to ``makeSimulation()`` or to Python ``make_simulation()`` as ``startup_timeout_ns`` and
``activation_timeout_ns``.
