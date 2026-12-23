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

.. _isaacsim-libraries-concepts-glossary:

========
Glossary
========

The library documentation uses these terms. The library pages define the terms of each
library. The :ref:`landing page <isaacsim-libraries-key-terms>` defines Isaac Sim libraries and
Omniverse libraries.

Activation
   One run of a participant at a time and a pipeline position. During an activation, the participant
   reads its input and writes its output. Refer to :doc:`simulation-runtime`.

Client prim
   A typed wrapper, such as ``RigidBody``, ``Articulation``, or ``Xform``, that takes a context as its
   first argument and reads and writes prims through it.

Companion
   The library guides' name for a remote context with its own copy of the stage. It edits that copy
   until ``finalize()``, then reads and writes the host's data. Refer to
   :doc:`processes-and-deployment`.

Context
   An object that gives code access to the data of a stage, such as ``LocalContext`` or
   ``RemoteContext``. A participant's ``SimulationView`` is also a context. Refer to
   :doc:`scene-and-data`.

Engine data
   The data that the physics engine owns during a run, such as the velocity of a rigid body. During a
   run, where physics runs in the same process, a read gets the engine's state and a write is a
   command that physics applies before its next step. Refer to :doc:`scene-and-data`.

Finalize
   The ``LocalContext`` or ``RemoteContext`` step that ends authoring and loads the OpenUSD stage into
   OVStage.

Fixed-rate participant
   A participant that activates at time zero and then at each exact multiple of its period.

Host process
   The process that owns a simulation and attaches its participants. It can serve the simulation to
   other processes.

Joined simulation
   The ``simulation`` property of a ``RemoteContext``. In a client process, it controls the host's
   run and attaches the client's participants.

OpenUSD
   The USD runtime that the libraries use for authoring.

OVStage
   The USD runtime that a simulation runs on. ``isaacsim.usd.ovstage`` is its C++ API.

Participant
   A component that a simulation activates, such as physics, a renderer, a sensor, or a controller.
   It attaches with an identity and a pipeline position.

Physics participant
   ``PhysicsParticipant``, which steps one physics engine at a fixed rate inside a simulation.

Pipeline position
   A unique number that orders the participants that activate at the same time.

Publication
   The writes of an activation. The simulation publishes them at the time and position of the
   activation.

Rate
   The number of activations per second of a fixed-rate participant, given as a ``RationalRate``.

Reactive participant
   A participant without a rate. It activates at time zero and then each time a selected trigger
   producer publishes.

Remote participant
   A participant in a client process. It steps through an endpoint that the simulation server
   supplies, at the rate the host sets, or it attaches to the remote context's ``simulation``, which
   activates it at its own rate.

Renderer participant
   The participant of ``isaacsim.rendering.manager``, which renders with a library that implements the
   OVRTX C ABI.

Run state
   The state of a simulation: ``CREATED``, ``PAUSED``, ``RUNNING``, ``COMPLETED``, or ``FAILED``. A
   reader that cannot get the state reports ``UNSPECIFIED``.

Sensor participant
   The participant of ``isaacsim.sensors.participant``, which steps the sensors of its providers and
   publishes their samples.

Simulation
   The ``Simulation`` owner, which coordinates the activations of its participants on an OVStage
   stage. It controls the run only. Data goes through contexts and participant views.

Simulation server
   ``SimulationServer``, which serves one simulation to other processes over the World State
   protocol. Refer to :doc:`processes-and-deployment`.

Simulation time
   An integer number of nanoseconds. The simulation does not pace it to wall-clock time.

Simulation view
   ``SimulationView``, the handle through which a participant steps, reads its input, and writes its
   output.

Stage
   Prims and their attributes, in OpenUSD or in OVStage. Refer to :doc:`authoring-and-runtime`.

World State
   The values that the participants publish, on the OVStage stage. World State keeps only the latest
   value of each attribute.

World State protocol
   The part of the OV Sim protocol that a simulation server and a remote context use to read and write
   attribute values and to step and control a simulation.

.. _isaacsim-libraries-concepts-glossary-related:

Related pages
=============

* :ref:`Key terms <isaacsim-libraries-key-terms>` defines Isaac Sim libraries and Omniverse libraries.
* :ref:`Common interface concepts <isaacsim-common-interfaces-concepts>` defines the shared
  interfaces.
