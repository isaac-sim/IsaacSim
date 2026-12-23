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

.. _isaacsim-libraries-concepts-processes-and-deployment:

=======================
Multiprocess simulation
=======================

Multiprocess simulation requires a :ref:`scheduled simulation
<isaacsim-libraries-concepts-scheduled>`. The **host** process creates a ``Simulation``
and starts a ``SimulationServer`` for it. A **client** process connects through
``RemoteContext``. Direct calls to the physics manager or renderer alone do not
provide a simulation that a client can join.

The client can step its own participant through an endpoint that the server provides.
If the server accepts run commands, the client can also control the simulation.

.. _isaacsim-libraries-concepts-processes-and-deployment-shapes:

Deployment shapes
=================

.. list-table::
   :header-rows: 1
   :widths: 25 75

   * - Shape
     - Description
   * - One process
     - The process owns the simulation and runs all participants. It needs no server and no network
       transport.
   * - Several processes on one machine
     - A host process owns and serves the simulation. Other processes connect through gRPC on a
       loopback address. The examples use this shape.
   * - Several machines
     - The host serves the simulation on an address that the other machines can reach. The
       :ref:`multiprocess example <isaacsim-libraries-example-simulation.multiprocess.python>`
       describes this shape.

The gRPC listener does not encrypt the connection. Use a loopback address unless the network is
trusted, and set an access token on the server.

.. _isaacsim-libraries-concepts-processes-and-deployment-parts:

The parts
=========

.. figure:: ../images/isim_7.0_base_concepts_processes.svg
   :alt: A client process contains a RemoteContext, for data and run control, and a remote
         participant, a SimulationView that uses a host-configured endpoint. Both connect over gRPC to the
         simulation server in the host process. The run control connection needs the server to accept
         run commands. The server reads and writes data through the host's LocalContext. It relays the
         steps of the remote participant and the run commands to the Simulation.
   :align: center
   :width: 100%

   In this example, the host supplies an endpoint and sets the remote participant's rate.

* **Host process.** The host process authors the stage, owns the ``Simulation``, and attaches every
  participant, including the participants of other processes.
* **Simulation server.** ``SimulationServer`` serves one simulation over the World State protocol.
  It reads and writes data through the host's context, such as a ``LocalContext``. One server can
  have several listeners.
* **Remote context.** ``RemoteContext`` is the context of a client process. Its ``simulation``
  property controls the host's run and attaches the client's participants.
* **Remote participant.** A client process steps a participant through
  ``SimulationView.create(endpoint)``, with an endpoint that the server supplies. The host attaches
  that participant and sets its rate. A client process can also attach a participant that steps
  through a view, such as a ``PythonParticipant``, to its remote context's ``simulation``, which
  activates it at its own rate. It can also run a participant that has its own engine, such as
  physics, against its own copy of the stage.
* **Run control.** ``play()``, ``pause()``, ``step()``, ``step_to()``, ``run_until()``, and
  ``stop()`` on the remote context's ``simulation`` control the run of the host. The server must be
  started with ``accept_control=True``. Otherwise, these calls fail with ``NOT_SUPPORTED``.

.. _isaacsim-libraries-concepts-processes-and-deployment-differences:

Same code, different processes
==============================

Code that authors a stage, attaches participants, and steps their views runs the same in either
process. These differences remain:

* A remote context can have a copy of the stage, or no stage:

  * ``make_remote_context(connection, simulation_id)`` gives a remote context with its own copy of
    the stage. Author the same stage as the host, so that the paths and values agree. Until you call
    ``finalize()``, its writes edit that copy only, and the host never sees them.
  * ``make_remote_context(connection, simulation_id, stage_free=True)`` gives a remote context
    without a stage. Its calls go to the host from the start.

* After ``finalize()``, and always without a stage, a remote context reads and writes the host's
  data through the host's context, so most calls get what code in the host gets. The
  :ref:`remote context guide <isaacsim-context-remote>` lists the differences. Before the host's
  first start, a write without a time authors the host's stage at once. A write at an explicit time
  fails, as it does on the host.
* A call from a client process counts as a call from outside the simulation, also during the
  activation of its participant.
* During a run, engine data reads and writes need physics in the host process. A read then gets the
  state of the host's engine, and a write is a command that physics applies before its next step.
  Otherwise, they fail.
* A remote participant cannot edit prims or read at other times.

.. _isaacsim-libraries-concepts-processes-and-deployment-example:

Example
=======

The host process starts a server that accepts run commands:

.. literalinclude:: ../../../../../source/libraries/isaacsim/server/simulation/docs/snippets/accept_control.py
   :language: python
   :start-after: # [start-accept]
   :end-before: # [end-accept]

A different process connects to the listener address, ``address``, and controls the run:

.. literalinclude:: ../../../../../source/libraries/isaacsim/context/remote/docs/snippets/control.py
   :language: python
   :start-after: # [start-control]
   :end-before: # [end-control]
   :dedent: 4

.. _isaacsim-libraries-concepts-processes-and-deployment-related:

Related pages
=============

* :ref:`Simulation server <isaacsim-server-simulation>` documents the server.
* :ref:`Remote context <isaacsim-context-remote>` documents the remote context and how a process
  joins a served simulation.
* :ref:`The joined simulation <isaacsim-context-remote-joined>` explains how the participants of a
  client process take part in the host's run.
* :ref:`Step a remote participant <isaacsim-context-remote-participant>` shows how a process steps
  its participant.
* :ref:`Participants in other processes <isaacsim-simulation-remote-participants>` explains how the
  simulation runs these participants.
* :ref:`gRPC transport <isaacsim-transport-grpc>` documents the listener and the connection.
