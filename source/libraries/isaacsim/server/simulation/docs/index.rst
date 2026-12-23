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

.. _isaacsim-server-simulation:

==========================
isaacsim-server-simulation
==========================

Use ``SimulationServer`` from ``isaacsim.server.simulation`` to give other processes access
to a simulation (``isaacsim::common::interfaces::ISimulation``). The server uses the host's
stage context to handle data requests over ``WorldStateService`` from
:ref:`isaacsim-protocol-ovsim`. It can also accept run commands and support remote participants.

Use ``SimulationServerConfig`` to specify one or more listeners. Each listener implements
``IWorldStateListener`` from :ref:`isaacsim-protocol-ovsim` and serves the same run.
Participants and run commands can use any listener. For gRPC, use a ``GrpcListener`` from
:ref:`isaacsim-transport-grpc`. Read its ``port`` after the server starts to find the bound port.

Install ``isaacsim-server-simulation`` (CMake group ``isaacsim_server_simulation``) and a
transport on the host. The server distribution depends only on Common and
:ref:`isaacsim-protocol-ovsim`. Client processes use :ref:`isaacsim-context-remote` and
can run without the server package.

For C++, see :doc:`api_cpp`. The Python API reference covers ``SimulationServer`` and
``SimulationServerConfig``. Python calls raise ``isaacsim.common.exceptions.StatusError``
on failure.

Read times
==========

Each server handles one simulation. At the first start, the simulation fixes the mapping
from simulation times to sequence numbers called ordinals. These identify the initial world
and the end of each step. Create a new server for each new run on the stage.

``ReadSimulationTime`` returns -1 before the first start. After startup, it reports the
ordinal of the initial world until the context can read time zero. The server checks this
with an empty list of prims. When time zero is readable, the server reports the ordinal
for the end of that step. Each subsequent step becomes readable when the simulation
finishes publishing it (seals it). The reported value never decreases across sequential calls.

A read reports two times, called watermarks.

* The **read watermark** is the end time you requested. If you omit the end time, the server
  reads each selected attribute at its latest state. The read watermark then marks the latest
  readable step when the read began.
* The **available watermark** marks the latest readable step when the read finishes.

Serve through the host's context
================================

``SimulationServer.start(simulation, context, config)`` takes the host's context over the
simulation's stage, such as a finalized ``LocalContext`` of :ref:`isaacsim-context-local`, or
``make_local_context(stage_id, Backend.OVSTAGE)`` over a stage the host opened, and refuses one over
another stage. Plain-route reads are served from that context, as a process that holds the context
reads it: live values while nothing runs, with schema fallbacks and derived poses and masses, the
published state during a run, with engine data from the engine where physics runs in the server's
process, and World State at an end ordinal. Engine data the context refuses is left out and named in
``isaacsim-status-details``. Isaac Sim clients can also opt in to reading a
table from that context in one call. Writes go through the context too. The plain route carries no
participant identity, so a write that sets a time, on the request or on any update, is refused whole
with ``INVALID_ARGUMENT`` before anything is applied, as omniverse-simulation's outside-in route
refuses it. A write is taken as in process once the
simulation has started (engine data is a command that physics applies before its next step, also
while paused, where physics runs in the server's process, and stage attributes are queued for the
next step); before the first
start it is host code's untimed write, which authors the stage at once, so a read sees it and a
refusal comes at the call, except that an attribute that none of the selected prims has, and that
is neither engine data nor a name the stage converts, such as a mass field, becomes the run's input
at time zero, of any value kind, and one that only some of them have, or engine
data that not all of them have, is refused whole with host code's refusal of a missing attribute; a
batch is admitted column by column as its single write is: a batch of attributes that none of the
selected prims has, selected by path lists, is the run's input at time zero, and a column that only
some of them have, engine data included, refuses it with ``NOT_FOUND``. A batch that the context does not take
as one, such as a batch of engine data and stage attributes before the first start, is refused with the context's status code,
and with those of its details that the ``isaacsim-status-details`` trailer carries, such as
``scalar_fallback``, so its columns can be written one by one; nothing of it is written. The participant
and control routes serve the simulation.
:doc:`api_cpp` lists the reads and writes it serves, the replies, and what bounds their waits.
Anyone who holds the server's access token can make these reads and writes.

Accept control from another process
===================================

``SimulationServerConfig(simulation_id, [listener], accept_control=True)`` makes the server accept
run commands on the progression protocol's control participant route, so another process can play,
pause, step and stop the served simulation. Such a process joins with ``make_remote_context`` of
``isaacsim.context.remote`` and calls its simulation's ``play``, ``pause``, ``step``, ``step_to``,
``run_until`` and ``stop``. Without ``accept_control`` the server answers them ``UNIMPLEMENTED``,
which a joined simulation raises as ``NOT_SUPPORTED``. Anyone who can reach the server can then
control the run, so set an access token unless the network is trusted.

This startup check opens a loopback port and immediately shuts down the server. To control a
running simulation, connect a client before calling ``server.shutdown()``. See the
:ref:`remote simulation control example <isaacsim-context-remote-joined>`.

.. literalinclude:: snippets/accept_control.py
    :language: python
    :start-after: # [start-accept]
    :end-before: # [end-accept]

Serve participants
==================

A host attaches each remote participant as an application participant, then starts a
``SimulationServer`` whose ``SimulationServerConfig`` names the simulation and binds participants on
their first request with ``bind_participant``. The binder runs on a server thread.
``simulation.endpoint_binder(rate)`` makes one that binds each participant at the rate the host
chooses. A binder you write, which calls ``simulation.bind_endpoint()`` itself, can give
participants different rates, and returns ``None`` for a participant it does not serve. A
``StatusError`` a binder raises keeps its code. Shutting the server down, or collecting it, closes
the participants it serves. :ref:`isaacsim-context-remote-participant` shows a served participant
stepped from another process.

.. toctree::
    :maxdepth: 2

    api_cpp
