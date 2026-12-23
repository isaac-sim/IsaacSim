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

.. _isaacsim-context-remote-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Link ``isaacsim::context-remote`` and use the ``isaacsim::context::remote`` namespace.
The SDK provides a header for each class under ``isaacsim/context/remote/``.
For example, ``RemoteContext.hpp`` declares ``RemoteContext``. The same naming convention
applies to ``RemoteSimulationData``, ``RemoteSimulationControl``, and
``RemoteExecutionEndpoint``. The headers expose no Protobuf or gRPC types.

:ref:`isaacsim-protocol-ovsim` supplies the protocol identity, generated messages, value
codec, and ``IWorldStateConnection`` interface. A transport creates the connection.
For example, you can use ``isaacsim::transport::grpc::GrpcConnection`` from
:ref:`isaacsim-transport-grpc`. The remote library does not link to this transport.

Call ``makeRemoteContext(config)`` to create a context in the authoring phase.
The data client, simulation control client, and participant endpoints all share
``RemoteContextConfig::connection``.

* ``StatusCode::eInvalidArgument`` indicates a null connection, an empty simulation
  identifier, a nonpositive deadline or poll interval, or an access token of the wrong
  length. Supply a 32-byte token or leave it empty.
* ``StatusCode::eNotSupported`` indicates that the connection lacks a required capability.

To borrow a stage you already opened, use ``makeRemoteContext(config, stageId, backend)``.
It returns ``StatusCode::eNotFound`` if the backend has no open stage with that identifier.

Run a physics engine in its own process
---------------------------------------

The host attaches the engine as an application participant with an initialization activation, so
the engine's initial state is published before time zero, and serves it:

.. code-block:: cpp

    host->attachParticipant("physics", false, 1, {}, true).getValue();
    // SimulationServerConfig::bindParticipant binds it,
    // e.g. with makeEndpointBinder(host, RationalRate{ 60, 1 }).getValue().

The engine's process authors the same scene and runs the engine in the joined simulation:

.. code-block:: cpp

    #include <isaacsim/context/remote/RemoteContext.hpp>
    #include <isaacsim/transport/grpc/GrpcConnection.hpp>

    using namespace isaacsim::context::remote;

    RemoteContextConfig config;
    config.connection = isaacsim::transport::grpc::GrpcConnection::create({ "127.0.0.1:50051" }).getValue();
    config.simulationId = "sim";
    auto context = makeRemoteContext(config).getValue();
    context->create().getValue();
    context->definePrim(std::vector<std::string>{ "/World/Cube" }, "Cube").getValue();
    context->finalize().getValue();
    auto simulation = context->getSimulation();
    simulation->create().getValue();
    simulation->attachParticipant("physics", physics, 1).getValue(); // checked against the host's binding
    auto ended = simulation->wait();                                 // until the host's run ends
    context->close().getValue();                                     // closes the simulation, then the stage

Each call that can fail returns ``isaacsim::common::interfaces::Result``; the example calls
``getValue()``, which throws ``StatusError`` for a failure. ``RemoteContext.hpp`` lists the details.

Keep host attributes in sync
----------------------------

A native participant declares the attributes it reads with ``getNativeInputs()``, and may declare
every attribute it writes with ``getNativeOutputs()`` so that only those are read back and sent;
the context can add more inputs:

.. code-block:: cpp

    RemoteContextConfig syncedConfig;
    syncedConfig.connection = config.connection; // as above
    syncedConfig.simulationId = "sim";
    syncedConfig.syncedInputs = { { { "/World/Light" }, "inputs:intensity" } };

Inside each activation of the native participant, before it runs, the values at its time are read
from the host into the context's stage, one read per set of prims (any order); prims the host lacks
or that lack the attribute are skipped. Without a native participant nothing is read.

Read a simulation from another process
--------------------------------------

``RemoteSimulationData::connect`` returns an ``IData`` for a simulation that a ``SimulationServer`` of
:ref:`isaacsim-server-simulation` serves:

.. code-block:: cpp

    #include <isaacsim/context/remote/RemoteSimulationData.hpp>
    #include <isaacsim/transport/grpc/GrpcConnection.hpp>

    namespace remote = isaacsim::context::remote;

    // A server on 127.0.0.1:50051 serves "falling-cube"; token is its 32-byte access token, or empty.
    auto connection = isaacsim::transport::grpc::GrpcConnection::create({ "127.0.0.1:50051" }).getValue();
    auto data = remote::RemoteSimulationData::connect({ connection, "falling-cube", token });
    auto positions = data.getValue()->read({ "/World/Cube" }, "xformOp:translate");

Connect to an Isaac Sim ``SimulationServer`` of the same release. Earlier releases and other World
State services, including the reference services of omniverse-simulation, are unsupported.

Reads return the latest values at the requested time or, if you omit the time, at the simulation's
current time. A time beyond the simulation's confirmed progress fails with
``StatusCode::eOutOfRange``, as it does locally.

Specify an explicit path list for writes. If you omit the time, the client sends the write without
a time, as on the outside-in route. The server applies it through the host's context.

Before the first start, an untimed write normally updates the host's stage immediately. If only
some selected prims have the attribute, the host rejects the entire write. It also rejects engine
data unless every selected prim has it.

If none of the prims has the attribute, a write of any value kind becomes input at time zero,
except for engine data and names the stage converts, such as mass fields. You can read this input
only after the first step. A second write before then fails with ``WRITE_CONFLICT``.

After the first start, if physics runs in the host's process, it applies engine data commands
before its next step. This also applies while paused. Failures keep the ``StatusCode`` from the
simulation.

On the wire, time follows the progression protocol: requests without a ``participant_id`` metadata
key address it by the ordinals of the run's time-to-ordinal mapping, ``Z + N * t + p``, which the
simulation publishes on ``/__sp`` as ``__sp:timeZeroOrdinal`` and ``__sp:roleCount`` from its first
start. ``RemoteSimulationData`` reads that mapping once and converts, so its callers keep using
nanoseconds. A read at time ``t`` ends at the end of that time step, and a write takes position zero
of it. Before the first start only reads of the latest state and writes without a time are
served.

``readWithTimestamps`` asks for the ``LATEST_TIMESTAMPED`` history, which no other wire form of the
protocol replaces. ``SimulationServer`` serves it.

Read tables from the host's context
-----------------------------------

``readAttributes`` asks for the table that the host's context reads, its selection included, in one
call, which carries the ``isaacsim-host-context`` key with or without the opt-in. A client with
``RemoteSimulationClientConfig::hostContext`` opts in to the host's context: each of its requests
carries the key:

.. code-block:: cpp

    remote::RemoteSimulationClientConfig clientConfig{ connection, "falling-cube", token };
    clientConfig.hostContext = true;
    auto tables = remote::RemoteSimulationData::connect(clientConfig).getValue();
    const isaacsim::common::interfaces::Query cube("/World/Cube");
    auto table = tables->readAttributes(cube, { "physics:mass" });

When you start a ``SimulationServer`` with ``start(simulation, context, config)``, the server
reads the table through the host's context and acknowledges the table format in the reply.

During a run, the reply reports the time of the published state that supplied the table. If
physics runs in the host's process and the table comes from the engine, the reply reports the
engine's data time. While the simulation is idle, the host reads live values. The latest completed
time in the reply is then a lower bound.

For clients that opt in, columns include the type names the host's context declares, including
structural types. The protocol normally names only semantic types. Rows that use the World State
layout for a one-component type are an exception. A column without a declared type has no type
name.

OVStage stores USD ``string`` and ``string[]`` values as dictionary IDs with the layout of unnamed
``uint64`` values. You receive those numbers with or without the opt-in, just as with ``read``.
String attributes that Isaac schemas declare arrive as text named ``string`` or ``string_array``.

Failures preserve the context's code and the following details.

- ``simulation_running``: ``StatusCode::ePreconditionFailed``, a refusal while the simulation runs;
- ``unpublished``: ``StatusCode::eNotSupported``, data the simulation does not publish;
- ``run_retired``: as received, the run the read expected no longer serves the stage, or the
  host's context left it;
- ``scalar_fallback``, ``incompatible_rows`` and ``runFailed``: as received, with the context's code.

The server omits other details such as the path of a missing value. If a service returns success
without the acknowledgment from this release's ``SimulationServer``, the read fails with
``eNotSupported``.

An empty prim list returns only the time of the host's latest completed step, or zero before the
first step. If you specify a time, it returns that time once the host reaches it.

A stage-free ``RemoteContext`` and a context in the simulation phase use the host's declared type
to lay out table rows. Both ``read`` and ``readWithTimestamps`` send the key. On a plain reply,
the server names types that retain a unit component axis, such as ``(prims, 1)`` for a ``double``.
The context restores that axis. Writes omit the key.

``RemoteContext::readBatch`` packs the table. If the host allows the scalar fallback, the caller
receives the refusal. For other ``eNotSupported`` errors, such as text or derived poses, the
client reads each column from the host at the batch's time.

For ``eInvalidArgument`` without details, the batch reports the missing value that a column read
identifies. Other errors fail the batch directly. Without an explicit time, columns can come from
different states. Packed columns follow the client's table row layout, which can differ from
``read``. See ``RemoteContext::readBatch``.

An Isaac Sim server also serves calls without the opt-in from the host's context. A
``read`` or ``readWithTimestamps`` of an attribute that the host's context refuses, and the server
therefore leaves out, fails as the context fails it: ``PRECONDITION_FAILED`` with
``simulation_running`` during a run, where physics does not run in the host's process,
``NOT_SUPPORTED`` with ``unpublished`` for data the simulation does not publish. Failed
reads and writes keep the status details the host reported, such as ``scalar_fallback`` on a batch
that the host's context does not take as one, whose columns can then be written one by one.
``RemoteContext`` derives nothing it reads: the host's context derives what host code gets.
``RemoteContext::write`` sends every write as given. An articulation value of rank three without a
type name, such as ``(prims, dofs, 2)`` limits, travels to a client with the opt-in as the tuple array
of its shape, ``float2[]``; a client without the opt-in gets it left out, or refused during a run,
as one the protocol cannot carry.

Control a run from another process
----------------------------------

A server that accepts control (``SimulationServerConfig::acceptControl`` of
:ref:`isaacsim-server-simulation`) serves run commands on the progression protocol's control
participant route (``participant_id`` ``__cp``), as the reference service's control participant
does; otherwise the route answers ``UNIMPLEMENTED``. ``RemoteSimulationControl`` sends the commands from another process, and the host
applies each before the write returns:

.. code-block:: cpp

    #include <isaacsim/context/remote/RemoteSimulationControl.hpp>

    // Clients of one host may share its connection.
    auto control = remote::RemoteSimulationControl::connect({ connection, "falling-cube" }).getValue();
    control->runUntil(100'000'000).getValue();
    auto state = control->readRunState();
    while (state && state.getValue().state == interfaces::SimulationState::eRunning)
    {
        state = control->readRunState(state.getValue().version, std::chrono::milliseconds(500));
    }
    control->play().getValue();
    control->pause().getValue();
    control->stop().getValue();

``play()`` runs until stopped, ``pause()`` pauses at the earliest time the run can stop at,
``runUntil()`` starts a run to a time or moves the target of the run in progress, and ``stop()``
ends the run. The host enacts each command as the reference control participant enacts it, except
that ``failed`` is refused with ``INVALID_ARGUMENT``: a state and a run-until time in one command
apply in write order, a run-until time at or before the pause time changes nothing, and so does
``INT64_MAX`` unless the last requested state was ``running``. A command or read after the run's end
answers ``FAILED_PRECONDITION`` with ``isaac-component-run-state``, and
``isaac-simulation-failure-bin`` for a failed run, which ``readRunState()`` reports as the ended
run. ``readRunState()`` reads ``__sp:runState``, ``__sp:runUntilNs`` and ``__sp:failure``; given the
version it saw last, it waits up to the given time, and the server's ``maximumWait``, for a newer
one. Commands apply in arrival order, so the last one wins. A joined simulation sends these commands
for its run calls.

Step a participant from another process
---------------------------------------

Bind each remote participant on the host with ``SimulationServerConfig::bindParticipant``.
Requests with ``participant_id`` metadata use the participant route. Times on this route are in
nanoseconds on the participant's timeline.

Call ``RemoteExecutionEndpoint::readAttributes(paths, attributes)`` to read the current
activation's inputs in one request. The ``select`` field lists all requested attributes. The reply
contains one set of values per attribute, with rows in path order. If a prim lacks an attribute,
the read fails and names the first such prim.

An empty path list, empty attribute list, empty attribute name, or ``usd-path`` fails with
``eInvalidArgument``. This error also applies if prims store different types for one attribute. If
the service returns each type separately, the ``g_kMixedTypesDetail`` detail identifies the
attribute.

On OVStage, read prims with stored values separately from prims with unauthored schema defaults of
another type. A combined read can interpret the default bytes as the stored type or report that
the prim has no value.

To keep partial results, use ``RemoteExecutionEndpoint::readAttributesPresent(paths,
attributes)``. Each attribute has one ``PresentValues`` result. It lists the prims with values and
their rows in request order, including duplicates. It also lists prims without values, including
missing prims.

The service first reads the entire selection. If an attribute is missing, the service can
retry each prim separately for selections of up to 1024 prims. For larger selections,
the simulation must be able to list prims that have the attribute. Otherwise, missing
attributes cause ``eInvalidArgument`` without the absence detail. The list reflects the latest
state. A prim that gained the attribute after the requested time can cause an absence error.

A step write ends the open activation. The host applies the entire write or none of it. It
acknowledges a retry of the last accepted attempt without applying it again and rejects stale
attempts without applying them. If you set ``initialization`` when attaching the participant, it
activates at -1. Its step write carries the output published before time zero.

In the participant's process, ``RemoteExecutionEndpoint::connect()`` with a connection to the server,
the simulation identifier and the participant's identity makes the participant's endpoint, and
``SimulationView::create(endpoint)`` a view over it. Its binding must carry ``__sp:latencyMinNs``
and ``__sp:latencyMinDivisor``, as a reference host stages both. The view steps, reads its activation's input and
writes its output as an in-process view does. Outputs travel with the step write that ends their
activation; reads at other times, reads of ``usd-path`` and prim edits are not supported.
Long polls end after ``RemoteExecutionEndpointConfig::pollInterval`` and are sent again, and calls
are resent while the server cannot be reached or is busy, up to
``RemoteExecutionEndpointConfig::deadline``, then fail with ``eUnavailable``, or ``eTimeout`` once the
deadline passes; a failure the server reports is returned at once. Staging a
column already staged in the open activation fails with ``eWriteConflict`` and stages nothing; the
conflict's ``timestamp`` detail is the participant's time. The
host checks staged outputs otherwise only with the step write: a rejected step write keeps the activation open
and discards its outputs, and a step write whose outcome is unknown is sent again unchanged by the
next step.
The C++ example is :ref:`Multiprocess orchestration
<isaacsim-libraries-example-simulation.multiprocess.cpp>`.

When a ``SimulationServer`` shuts down, waiting reads end with ``FAILED_PRECONDITION`` and the
canonical ``WorldStateTermination`` detail, and later calls are refused the same way. Clients read the detail
as ``eStopped`` and keep the evidence in the ``mutationApplication`` status detail. A recognized
detail that is not canonical, exceeds 128 bytes, rides on another status or contradicts the call
fails closed with ``eDataLoss``.

A ``RemoteExecutionEndpoint`` latches the ``terminal`` and ``unresolved`` answers of reference hosts,
names them on its later activation reads in ``isaac-component-view-terminal``, and reads
``invalid_configuration`` as ``eInvalidArgument``.
