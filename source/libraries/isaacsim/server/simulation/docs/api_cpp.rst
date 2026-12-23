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

.. _isaacsim-server-simulation-api-cpp:

=========
C++ guide
=========

.. isaacsim-libraries-api-guide-start

Link ``isaacsim::server-simulation``. The installed SDK declares ``SimulationServer`` and
``SimulationServerConfig``, which expose no protobuf or gRPC types. The protocol identity, the
generated messages and the ``IWorldStateListener`` interface come from
:ref:`isaacsim-protocol-ovsim`. The server does not link a transport; link
:ref:`isaacsim-transport-grpc` as well to listen over gRPC.

Serve a simulation
------------------

``SimulationServer::start`` serves an ``ISimulation`` through the listeners in its settings. A
``GrpcListener`` binds its address when the server starts it; port 0 selects a free port, which the
listener's ``getPort()`` reports:

.. code-block:: cpp

    #include <isaacsim/server/simulation/SimulationServer.hpp>
    #include <isaacsim/transport/grpc/GrpcListener.hpp>

    namespace server = isaacsim::server::simulation;
    namespace transport = isaacsim::transport::grpc;

    // In the process that owns the simulation, an std::shared_ptr<ISimulation>, and the host's
    // std::shared_ptr<LocalContext> over its stage.
    auto listener = transport::GrpcListener::create({ "127.0.0.1:50051" }).getValue();
    server::SimulationServerConfig serving;
    serving.simulationId = "falling-cube";
    serving.listeners = { listener };
    serving.accessToken = token; // 32 bytes shared with clients, or empty.
    auto started = server::SimulationServer::start(simulation, context, serving);

Each listener serves one server once. The server starts listeners in order and stops them
on shutdown. Each listener sets its own request size limit and maximum number of concurrent
requests. Python's ``SimulationServer.start(simulation, context, config)`` takes the same
arguments as the C++ call.

Before starting any listener, ``start`` checks that the context and simulation identify
the same run and stage through ``isaacsim::common::interfaces::details::IRunBoundData``.
A mismatch, a null context, or a simulation that has begun ``close()`` causes
``StatusCode::eInvalidArgument``.

If a listener fails, the server shuts down the listeners it already started.

* ``StatusCode::eInvalidArgument`` indicates an empty list, a null listener, or a duplicate.
* ``StatusCode::eNotSupported`` indicates a missing protocol capability.
* ``StatusCode::ePreconditionFailed`` indicates a listener that already started or cannot
  bind its address.

Several listeners serve one run, for example one on a loopback address for local participants and
one on a network address for a remote operator: add each to ``serving.listeners``. Every listener
feeds the same server, so a participant is bound once whichever listener its requests arrive on,
and run commands from every listener are applied as one sequence. Two servers of one simulation do
not share this: each binds participants and keeps its own run-control state, so serve every
transport from one server.

Plain-route requests read and write through the host's context over the simulation's stage, such as
a ``LocalContext`` of :ref:`isaacsim-context-local`, so values, timestamps and failures are the
context's own; the simulation serves the run's state and current time. Failures carry their
``StatusCode`` in the ``isaacsim-status-code`` trailing metadata, so an Isaac Sim client restores it
exactly. A client in another process reads the served simulation with ``RemoteSimulationData`` of
:ref:`isaacsim.context.remote <isaacsim-context-remote>`.

Requests without ``participant_id`` metadata use the progression protocol's ordinals to
address time. The mapping is ``Z + N * t + p``. At the first start, the simulation publishes
``Z`` and ``N`` on ``/__sp`` as ``__sp:timeZeroOrdinal`` and ``__sp:roleCount``.
The mapping stays fixed throughout the run. The server reads it through the context,
caches it, and checks before each use that the run still provides it.

A participant that joins later can have a position at or above ``__sp:roleCount``.
It still reports its own position. In this case, translate the coordinates through
simulation time as ``RemoteSimulationData`` does. The published mapping alone cannot
give you the correct ordinal.

A read at an ordinal ends at the end of that time step. Before the first start, only
the latest state is available. Omit the time from plain-route writes. If you specify a
time, the server returns ``INVALID_ARGUMENT``.

For ``LATEST_TIMESTAMPED`` history, ``SimulationServer`` reports a publication ordinal
for each row. Each prim's value can have a different publication time, so a single
attribute can span several result sets, one per time.

The OV Sim Data API specification, section 2.8, requires the latest write time of each
value. In two cases the server can report a later step as an upper bound instead.

* A native participant may have written the value before the start of the stage's retained
  change history.
* Even within that history, the value can precede an output that a stage change query
  may miss, such as a native participant's initialization output or a USD animation sample.

A reported time can also predate the oldest readable state. A read ending at that time
fails if another prim's value for the attribute has since changed.

Opted-in table reads
--------------------

To read a table through the host context, send a plain-route ``ReadWorldState`` request
with both ``isaacsim-host-context: 1`` and ``isaacsim-read-rows: 1``. The server calls
``IData::readAttributes()`` once. That call resolves the selection, either a path list
or a predicate.

``RemoteSimulationData`` opts in for table reads. For other calls, use
``RemoteSimulationClientConfig::hostContext``. ``RemoteContext`` opts in for reads and
tables and uses the standard protocol for writes.

If a key is missing, repeated, or has another value, the rules in the following sections
apply. One exception is a plain read with exactly one ``isaacsim-host-context: 1`` and
no rows request. This form has no acknowledgment, but supports two Isaac Sim extensions
to the protocol's convention of naming only semantic types.

* The server includes a type name so the client can restore a unit component axis that
  the protocol omits from ``(prims, 1)`` or ``(prims, elements, 1)``.
* The server encodes untyped rank-three numbers as a tuple array that matches their shape.

Every reply to an opted-in rows request carries ``isaacsim-host-context: rows`` after
the access token check. If the server requires a token and the request omits it, the
server returns ``UNAUTHENTICATED`` without acknowledgment. Anyone with the token can
make opted-in requests. No additional access check applies.

.. list-table:: Opted-in rows read
   :header-rows: 1

   * - Request
     - Reply
   * - No end
     - The context's latest table. During a run it is one published state. While nothing runs it is
       read live and not atomically, so a write while it is read can show in one column and not
       another, though the table may reflect one state for all columns.
   * - An end ordinal
     - The table at the end of that time step, once the simulation can read it, waited for as other
       reads wait.
   * - An end at the initial world
     - As without an end until the simulation can read time zero, then ``OUT_OF_RANGE``.
   * - ``LATEST_TIMESTAMPED`` or ``FULL`` history, a start ordinal, a name with ``*`` in ``select``
     - ``INVALID_ARGUMENT``.
   * - An attribute, or a prim of a path list, named twice
     - ``INVALID_ARGUMENT`` from the context, whose ``readAttributes()`` takes each once; other reads
       drop the repeats.
   * - A simulation whose ``close()`` has begun, also when a native participant then fails to
       close, or that another simulation replaced over the stage; a context that left the run's
       stage, as when closed and finalized again over another stage
     - ``FAILED_PRECONDITION`` with the ``WorldStateTermination`` detail and ``run_retired`` in
       ``isaacsim-status-details``; nothing is applied.

The first result set lists ``usd-path`` for all prims in table order. For each selected
attribute, the server then sends a result set for each value encoding. Each set includes
``usd-path`` and the rows for prims that have a value.

For a column without a type name, the server encodes each row using the structural type
that matches its shape. This preserves the shape except for a trailing unit axis. If no
structural type can represent a row of rank two or higher, such as a row of ``int64``
tuples, the read fails with ``INVALID_ARGUMENT``.

A result set includes the column's declared structural or semantic type unless the row
uses the World State layout for a one-component type. The client can then restore the
context's layout. The server omits type names used only to encode rows of an unnamed column.

``isaacsim-table-time`` reports the time from the context.

* During a run, it reports the time of the published state.
* For a table of engine data read directly from the engine, it reports the engine's data time.
* While nothing runs, the latest completed time gives a lower bound on the data time.

The usual read watermarks apply. On failure, ``isaacsim-status-details`` lists the details
from ``protocol::ovsim::statusDetailNames()`` that apply, such as ``simulation_running``.
Replies to requests that do not opt in omit both the acknowledgment and the table time.
A plain-route read carries at most one ``isaacsim-status-details``.

The context can wait for a start blocked by a lease, a publication, or a ``close()``
in progress. In the following cases, the wait ends without applying changes.

* The call reaches its deadline (``DEADLINE_EXCEEDED``).
* The caller cancels the call (``CANCELLED``).
* The server shuts down (``FAILED_PRECONDITION`` with the ``WorldStateTermination`` detail).

These limits do not cover stage locks, queries of simulation state or time, or waits
for another physics data call in the process. A physics data call can block until the
other call finishes.

A host engine callback must not ask the same server to start a run while a call holds
the run's lease. Both calls would wait until their deadlines. The run would start once
the call released the lease.

Plain-route reads from the host's context
-----------------------------------------

The server serves every other plain-route ``ReadWorldState`` from the context, keyless or not,
through the context's ``read`` and ``readWithTimestamps``. The time-to-ordinal mapping goes through
the context too. The latest time the simulation can read is its current time once that is past
zero; at zero, time zero once the context's read of no prims at time zero succeeds, which the server
probes; before that, the initial world. The waits for an end, the initial-world checks and the
watermarks use that time. The context must serve every time up to the simulation's current time.

.. list-table::
   :header-rows: 1

   * - Request
     - Reply
   * - Without an end, before the first start, while paused, once the run stopped or failed
     - Live stage and engine values, including schema fallbacks and derived poses and masses.
   * - Without an end, during a run
     - The state the run published; engine data from the engine's state after its last step where
       physics runs in the server's process, under the call's lease, so no physics step overlaps the
       read; engine data is left out (``simulation_running``) elsewhere, or where physics does not
       find it for the selection.
   * - At an end ordinal, ``LATEST_TIMESTAMPED`` or from a start ordinal
     - World State at that step, never the engine's state, also at the initial world's ordinal, which
       is read without a time until time zero is readable; engine data is left out
       (``unpublished``), even an authored engine field such as ``physics:velocity`` on a host
       without a physics engine, as the context refuses
       it in process. No
       result set reports a time later than the end, or than the latest step readable once the
       attribute was read, and the start filters by the time a set reports: the context stamps a
       value it did not take from a publication, such as a schema fallback, with time zero, while a
       step published during the read keeps its own time.
   * - During a run, a filter that tests for an attribute the stage generates, such as
       ``has("rigid-body:transforms")`` or ``has("xform:world:position")``
     - ``UNIMPLEMENTED``: the published state cannot select by it; select such prims by path.
   * - A path list that names ``/__sp`` or a prim below it
     - One sealed state of World State: at the end, or without one at the latest step the simulation
       can read. ``__sp:timeZeroOrdinal`` and ``__sp:roleCount`` come from the progression; other
       progression values are absent. Schema fallbacks are served, ``rigid-body:transforms`` is
       derived and engine data is left out (``unpublished``), as at any end, or
       (``simulation_running``) where it reads the initial world without a time during a run.
       Without an end, ``OUT_OF_RANGE`` before the first start; while the simulation can read no
       time and has not progressed past time zero, the initial world, the latest state, read again,
       whole, at the latest readable step if the simulation sealed time zero during the read. In a
       run with several participants at time zero, such a read of the initial world before time zero
       is sealed can combine values that different participants published at time zero, as the
       context names no publication it read. Without an end the step is the latest the simulation
       can read when the read starts: a read out of range there reads again, once, at the latest
       step readable then, and stays ``OUT_OF_RANGE`` without a newer one.
   * - Any read the context serves, once the simulation's ``close()`` has begun, it was replaced, or
       the context left the run's stage
     - ``FAILED_PRECONDITION`` with the ``WorldStateTermination`` detail and ``run_retired`` in
       ``isaacsim-status-details``, also when the refused call was one the read could do without.

**Missing or refused rows**

If the context reports ``simulation_running`` or ``unpublished`` for an attribute, the
server omits that attribute for the affected prims in every run state. It keeps rows
that have values. One exception applies when every prim returns a value from the
running engine in separate reads. Those values can come from different engine states,
so the server keeps the original refusal of the whole selection.

A path-list read can fail if a prim is missing, lacks an attribute, or the context
refuses the read. The server retries for existing prims that a HAS query lists, including
schema fallbacks. If that fails, the server splits the list in half and retries each
part. It also splits lists when prims store different types. Rows keep their original order.

* HAS queries miss the pseudo-root, ``/__sp`` prims, structural ``usd-`` names, and
  progression ``__sp:`` names. The server reads these by splitting the list.
* After a refusal, the server checks the types of unlisted prims in one read. It reads
  unlisted prims without a type and omits the rest.
* After an absence, it omits all unlisted prims. For example, if one prim lacks the
  attribute, the reply can omit a schema fallback for a prim defined after stage population.
* If the context refuses the HAS query, for example because the requested end time is
  unavailable, the server splits the list instead.
* If the context refuses the attribute by name even with no prims, the server omits the
  attribute without splitting the list.

**Retry limits**

For k failing prims among n, splitting takes at most 2k⌈log2 n⌉ attempts to read a part.
Each attempt calls the context once, or twice if the server retries rows of different
shapes as a table.

For ``unpublished``, the server can split a list of up to 1024 prims down to individual
prims. For longer lists it budgets for eight failing prims. After 16⌈log2 n⌉ attempts,
the server omits unread parts as refused. This limits engine data reads to O(log n)
even if the HAS query fails. If rows are missing, request fewer prims at a time.

**Value types**

The server usually omits values the protocol cannot represent. Examples include multiple
arrays from a multi-buffer engine getter, numbers of rank four or higher, and rank-three
numbers without a declared type. If the context read an unsupported value from the running
engine, the server returns ``UNIMPLEMENTED`` instead.

With ``isaacsim-host-context: 1``, the server can encode untyped rank-three numbers when
a structural tuple type matches the element type and last dimension. For example,
articulation limits with shape ``(prims, dofs, 2)`` travel as ``float2[]``.

Path dictionary IDs for a ``string[]`` travel as unnamed ``uint64`` rows. For string
attributes declared by Isaac Sim schemas, all read forms return text (``packed_string``
or ``packed_string_array``). Even a user-authored ``uint64`` under such a name travels
in a ``packed_string`` result set. This is an Isaac Sim exception to the protocol's
type rules for a prim and attribute pair.

Live and published values identify the type stored on each prim. If types differ, the
server splits the reads and returns one result set per type. This includes text and
numbers under a single declared name, or a schema fallback and a stored value of another
type. If only some prims have a value, the reply includes those prims and any schema fallbacks.

**Waits and status details**

If the run ends while a read waits for its end time, the read fails with
``FAILED_PRECONDITION``. It includes ``run_retired`` only if the context refused a call or
the run retired. The wait checks for retirement as it polls.

A reply contains at most one ``isaacsim-status-details``. On success it lists the reasons
for omitted attributes. On failure it lists only the details of that failure.

``max_wait_ms`` limits only the wait for an end time. Even an immediate read can wait
for a pending start or publication. Context calls, including the time-zero check, can
wait until the call deadline, or indefinitely without a deadline. If the time-zero check
times out or the caller cancels it, the read fails with ``DEADLINE_EXCEEDED`` or
``CANCELLED``. A deadline or cancellation cannot interrupt a wait for another physics
data call in the same process.

``ReadSimulationTime`` checks time zero the same way. Once ``close()`` begins, another
simulation replaces the run, or the context leaves the stage, the request fails with
``FAILED_PRECONDITION``, ``WorldStateTermination``, and ``run_retired``. This applies
regardless of how the run ended or whether earlier requests succeeded.
A joined simulation's ``current_time`` returns 0 when it cannot read the host's time.

While paused, an untimed engine read can see a concurrent write, just as in the host
process. Each physics data call has exclusive engine access, but a write can occur
between calls in a single read.

Plain-route writes through the host's context
---------------------------------------------

The server validates a plain-route ``WriteWorldState``, then writes it through the context: one
column with the context's ``write``, several with its ``writeBatch``.

.. list-table::
   :header-rows: 1

   * - Write
     - Served
   * - Without a time, before the first start
     - The context, as host code's untimed write: it authors the stage at once, so a read sees it
       and the first start initializes from it, and its refusal is the reply. An attribute that none
       of the selected prims has, and that is neither engine data nor a name the stage converts, such
       as a mass field, is the run's input at time zero, of any value kind and whatever type
       the request names; one that only some of them have, or engine data that not all of them have,
       is refused whole with host code's refusal of a missing attribute. A batch gets host code's
       batch outcome: physics takes one it serves whole, and the context refuses any other as one
       (``scalar_fallback``), so its columns can be written one by one, except that each column is
       admitted as its single write is: a batch of attributes that none of the selected prims has,
       selected by path lists, is the run's input at time zero, and a column that only some of them
       have, engine data included, refuses it with ``NOT_FOUND``.
   * - Without a time, while paused
     - The context: engine data is a command that physics applies before its next step; stage
       attributes are queued for the next step.
   * - Without a time, during a run
     - The context: stage attributes are queued for the next step; engine data and packed poses
       are commands that physics applies before its next step where physics runs in the server's
       process; elsewhere engine data is refused
       (``FAILED_PRECONDITION``, ``simulation_running``), as is a batch of stage attributes and
       engine data, and a packed pose written alone, as one physics does not simulate, is planned
       into the stage's transforms as the run's input: a whole pose at its earliest open position,
       a position or orientation alone at the next position, refused once sealed as a write at
       that position is. Each such pose is planned over the published state on its own, so a child's
       pose written after its parent's, before the run took the parent's, is placed under the
       parent's published transform. A batch with such poses is one input instead of refused: each
       pose is planned as when written alone, at the earliest open position, or at the next position
       when a pose holds a position or orientation alone, which refuses the whole batch once sealed;
       a batch that also moves a posed prim or its ancestor is refused (``INVALID_ARGUMENT``).
   * - Without a time, once the run stopped or failed
     - The context: engine data applies; stage attributes are refused.
   * - Several columns without a time
     - The context's batch: stage attributes are one input; a batch it cannot take as one
       (``scalar_fallback``), such as one with ragged columns, is refused, which permits writing the
       columns one by one.
   * - At a timestamp, on the request or on any update, including one without values
     - ``INVALID_ARGUMENT``, before anything else is checked or applied: the plain route carries no
       participant identity, so it sets no time, as omniverse-simulation's outside-in route refuses
       it.
   * - Naming ``/__sp``, a prim below it or a ``__sp:`` attribute
     - ``INVALID_ARGUMENT``, after the refusal of a time and the request's validation.
   * - A key that names no single prim, such as a pattern
     - ``INVALID_ARGUMENT`` ("Invalid absolute prim path"), before the context takes it. A read
       through the context refuses such a key alike.
   * - Any write the server dispatches, once the simulation's ``close()`` has begun, it was
       replaced, or the context left the run's stage; or once the server shuts down while it waits
     - ``FAILED_PRECONDITION`` with the ``WorldStateTermination`` detail ``DEFINITELY_NOT_APPLIED``,
       and ``run_retired`` in ``isaacsim-status-details`` when the run retired.

Every write queues into the run's one input queue and write ledger, so a column written twice for
one input position is refused with ``ABORTED``. Engine data that the context files for physics is
not ordered against input already queued for the next step, such as a partial pose edit, which can
still override it there. A filed engine write that fails when physics applies it fails that write
only and is counted and logged by the host, not returned to the client; a batch may then have been
applied in part. A refusal carries its details, such as ``simulation_running`` or
``scalar_fallback``, in one ``isaacsim-status-details`` trailer.

Plain-route requests carry no activation. Even during a participant's activation, the
server handles these requests as outside calls, as shown in the two tables above. This
applies to ``RemoteContext``, ``RemoteSimulationData``, and the joined simulation in
the participant's process. Use the participant route to read an activation's input
and submit its output.

* During a run, untimed reads return the latest published state, including the activation's
  input. A read at a time or ordinal uses World State. It fails at the activation's time
  until the activation ends, or at an earlier step if a value has since changed.
* HAS and applied-schema predicates always use current membership. They can include prims
  that gained an attribute or schema later and miss prims that lost it, disappeared, or
  changed type. List the paths to select the exact prims for an earlier time.
* Untimed engine reads return engine state if physics runs in the server process.
  Otherwise, the server omits or refuses engine data with ``simulation_running`` for an
  untimed read or ``unpublished`` for a timed read.
* The server queues stage writes as run input. If physics runs in the server process,
  it applies engine writes as commands before its next step.

If the context rejects a batch, the server reads each column separately to identify
stage attributes. While paused, these are columns that physics does not handle.
During a run, they are columns available in published state or absent from the prims,
except packed world poses.

The server samples run state before and after these reads. If the simulation pauses
and resumes between samples, the server can mistake paused engine data for a stage column.

Canceling a write returns ``CANCELLED`` and ends the context's waits, except a wait for
another physics data call. A paused engine write can still take effect after cancellation.

Accept control
--------------

Set ``SimulationServerConfig::acceptControl`` to accept run commands on the progression
protocol's control participant route (``participant_id`` set to ``__cp``). The simulation
must implement ``ISimulationControl`` or ``start`` fails with ``StatusCode::eInvalidArgument``.
With control disabled, the route returns ``UNIMPLEMENTED``.

Anyone who can reach the server can control the run when control is enabled. Set an access
token unless you trust the network.

``RemoteSimulationControl`` and a joined simulation from
:ref:`isaacsim.context.remote <isaacsim-context-remote>` send these commands. The server
applies commands in arrival order before each write returns. The last command wins.

* The server rejects ``failed`` with ``INVALID_ARGUMENT``.
* If a command specifies a state and a run-until time, the server applies them in write order.
* A run-until time at or before the pause time has no effect. ``INT64_MAX`` also has no
  effect unless the last requested state was ``running``.
* During a pause request, the state remains ``running`` with the run-until time set to the
  pause time. It changes to ``paused`` when all activations close.

A read that waits for a change to ``__sp:runState``, ``__sp:runUntilNs``, or ``__sp:failure``
waits up to ``maximumWait`` for a newer version. After the run ends, commands and reads
return ``FAILED_PRECONDITION`` with ``isaac-component-run-state``. If the run failed,
the reply also includes ``isaac-simulation-failure-bin``.

Serve participants
------------------

Attach each remote participant as an application participant. Set
``SimulationServerConfig::bindParticipant`` to bind it on first use. Use the binder
returned by ``isaacsim::simulation::makeEndpointBinder(simulation, rate)`` or one that
calls ``Simulation::bindEndpoint``. A participant binds to one server per run.

Requests with ``participant_id`` metadata use the participant route. Times on this
route are in nanoseconds on the participant's timeline.

**Read inputs**

A read can open the endpoint, wait for its next activation, or read the open activation's
inputs. Opening waits for the run to start. The binding includes ``__sp:latencyMinNs``
and ``__sp:latencyMinDivisor`` (always 1). If you configure an output rate, it also
includes ``__sp:outputRateNumerator`` and ``__sp:outputRateDenominator``. The server
does not provide the trailing-output attribute.

If the activation reply sets the ``isaac-component-skip-output`` trailer to ``1``,
the participant can read inputs but must complete the step with an empty payload.

The participant route checks up to 1024 prims individually. Above that limit, it can
identify missing attributes only if the simulation can list the prims that have them.
The list reflects the latest state even if you requested an earlier time.

**Complete an activation**

A participant can report a failure or send a step write to end its activation. Use the
open activation's time. For a stale write, the server returns ``FAILED_PRECONDITION``
and applies nothing.

If you set ``initialization`` when attaching a participant, the binding includes
``__sp:initOrdinal``. The first wait returns an initialization activation at -1.
Its step write carries the output published before time zero. Other application
participants have no initialization activation and send no output in their first step write.

A step write can include ``__sp:latencyMinNs`` and an optional ``__sp:latencyMinDivisor``
of at least 1. If the latency is not a whole number of nanoseconds, the server returns
``UNIMPLEMENTED``.

**Retry a step write**

The server applies a step write in full or rejects it. You can correct and resend
a rejected write. If you resend the last accepted write, the server replies without
applying it again.

If applying the write throws an exception or returns ``eAmbiguousWrite``, the host cannot
determine the outcome. To avoid applying the write twice, the host fails the participant.
It returns ``isaac-component-write-outcome: unresolved`` for this write and all later
step writes from that participant.

An activation read of a terminal view names the view's terminal answer in
``isaac-component-view-terminal``. The server never parks such a read: it answers the run's end, or
the terminal answer again. A write without operations carrying
``isaac-component-advance-output-time-ns`` advances the participant's output time: it is a no-op at
or below the open activation's time, and ``UNIMPLEMENTED`` above it, since participants have no
output latency. A binding the host refuses as invalid answers ``FAILED_PRECONDITION`` with
``isaac-component-endpoint-error: invalid_configuration``. The host fails the run when its store
fails, so a step write answers the run's end rather than
``isaac-component-write-outcome: terminal``. ``RemoteExecutionEndpoint`` of
``isaacsim.context.remote`` steps a served participant from another process. The C++ example is
:ref:`Multiprocess orchestration <isaacsim-libraries-example-simulation.multiprocess.cpp>`.

Shut down
---------

``shutdown()``, or destroying the server, stops accepting requests, shuts the listeners down, waits
for running requests and retires the simulation it serves, then releases the context, if it has one:
destroying the context can close the stage, so the simulation goes first. A read that waits for progress then ends with
``FAILED_PRECONDITION`` and the canonical ``WorldStateTermination`` detail, with the evidence
``NOT_APPLICABLE``, and a call that arrives after the simulation was released is refused the same
way with ``DEFINITELY_NOT_APPLIED``. The participant route instead answers ``UNAVAILABLE`` when the
server shuts down before the run ended, and the run's end after it. Shutting down closes the bound
endpoints and releases them and the binder. Later calls of ``shutdown()`` have no effect.

Protocol capabilities
---------------------

``SimulationServer`` answers the World State protocol as the table lists:

.. list-table::
   :header-rows: 1

   * - Capability
     - Behavior
   * - Reads of the latest state and at a time
     - Served; a time is an ordinal of the run's ``/__sp`` mapping.
   * - ``LATEST_TIMESTAMPED`` history
     - Served, with the publication ordinal of each row; older than the retained history, or than
       an output change reads may miss, a bound (see above).
   * - Full change history
     - Not served (``UNIMPLEMENTED``).
   * - Continuations (iterators)
     - Never returned; a request that continues one is ``INVALID_ARGUMENT``.
   * - ``*`` in ``select``
     - Not served; ``*`` in a predicate or a write attribute is ``INVALID_ARGUMENT``.
   * - Filter predicates
     - ``HAS``, ``IN``, comparisons, and one ``CONTAINS`` or ``PREFIX`` operand; an operand of the
       wrong type is ``INVALID_ARGUMENT``.
   * - Writes
     - Untimed attribute columns go as the context takes them (see above); a time is
       ``INVALID_ARGUMENT``. An update without keys or columns writes nothing. Writes to missing
       prims, deletes, and time advances return ``UNIMPLEMENTED``.
   * - Long-poll reads
     - Wait up to ``maximumWait`` and the call's deadline; a ``TIMEOUT`` answer does not set
       ``waited_ms``, which no protocol message carries.
   * - Retention
     - The simulation's store decides; an OVStage store keeps the latest sealed value of each
       attribute, so a read at a time older than a later retained value is ``OUT_OF_RANGE``.
       HAS and applied-schema predicates select prims by their current membership, also at an
       earlier end, so such a selection can include prims that gained the attribute or schema later
       and miss prims that lost it, were removed or were retyped since. List the paths for the exact
       prims at that end.
   * - Access token
     - One ``isaac-world-state-access-token-bin`` entry; a missing, wrong or repeated one is
       ``UNAUTHENTICATED``.
   * - Not-running answers
     - ``FAILED_PRECONDITION`` with the ``WorldStateTermination`` detail.
   * - ``isaacsim-status-code`` trailer
     - Isaac Sim's own trailer with the exact ``StatusCode`` of a failure; other clients ignore it.

The server supports the parts of the protocol that ``IData`` expresses. It does not
return iterators, full change histories or every attribute (``*``), and it does not delete
attributes or advance the simulation time, which the simulation advances itself. An update request
without ``participant_id`` can write multiple attribute columns as one input when the
simulation supports atomic batches; it sets no time, and a request or update timestamp is
``INVALID_ARGUMENT``. A batch goes through the context, as described above. A
``GrpcListener`` uses an unencrypted connection, so listen on a loopback address unless the network
is trusted. ``SimulationServer.hpp`` lists the details.
