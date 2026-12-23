// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateListener.hpp>
#include <isaacsim/server/simulation/Export.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace server
{
namespace simulation
{

/**
 * @brief Binds a participant of the served simulation that runs in another process, by its identity.
 * @details Called once per identity, at its first request on the participant route; the server keeps the returned
 * endpoint. Return StatusCode::eNotFound for an identity the simulation does not serve remotely.
 */
using ParticipantBinder =
    std::function<common::interfaces::Result<std::shared_ptr<common::interfaces::details::IExecutionEndpoint>>(
        const std::string& participantId)>;

/**
 * @brief Settings of a SimulationServer.
 */
struct SimulationServerConfig
{
    /**
     * @brief Identifier of the served simulation; requests that name another simulation fail with NOT_FOUND.
     */
    std::string simulationId;

    /**
     * @brief Access token every request must carry, exactly 32 bytes, or empty to accept requests without one.
     */
    std::string accessToken;

    /**
     * @brief Longest a long-poll read waits for simulation progress, however long the request allows. Must be positive.
     */
    std::chrono::milliseconds maximumWait{ 5000 };

    /**
     * @brief Accept the requests the server serves, such as isaacsim::transport::grpc::GrpcListener instances. At least
     * one; none may be null, listed twice or started.
     * @details Every listener serves the same server, so a client may use any of them: the server binds each
     * participant once whichever listener its requests arrive on, and orders control commands from every listener as
     * one sequence. The server starts the listeners in order, and shuts them down when the server shuts down; a
     * listener serves one server once. Each listener decides its address, its request size limit and how many requests
     * it serves at once.
     */
    std::vector<std::shared_ptr<protocol::ovsim::IWorldStateListener>> listeners;

    /**
     * @brief Binds the participants served on the participant route, or empty to serve no participants; requests
     * that name a participant then fail with UNIMPLEMENTED.
     * @details Called once per participant, on its first request, outside the server's locks; a failed bind is
     * retried by the next request. Shutting the server down closes the bound endpoints and releases them and the
     * binder, so a participant is served by one server per run: an execution that binds each participant once cannot
     * serve it from a restarted server. The binder must not shut its own server down, which waits for the request that
     * calls it.
     */
    ParticipantBinder bindParticipant;

    /**
     * @brief True to accept control commands on the control participant's route (`participant_id` `__cp`), so other
     * processes can play, pause, step and stop the run; false, the default, refuses them with UNIMPLEMENTED.
     * @details The simulation must implement interfaces::ISimulationControl. Anyone who can reach the server can then
     * control the run, so set an access token unless the network is trusted. A read that waits for the run state to
     * change holds a thread of the listener it arrived on while it waits, up to maximumWait.
     */
    bool acceptControl = false;
};

/**
 * @class SimulationServer
 * @brief Serves the OV Sim World State protocol from a simulation's run, through the host's context over its stage and
 * the listeners of its configuration.
 * @details Plain-route requests read and write through the host's context (common::interfaces::IData), such as an
 * isaacsim::context::local::LocalContext, so values, timestamps and errors are the context's own; the simulation
 * serves the run's lifecycle: its state and current time. The server holds both until it shuts down, and implements
 * the parts of the protocol that these interfaces can express.
 *
 * Time is addressed as the progression protocol's plain route addresses it: every time field carries an ordinal of
 * the run's time-to-ordinal mapping, which the simulation publishes on `/__sp` (`__sp:timeZeroOrdinal`,
 * `__sp:roleCount`) from its first start, and the server reads through the context and keeps for the run. The context
 * reads by time, so a read ends at the end of a time step and a read of changes starts with a time step; other ordinals
 * are not supported. A run that publishes no mapping on `/__sp` is served untimed reads only.
 *
 * Reads and writes that name a participant in `participant_id` metadata take the participant route instead: the
 * endpoint calls of a participant that runs in another process, in nanoseconds on its timeline, served when
 * SimulationServerConfig::bindParticipant is set and UNIMPLEMENTED otherwise. A read opens the endpoint, waits for an
 * activation, or reads the open activation's input, and a write is a step write or a failure report, as the
 * progression protocol's endpoint router carries them. A step write carries several columns and ends the activation
 * at the time it names, which must be the open activation's, or -1 for the initialization; the participant's
 * execution applies it whole or not at all. Only a participant attached with an initialization activation has one,
 * which its first activation read waits for and the run barrier names with `__sp:initOrdinal`; other participants'
 * reads at -1 and output with the first step write are refused. An identical resend of the last accepted
 * attempt is answered without applying it again, and a rejected attempt may be sent again; one whose outcome the
 * participant's execution cannot tell is unresolved, which fails the participant and answers it and every later step
 * write of the participant UNKNOWN with `unresolved` in `isaac-component-write-outcome`. A call refused because the
 * run ended answers FAILED_PRECONDITION with the run state in `isaac-component-run-state`. The run barrier reads the
 * run's mapping through the context once the participant's binding and activation opened it, and once the run retired
 * by then answers FAILED_PRECONDITION with `run_retired` in `isaacsim-status-details`; one refused before that check
 * carries no `run_retired`: a binding SimulationServerConfig::bindParticipant refuses, such as on a simulation that has
 * ended, as after its `close()`, answers as the binder failed. `ReadSimulationTime` is always served on the plain
 * route.
 *
 * - `ReadWorldState` returns the latest values of selected attributes as of the requested end ordinal, or of the
 *   latest state without one; `LATEST_TIMESTAMPED`, and a start ordinal, need the simulation to report publication
 *   times, which come back as the end of the time step each prim's own value was published in; a value a native
 *   participant may have written before the change history the simulation's stage retains reports a later step that
 *   bounds it, as does a value written before an output the stage's change reads may miss, such as a USD animation
 *   sample, the exception to the OV Sim Data API specification section 2.8 that
 *   isaacsim::usd::ovstage::WorldState::read() documents. Each selected attribute comes back in its own
 *   result sets, so the rows of one set are the matched prims that have that attribute, with one set per value type
 *   and, for timestamped reads, per publication time. A plain read of prims whose rows would mix a schema fallback with
 *   a value stored with another type answers one result set per type. When `usd-path` is selected
 *   in a `LATEST` read without a start, matched prims without any selected attribute are listed in a set of their
 *   paths, as `select` does not filter prims. A read with an end beyond the simulation's progress waits for that
 *   progress when the request allows, up to SimulationServerConfig::maximumWait; an end before the run is out of range,
 *   and before the first start no ordinal is readable yet. An end at the initial world reads the latest state while the
 *   simulation cannot read time zero yet, and is out of range afterwards, as the simulation keeps no earlier state.
 * A path-list read of an attribute that fails as a whole because some prims are missing, lack the attribute or are
 * left out as below is read again for the prims that exist and that a HAS listing names, schema fallbacks included, and
 * by halves where that fails, down to single prims; prims that store different types are read by halves too. So every
 * such prim keeps its row at any prim count, as do the pseudo-root, the `/__sp` prims, and prims of structural `usd-`
 * and progression `__sp:` names, which the listing does not see and which are read by halves. After a refusal, the
 * prims the listing does not name that have no prim type are read too, after one read of their types, and the others
 * are left out as refused; after an absence they are all left out, so a schema fallback of a prim defined after the
 * stage was populated is left out beside a prim without the attribute. A listing the context
 * refuses, as at an end it cannot serve, is no hint: the list is read by halves. Rows keep the list's order. Up to
 * 1024 prims, parts refused as unpublished are split down to every prim; in a longer list, for at most eight such
 * prims: past 16⌈log2 n⌉ attempts, the parts not read are left out as refused, so engine data of n prims costs O(log n)
 * reads. So under `unpublished`, rows may also be missing for prims that were not read once that budget ran out, above
 * 1024 prims; read fewer prims to recover them. For k failing prims
 * among n, the halves take at most 2k⌈log2 n⌉ attempts to read a part, each one read of the context, or two where rows
 * of different shapes are read again as a table. An attribute the context refuses by its name, as it refuses a read
 * of no prims, is left out without reading parts. `FULL` history and selecting `*` are not supported. The server
 * returns whole results and never an iterator, so a continuation is an invalid request. The watermarks are the ends of
 * the time steps the simulation can read, or the initial world before any; -1 before the first start. The simulation
 * confirms a time step only once it sealed it, so the latest step it can read is its current time once that is past
 * zero, and time zero as the server probes it (below). That step does not go back across sequential calls, as the
 * current time does not, and the read watermark of a read without an end, the available watermark and
 * `ReadSimulationTime` are never earlier than it. The paired context must serve every time up to the simulation's
 * current time. The simulation's time-to-ordinal mapping is fixed at its first start; a server serves one simulation,
 * so a new run over the stage needs a new server. Without an end, each attribute is read at its own latest state, so
 * the read watermark is the step the simulation could read when the read started, through which every attribute was
 * delivered, and publication times in the reply can be later than it; the available watermark is the step the
 * simulation can read when the read finishes, never a publication time ahead of that.
 * - `WriteWorldState` on the plain route writes `UPSERT` columns together through the context, as described below. A
 *   timestamp selects the input position explicitly. Deletes, `INSERT`, mixed timestamps and advancing the simulation
 *   time are unsupported.
 * - `ReadSimulationTime` reports the end of the latest time step the simulation can read, as the watermarks do, the
 *   initial world before any, or -1 before the first start. Once the run retired, such as once the simulation's
 *   `close()` has begun, it is refused as below, however the run ended and also after earlier requests read a time.
 *
 * Unsupported requests fail with UNIMPLEMENTED. Failures carry their StatusCode in the `isaacsim-status-code`
 * trailing metadata, so an Isaac Sim client restores it exactly.
 *
 * The server also serves Isaac Sim clients that opt in to the context's semantics, with the request metadata
 * `isaacsim-host-context: 1`. It serves one such form, a
 * plain-route `ReadWorldState` that also carries `isaacsim-read-rows: 1`: one interfaces::IData::readAttributes() call
 * of the context, which resolves the selection, a path list or a predicate, in the same call. Every reply to it after
 * the access token check, failures included, carries `isaacsim-host-context: rows`, the forms the server serves; any
 * other request, including one with only some of these keys, or with other values, is served as the paragraph after
 * next describes, except that a plain read that carries `isaacsim-host-context: 1` once, without the rows form, also
 * names the type of values that keep the unit component axis the protocol's layout drops, `(prims, 1)` or
 * `(prims, elements, 1)`, so the client restores that axis, and carries untyped numbers of rank three as the tuple
 * array of their shape (see below); it carries no acknowledgment. The opted-in read:
 * - without an end reads the context's latest table: during a run, of one published state; while nothing runs, read
 *   live and not atomically, so a paused write while it is read can show in one column and not another, though the
 *   table may reflect one state for all columns;
 * - at an end ordinal reads the table at the end of that time step, once the simulation can read it, waited for as
 *   above;
 * - at the initial world reads as without an end, until the simulation can read time zero; then it is OUT_OF_RANGE;
 * - with `LATEST_TIMESTAMPED` or `FULL` history, a start ordinal, or a name with `*` in `select`, is INVALID_ARGUMENT;
 * - that names an attribute, or a prim of a path list, twice is refused INVALID_ARGUMENT by the context, as its
 *   readAttributes() takes each once, where other reads drop the repeats.
 *
 * The reply holds a result set listing the table's prims (`usd-path`) in the table's order, then, for each selected
 * attribute, sets of `usd-path` and the rows of the prims that hold a value, one per value encoding, as
 * protocol::ovsim::encodeRows() encodes each row with the column's type name, or without one, with the type that
 * protocol::ovsim::nameRowType() names for the row, so each row keeps its shape, except that a trailing unit axis is
 * dropped, and a row of rank two or more that no structural type carries, such as int64 tuples, fails the read
 * INVALID_ARGUMENT; a column's set names its declared type, structural or semantic, unless the row is in World State's
 * layout of a one-component type, so the client lays the rows out as the context does, which goes beyond the
 * protocol's convention that a column names semantic types only; `isaacsim-table-time` reports the table's time, as the
 * context reported it: the published state's during a run, or the engine's data time for a table of engine data read
 * from the engine's state, and while nothing runs the latest completed time, which bounds the data from below. The
 * watermarks are the plain route's. A failure carries its details of protocol::ovsim::statusDetailNames() that are set,
 * such as `simulation_running` for engine data the published state does not hold, in `isaacsim-status-details`. The
 * read is served only while the simulation and the context serve the run they shared at start: once the simulation's
 * close() has begun, also when a native participant then fails to close, or another simulation replaced it over the
 * stage, or once the context left the run's stage, as when closed and finalized again over another stage, it is refused
 * FAILED_PRECONDITION with the `WorldStateTermination` detail and `run_retired` in `isaacsim-status-details`. The
 * context's own waits for the run, such as behind a start that waits for a lease, for a publication, or for a close in
 * progress, end at the call's deadline (DEADLINE_EXCEEDED), once the caller cancels it, or once the server shuts down
 * (FAILED_PRECONDITION with the `WorldStateTermination` detail), with nothing applied. Nothing else of the call is
 * bounded that way: the stage's own locks, a wait behind another physics data call in the process, which lasts as long
 * as that call, and the waits of the simulation's state and current time. An engine callback of the host that asks the
 * same server to start the run while a call holds the run's lease is not supported: both calls then end only by their
 * deadlines, and the start happens once the call releases the lease.
 *
 * The server serves every other plain-route `ReadWorldState` from the context too, keyless or opted in to no form. The
 * latest time the simulation can read is its current time once that is past zero, as a run confirms a time only once it
 * sealed it; at zero, time zero once the context's read of no prims at time zero succeeds, which the server probes;
 * before that, the initial world. The time-to-ordinal mapping and that probe are read through the context. Without an
 * end, a read gets the context's current values: during a run, the state the simulation published, with engine data
 * from the engine's state where physics runs in the server's process; before the first start, while paused, and once
 * the run stopped or failed, live stage and engine values, including schema fallbacks and derived poses and masses. At
 * an end ordinal it reads World State at the end of that step, never the engine's state, also at the initial world's
 * ordinal. A path list that names `/__sp` or a prim below it reads World State at its end, or without one at the latest
 * step the simulation can read, so its progression values (`__sp:timeZeroOrdinal`, `__sp:roleCount`; other progression
 * values are absent) and its other prims come from one sealed state, with the differences of any read at a time: schema
 * fallbacks are served, `rigid-body:transforms` is derived, and engine data is left out (`unpublished`, or
 * `simulation_running` where it reads the initial world without a time during a run); without an end, it is
 * OUT_OF_RANGE before the simulation's first start, and reads the initial world, the latest state, while it can read no
 * time and has not progressed past time zero; if the simulation sealed time zero during that read, it reads again,
 * whole, at the latest readable step, so that its attributes come from one step. In a run with several participants at
 * time zero, such a read of the initial world before the simulation sealed time zero can combine values that different
 * participants published at time zero, as the context names no publication it read. Without an end it reads at the
 * latest step the simulation can read when the read starts; a read out of range there reads again, once, at the latest
 * step readable then, and stays OUT_OF_RANGE without a newer one. An attribute that the context refuses because the
 * state it serves does not hold it, engine data during a run that it does not read from the engine
 * (`simulation_running`) or at a time or with publication times (`unpublished`), is left out in every state for the
 * prims it refuses, keeping the prims that give a value, unless every prim gives one from the running engine, as those
 * are separate engine states. An authored engine field, such as `physics:velocity`,
 * is such engine data even on a host without a physics engine: at an end ordinal or with publication times it is left
 * out (`unpublished`), as the context refuses it in process. A value the protocol cannot carry is left out as absent:
 * several arrays, such as a multi-buffer engine getter gives, numbers of rank four or more, or numbers of rank three
 * without a declared type, except that for a request with `isaacsim-host-context: 1` untyped numbers of rank three
 * whose element type and last extent a structural tuple type has travel as that tuple array, such as
 * `(prims, dofs, 2)` articulation limits as `float2[]`; such a value read from the running engine is refused
 * UNIMPLEMENTED; the path-dictionary ids of a `string[]` are served as unnamed `uint64` rows, except that the string
 * names Isaac's schemas declare are served as text, a `uint64` authored under one of them included. Live values are
 * named with the type that the prims store, as published values are, and prims that store different types are read
 * apart, by halves. A timestamped read reports no result set later than its end, or than the latest step readable once
 * the attribute was read, and filters by its start with the time it reports: the context stamps a value it did not take
 * from a publication, such as a schema fallback, with time zero, while a step published during the read keeps its own
 * time. During a run, a filter that tests for an attribute the stage generates, such as `has("rigid-body:transforms")`,
 * is refused (UNIMPLEMENTED), as the published state cannot select by it; select such prims by path. Where only some of
 * the selected prims have an attribute, the reply holds the prims that give a value, schema fallbacks included. A
 * run that ends during a read's wait for its end fails the read
 * FAILED_PRECONDITION; it carries `run_retired` only when a call to the context was refused or the run retired, as
 * below, which the wait checks as it polls. A reply carries at most one `isaacsim-status-details` trailer: on success,
 * the reasons attributes were left out; on failure, only the failure's own details. A read's `max_wait_ms` bounds only
 * its wait for its end, and the context's calls, the probe of time zero included, run until the call's deadline: a
 * read, including an immediate one, can also wait behind a pending start or publication, up to the call's deadline, and
 * a call without a deadline waits for it without a bound. A probe of time zero whose wait ends that way fails the read
 * with its DEADLINE_EXCEEDED or CANCELLED, never as readable. Any call can also wait behind another physics data call
 * in the process, which neither the deadline nor a cancellation ends. The context's calls otherwise end once the caller
 * cancels or the server shuts down, and are served only while the simulation and the context serve the run they shared
 * at start: otherwise a call that calls the context, a read, a write or `ReadSimulationTime`, is refused
 * FAILED_PRECONDITION with the `WorldStateTermination` detail and `run_retired` in `isaacsim-status-details`, also when
 * the refused call was one the request could do without; the mapping the server keeps for the run is checked alike
 * before it is used. A paused untimed engine read is not isolated from a concurrent engine write, as in process: each
 * physics data call takes the engine alone, but a read that makes several calls can see the write between them.
 *
 * A column of a plain-route write or a step write without a `type_name`, in the arm a client gives untyped values (a
 * scalar or a scalar array per prim, or text), is written untyped, as host code writes such values, so a stored
 * matrix, tuple, role or token takes it; any other column declares its type, which the stored type must accept during
 * a run.
 *
 * A plain-route `WriteWorldState` goes to the context: one column as its write, several as its batch. The plain route
 * carries no participant identity, so a request that sets a time, on the request or on any update, including an update
 * without values, is refused whole with INVALID_ARGUMENT before anything else is checked or applied, as
 * omniverse-simulation's outside-in route refuses it. Once the simulation has started, the context takes it as in
 * process: stage attributes are queued for the next step, and engine data is a command that physics applies before its
 * next step, also while paused, where physics runs in the server's process, and is refused elsewhere
 * (`simulation_running`), as is a batch of stage attributes and engine data; once the run stopped or failed, engine
 * data applies and stage attributes are refused. A batch gets the context's answer, as the context's own caller does:
 * the context takes a batch of stage attributes as one input, and refuses one it cannot take as one
 * (`scalar_fallback`), which permits writing its columns one by one. Before the first start, an untimed write is host
 * code's untimed write: it authors the stage at once, so a read sees it and a refusal comes at the call, except that an
 * attribute that none of the selected prims has, and that is neither engine data nor a name the stage converts, such as
 * a mass field, becomes the run's input at time zero, of any value kind and whatever type the request names, and that
 * one only some of them have, or engine data that not all of them have, is refused whole with host code's refusal of a
 * missing attribute; a batch gets host code's batch outcome, which takes a batch physics serves whole and refuses any
 * other as one
 * (`scalar_fallback`), so its columns can be written one by one, except that each column is admitted as its single
 * write is: a batch of attributes that none of the selected prims has, selected by path lists, is the run's input at
 * time zero, and a column that only some of them have, engine data included, refuses it (NOT_FOUND). Every write once
 * the run has started queues into the run's one input queue and write ledger, so a column written twice for one input
 * position is refused (ABORTED); but engine data that the context files for physics is not ordered against input
 * already queued for the next step, which can still override it there. A filed engine write that fails when physics
 * applies it fails that write only, and the host counts and logs it; a batch may then have been applied in part. A
 * write that names
 * `/__sp`, a prim below it or a `__sp:` attribute is refused (INVALID_ARGUMENT), after the refusal of a time and the
 * request's validation. A key that names no single prim, such as a pattern, is refused (INVALID_ARGUMENT, "Invalid
 * absolute prim path") before the context takes the write; a read through the context refuses such a key alike. A write
 * is served only while the simulation and the context serve the run they shared at start: otherwise, or once the server
 * shuts down while it waits, it is refused FAILED_PRECONDITION with the `WorldStateTermination` detail
 * DEFINITELY_NOT_APPLIED, and with `run_retired` in `isaacsim-status-details` when the run retired. A caller that
 * cancels gets CANCELLED without that detail; the context's waits end then. Other refusals carry their details in that
 * trailer too.
 *
 * A plain-route request carries no activation, so a participant's own plain-route reads and writes, such as those of a
 * RemoteContext, RemoteSimulationData or the joined simulation in its process, are outside calls, even inside its
 * activation, served as the two paragraphs above describe. During a run, a read without a time is served from the state
 * the simulation last published, which includes the activation's input. A read at a time or an ordinal reads World
 * State there: it fails at the activation's time until the activation completes, and at an earlier step once a value
 * changed after it. HAS and applied-schema predicates select prims by their current membership, also at an earlier
 * time, so such a selection can include prims that gained the attribute or schema later and miss prims that lost it,
 * were removed or were retyped since. List the paths for the exact prims at that time.
 * Reads of engine data without a time give the engine's state where physics runs in the server's process, and are
 * otherwise left out or refused, with `simulation_running` without a time and `unpublished` at a time; stage writes are
 * queued as input to the run, and engine writes are commands that physics applies before its next step where physics
 * runs in the server's process. The participant route reads an activation's input and carries its output.
 *
 * Over an unencrypted listener, such as a GrpcListener of isaacsim.transport.grpc, the access token only keeps out
 * clients that do not know it; listen on a loopback address unless the network is trusted.
 *
 * Methods may be called from any thread.
 */
class ISAACSIM_SERVER_SIMULATION_API SimulationServer
{
public:
    /**
     * @brief Start serving a simulation's run through the host's context.
     * @details Plain-route requests, opted in or not, and `ReadSimulationTime` are served through the context as the
     * class describes; the participant and control routes serve the simulation. Anyone who holds the access token can
     * make opted-in reads, as any other request.
     * @param[in] simulation Simulation whose run to serve. Must not be null.
     * @param[in] context The host's context over the simulation's stage, such as an
     * isaacsim::context::local::LocalContext; the server holds it until it shuts down, and releases it after the
     * simulation. A wrapper that forwards to a LocalContext must re-target each call's scope to the context it forwards
     * to, keeping the rest of the scope, or that context does not check the served run.
     * @param[in] config Server settings.
     * @return The running server; StatusCode::eInvalidArgument for a null simulation, no listener, a null listener or
     * one listed twice, an empty simulation identifier, an access token that is not 32 bytes, or a wait that is not
     * positive; StatusCode::eNotSupported for a listener that lacks a capability the protocol needs; then, before any
     * listener starts, StatusCode::eInvalidArgument for a null @p context, or one that does not serve the run of
     * @p simulation over the same stage (common::interfaces::details::IRunBoundData), as a context over another stage,
     * or a simulation whose close() has begun; or StatusCode::ePreconditionFailed if a listener started before or
     * cannot accept requests, as when its address cannot be bound. A listener that fails to start shuts down the
     * listeners started before it, so none of them can serve another server.
     */
    static common::interfaces::Result<std::unique_ptr<SimulationServer>> start(
        std::shared_ptr<common::interfaces::ISimulation> simulation,
        std::shared_ptr<common::interfaces::IData> context,
        SimulationServerConfig config);

    /**
     * @brief Shut the server down, as shutdown() does.
     */
    ~SimulationServer();

    SimulationServer(const SimulationServer&) = delete;
    SimulationServer& operator=(const SimulationServer&) = delete;

    /**
     * @brief Stop accepting requests, shut the listeners down, wait for running requests to finish, and release the
     * simulation, the participant binder and the endpoints it bound, then the context.
     * @details The server retires the simulation it serves: waiting long-poll reads end with FAILED_PRECONDITION and
     * the `WorldStateTermination` detail of a read, a call after the simulation is released is refused with that
     * of a call that applied nothing, and bound endpoints are closed. The context goes after the simulation, as
     * destroying it can close the stage the simulation runs over. Later calls have no effect.
     */
    void shutdown();

private:
    struct Impl;

    explicit SimulationServer(std::unique_ptr<Impl> impl);

    std::unique_ptr<Impl> m_impl;
};

} // namespace simulation
} // namespace server
} // namespace isaacsim
