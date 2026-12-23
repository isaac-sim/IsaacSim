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

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/context/remote/Export.h>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/protocol/ovsim/IWorldStateConnection.hpp>
#include <isaacsim/simulation/Simulation.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace remote
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Settings of the simulation a RemoteContext joins.
 * @details The fields of RemoteSimulationClientConfig.
 */
struct RemoteContextConfig
{
    /**
     * @brief Connection to the host's World State service, such as an isaacsim::transport::grpc::GrpcConnection. Must
     * not be null, and must carry every capability the protocol needs.
     * @details The context's data client, its simulation's control client and the endpoints of its participants all
     * call the host over this one connection, which they keep while they live.
     */
    std::shared_ptr<protocol::ovsim::IWorldStateConnection> connection;

    /**
     * @brief Identifier of the simulation the host serves.
     */
    std::string simulationId;

    /**
     * @brief Access token sent with every request, exactly 32 bytes, or empty to send none.
     */
    std::string accessToken;

    /**
     * @brief Longest each call to the host may take. Must be positive.
     */
    std::chrono::milliseconds deadline{ 10000 };

    /**
     * @brief Longest one request of the joined simulation waits on the host for the run, after which it asks again.
     * Must be positive.
     */
    std::chrono::milliseconds pollInterval{ 1000 };

    /**
     * @brief Inputs of explicit prims that this process's stage keeps in sync with the host, beside those the
     * simulation's native participant declares with isaacsim::common::ovstage::IOrdinalParticipant::getNativeInputs():
     * inside each activation of the native participant, before it runs, their values at the activation's time are
     * read from the host into that stage. Each names absolute prim paths, at least one, and a visible attribute: not
     * empty, without `*`, and not starting with `_` or `usd-`.
     */
    std::vector<isaacsim::common::ovstage::NativeInput> syncedInputs;

    /**
     * @brief Route data access and type checks directly to the host, without opening a local stage.
     * @details Cannot be combined with syncedInputs or a borrowed stage.
     */
    bool stageFree = false;
};

/**
 * @brief Simulation context of a process that joins a simulation another process hosts and serves with a
 * SimulationServer.
 * @details The context has the two phases of isaacsim::context::local::LocalContext, separated by
 * finalize():
 * - Authoring: operations on an open OpenUSD stage behave as in a LocalContext. Author or open the scene the host
 *   simulates, so prim paths and initial values agree.
 * - Simulation: finalize() loads that stage into an OVStage stage of this process, the stage the process's native
 *   participants run against; getStageId() gives it. Reads and writes then go to the host's simulation data: a read
 *   returns the host's latest values, or its values at a given time. A host's SimulationServer writes a write without a
 *   time through the host's context as host code's: before the first start it authors the host's stage at once,
 *   except that a write of any value kind of an attribute that none of the selected prims has, and that is neither
 *   engine data nor a name the stage converts, such as a mass field, becomes time-zero input to the run, which reads
 *   back only after the first step and refuses a second write of it before then (StatusCode::eWriteConflict), and that
 *   engine data not every selected prim has, or an attribute only some of them have, is refused whole; once the run has
 * started, engine data is a command physics applies before its next step, also while paused. A read returns what host
 * code gets from the host's context at the same boundary: the host derives what its context derives, such as the schema
 * fallback of an attribute it holds no value of, as OpenUSD gives it, poses and masses of prims physics does not
 * simulate, and articulation properties; the client derives nothing. A missing prim, or an attribute without a
 * fallback, still fails as absent, with StatusCode::eInvalidArgument and the absence detail, except that
 * readAttributes() from a host's SimulationServer fails a missing prim without that detail. Values keep the layout host
 * code reads them in: the protocol drops the unit component axis that a stage keeps for a one-component type, such as
 * `(prims, 1)` for a `double` or `(prims, n, 1)` for a `float[]`, so the host names such values' type and the context
 * restores the axis (isaacsim::usd::ovstage::toStageLayout()). The host is an Isaac Sim host of the same release: a
 * host that serves World State without Isaac Sim's context, such as an omniverse-simulation peer, is not supported as a
 * host. The host's run creates an attribute it lacks from the values it is written, so an untyped write names the type
 * the prims' schemas declare when the values can hold it, by isaacsim::context::local::LocalContext's rule (text, one
 * number per row, or several numbers per row with one row per prim in a shape the type keeps), converting numbers to
 * its element type within their family (floating point, or integral). Refused with StatusCode::eInvalidArgument, as a
 * prim stores the attribute with another type, each untyped column the host stores with another type is named with the
 * stored type, where that keeps its shape, and the write or batch is sent once more, with the other columns' types
 * kept. A column is never converted to another element type: one whose values have another element type than stored,
 * such as float64 for a `float` or int32 for an `int64`, is resent with the caller's values, without a declared type
 * named on them, so the host takes or refuses the write or batch as host code's: it refuses such values during a run
 * and converts them before the first start. During a run, a float64 `extent` written to a prim whose schema does not
 * declare `extent`, such as an Xform or a Scope, is refused, where host code takes it. A selection that mixes prims
 * storing the attribute with another type and prims that lack it has no one stored type, so its write or batch is
 * refused with StatusCode::eInvalidArgument, where host code takes it: write such prims separately. A stage-free
 * context also names one row of several numbers written to several prims, which the host then writes to each of them,
 * where host code and a companion refuse it. It sends an untyped write of an entity-scoped engine name
 * (isaacsim::common::interfaces::details::entityScope()) as given, without looking up a declaration, so a custom schema
 * property under `articulation:` is written untyped. Structural queries, including untimed read() calls of the
 * structural attributes (named `usd-`, such as `usd-prim-type`), answer from this process's stage, whose structure is
 * the host's, and structural edits fail with StatusCode::eNotSupported, as the host's structure is fixed once its run
 * starts. Parameters stay this process's.
 *
 * Writes go where the phase sends them: in the authoring phase, a write edits this process's own stage, and the host
 * never sees it. To write the host's data while authoring locally, finalize first or use a stage-free context. A
 * context over a borrowed OVStage stage starts in the simulation phase, so its writes reach the host from the first.
 * Writes to the host go over this context's own connection. Once this process's own part in the run has ended, no
 * write is sent: it fails with the failure that ended its part, or with StatusCode::ePreconditionFailed once the
 * simulation closed, the process is leaving the run, or it saw the run end. A process that has not seen the end, such
 * as one with no participants that only waited for it (getSimulation()->wait()), still sends the write, and the host
 * refuses it. Argument checks, such as reserved names and value types, can fail first, and a stage-free write of
 * untyped values may still read the host's schema types.
 *
 * The context joins the host's simulation as it is made: getSimulation() is that simulation, whose native
 * participants run against the context's OVStage stage once finalize() has made it. With stageFree enabled, data
 * access and isA() query the host. The latter requires support for prim type hierarchy filters. Operations that
 * require a local stage fail with StatusCode::eNotSupported in this mode. For values without an explicit type,
 * writes use the declaration shared by the host prims when it can be resolved from the client's schema registry.
 * Untimed reads get the host's schema fallback for a missing value.
 * Construction does not contact the host. The context joins once. Once the joined simulation's close() is admitted,
 * through close() or getSimulation()->close(), the context's data calls (read(), readColumns(), readWithTimestamps(),
 * readAttributes(), readBatch(), write(), writeBatch(), and a stage-free isA()) fail with
 * StatusCode::ePreconditionFailed and the run_retired detail before they send anything; a call overtaken by a
 * concurrent close may be refused part way. Queries of the local stage alone, such as hasApi(), stay local.
 * Saving fails with StatusCode::eNotSupported in the local simulation phase
 * because OVStage stages cannot be saved.
 *
 * On a host's SimulationServer, which serves the host's context, the context's data calls are outside calls, even
 * inside the activation of a participant of this process, as the host cannot tell them from another client's. During a
 * run, the context's reads without a time serve the state the host last published, which includes the activation's
 * input. A read at the activation's time fails with StatusCode::eOutOfRange until the activation completes. Reads of
 * engine data without a time give the host engine's state where physics runs in the host's process, and are otherwise
 * left out or refused, with the `simulation_running` detail without a time and the `unpublished` detail at a time; a
 * stage write becomes input to the run, and an engine write is a command physics applies before its next step where
 * physics runs in the host's process. The participant route reads an activation's input and publishes its output: a
 * view over a RemoteExecutionEndpoint, or a native participant's synced inputs and step write.
 */
class ISAACSIM_CONTEXT_REMOTE_API RemoteContext final : public interfaces::IContext,
                                                        public interfaces::IData,
                                                        public interfaces::IPrim,
                                                        public interfaces::IStage
{
public:
    using interfaces::IData::read;
    using interfaces::IData::readWithTimestamps;
    using interfaces::IData::write;
    using interfaces::IPrim::applyApi;
    using interfaces::IPrim::createPrimAttribute;
    using interfaces::IPrim::definePrim;
    using interfaces::IPrim::getPrimAttributeConnections;
    using interfaces::IPrim::getPrimPropertyMetadata;
    using interfaces::IPrim::getPrimRelationshipTargets;
    using interfaces::IPrim::getVariantSelection;
    using interfaces::IPrim::getVariantSets;
    using interfaces::IPrim::hasApi;
    using interfaces::IPrim::isA;
    using interfaces::IPrim::removeApi;
    using interfaces::IPrim::removePrim;
    using interfaces::IPrim::removePrimAttribute;
    using interfaces::IPrim::setPrimAttributeConnections;
    using interfaces::IPrim::setPrimPropertyMetadata;
    using interfaces::IPrim::setPrimRelationshipTargets;
    using interfaces::IPrim::setVariantSelection;
    using interfaces::IStage::addReferenceToStage;

    /**
     * @brief Releases this process's stage of the current phase, if created; a native participant of the simulation
     * keeps it open until the simulation releases the participant: once it closes, or when the simulation is destroyed.
     */
    ~RemoteContext() override;

    RemoteContext(const RemoteContext&) = delete;
    RemoteContext& operator=(const RemoteContext&) = delete;

    /**
     * @brief Loads the authored stage into an OVStage stage of this process and enters the simulation phase.
     * @details Calling it again in the simulation phase has no effect.
     *
     * @return Success, StatusCode::eNotSupported in stage-free mode, or the local stage's failure, as
     * isaacsim::context::local::LocalContext::finalize() returns it, such as StatusCode::eInvalidArgument for a stage
     * outside the simulation stage convention; the context then stays in the authoring phase.
     */
    interfaces::Result<void> finalize() override;

    /**
     * @brief Closes the joined simulation in stage-free mode. In the simulation phase, closes the joined simulation
     * before closing the local stage. In the authoring phase, closes only the local stage.
     *
     * @return Success or the failure to close the simulation or stage. In the authoring phase,
     * StatusCode::ePreconditionFailed if no stage was created.
     */
    interfaces::Result<void> close() override;

    /**
     * @brief Gets the identifier of this process's stage: OpenUSD before finalize(), OVStage after.
     *
     * @return The stage identifier, or -1 if no stage is created.
     */
    int64_t getStageId() const noexcept;

    /** @brief Reports whether finalize() moved the context to its local simulation phase. False in stage-free mode. */
    bool isSimulating() const noexcept;

    /** @brief Gets the settings of the simulation the context joins. */
    const RemoteContextConfig& getConfig() const noexcept;

    /**
     * @brief Gets the simulation that another process hosts, which the context joined as it was made.
     * @details The Simulation has the API of one in the host's process, over the host's run:
     *
     * - attachParticipant() and bindView() take part as the participant of that identity, which the host has
     *   attached and serves. The host decides its binding; the arguments given here are checked against it when the
     *   participant first takes part. A mismatch fails that call with StatusCode::eInvalidArgument, and fails the
     *   host's run and this process's part in it, so neither waits for the participant.
     * - A participant implementing isaacsim::common::ovstage::IOrdinalParticipant runs at a fixed rate on a worker of
     *   this process against the context's OVStage stage, and attaching one before finalize() fails with
     *   StatusCode::ePreconditionFailed. The host attaches it with an initialization activation, at which it
     *   initializes and publishes its initial state, from that stage alone. After its initialization it declares its
     *   inputs once with IOrdinalParticipant::getNativeInputs(). Those inputs and RemoteContextConfig::syncedInputs
     *   form the sync set, read inside each later activation, at its time, over the participant route and written into
     *   that stage; the set is read only during that participant's activations, so a context without one syncs
     *   nothing. Inputs of one attribute merge, each prim read once, and attributes over the same set of prims, in any
     *   order, share one read, so the cost is one read from the host per such group per activation. Prims the host
     *   lacks are skipped, and an attribute whose prims are all absent keeps its last local value. An attribute is not
     *   written again while the host gives the prims and values it last wrote and nothing else has written or removed
     *   them in that stage since, so unchanged inputs publish no change. One attribute name must hold one type across
     *   the merged inputs, or the participant fails with StatusCode::eInvalidArgument. Above 1024 prims, a host that
     *   cannot list the prims that hold an attribute fails a read in which some lack it, with a message that names the
     *   limit. An input with an empty attribute name, a name that contains `*` or starts with `_` or `usd-`, or a path
     *   that is not an absolute prim path fails the participant.
     *   After each activation, every attribute value it wrote is sent to the host with its step write, or, when it
     *   declares its outputs with IOrdinalParticipant::getNativeOutputs(), the values of those attributes only;
     *   neither includes hidden attributes (named `_` or `usd-`), runtime multi-array values, the transform journal,
     *   or world matrices (`omni:fabric:worldMatrix`), even ones the participant writes itself: the host derives them
     *   from the local transforms it receives. Removing an attribute it sends fails the participant with
     *   StatusCode::eNotSupported, as no step write carries removals, and with declared outputs a removal of another
     *   attribute is not seen; a declared output name that is empty, contains `*`, or starts with `_` or `usd-` fails
     *   the participant. Prims it creates or removes are not created or
     *   removed on the host, and removing a prim it declares as an input fails it when the host holds a value for it,
     *   as that value then has no prim to go to. A joined simulation runs at most one native participant, and the
     *   stage stays open while it runs. Each seal of the stage writes the stage input record
     *   (isaacsim::usd::ovstage::WorldState::recordStageInputs()) from what the participant reports it wrote, as in
     *   the host's process, so renderers of the stage, such as a rendered sensor participant's, can tell which of
     *   their reads the writes since their last read can make incomplete. The inputs written from the host count as
     *   scene writes of the stage. While it runs, the stage has a run input
     *   (isaacsim::usd::ovstage::findRunInput()), its authoring functions throw std::logic_error, and
     *   attribute writes to it through a USD context fail, most with StatusCode::ePreconditionFailed and
     *   transform-operation (`xform:*`) attributes with StatusCode::eNotSupported: write to the host with write()
     *   instead. The run is the stage's one simulation: creating a local simulation over the stage meanwhile fails
     *   with StatusCode::ePreconditionFailed, and the participant fails its run with that status if a local
     *   simulation over the stage, even one not yet started, was not closed before the run.
     * - A view participant (isaacsim::common::interfaces::IViewParticipant), such as a Python PythonParticipant,
     *   runs on a worker of this process, with or without a stage: the simulation drives it over the participant
     *   route as the host binds its slot, which has no initialization activation, and any number may run. Its view
     *   reads the host's input of each activation, and what it writes goes to the host with the step write that ends
     *   the activation, as that activation's output. As in the host's process, the view carries stage input and
     *   output only and serves no engine data, apart from some body fields: use the process's own context for the
     *   engine. Unlike in the host's process:
     *   1. it reads over the network, one round trip to the host per read, which waits without the Python interpreter
     *      lock;
     *   2. it has no timed reads, which fail with StatusCode::eNotSupported;
     *   3. it reads explicit prim paths only: a filter query fails with StatusCode::eNotSupported in read() and
     *      readAttributes(), and a prim named twice in readAttributes() fails with StatusCode::eInvalidArgument;
     *   4. it cannot read usd-path, clone prims, remove prims or use prim helpers that find prims through usd-path,
     *      which fail with StatusCode::eNotSupported;
     *   5. the host checks its writes only with the step write that ends its activation, after the activation returned,
     *      so for a write the host refuses, the participant's part fails with the host's status and the host's run
     *      fails with the host's message; the view itself refuses at the call, as on the host, a repeated column, a
     *      write at another time, a write between output-rate points, and untyped values of rank three or more that are
     *      not tuple arrays;
     *   6. its activations' epoch is always 0;
     *   7. it has no data access in initialize(), where reads and writes fail with StatusCode::ePreconditionFailed;
     *   8. onPublished() follows each activation once the host accepted its output, which may precede the output's
     *      publication;
     *   9. calls of the process's own context inside its activations are calls from outside the run, not activation
     *      input or output, and before finalize() they reach the local stage;
     *   10. through its view it reads no renderer frame publications, which a RenderProductSource reads; a camera
     *       sensor's outputs, which a SensorOutputSource reads, are attributes it reads like any other;
     *   11. once the host's run started, it takes part only in a host slot that never took part;
     *   12. it takes part until the joined simulation closes: a stage-free context's close() closes it, while closing a
     *       stage-backed context before finalize() closes only its stage and leaves the simulation open;
     *   13. the participants of one joined process initialize independently, with no order between them, so a
     *       dependency of one on another's initialization, as between a provider and its consumer, is not supported;
     *   14. a callback that fails with StatusCode::eStopped ends its part as the end of the run, not as its failure: it
     *       reports a failure of its own with another code.
     * - read() and write() read and write the host's simulation data, as the context does after finalize();
     *   getCurrentTime() reads the host's confirmed time, or reports 0 when it cannot, as once an Isaac Sim host's
     *   simulation closed its run.
     * - wait() waits until this process's participants see the host's run end. Closing or destroying the
     *   simulation ends their part in it, and the host's run does not wait for them: it fails, as it does on stop()
     *   unless the host accepts control. fail() reports their failure to the host, which fails its run. Both reach
     *   the host once a participant has passed its run barrier. After a failure, participants' calls return it, as in
     *   the host's process. A participant's close() cannot close the
     *   simulation it belongs to. If a native participant releases the last reference to the simulation on its
     *   worker, the worker closes the participant after the simulation is gone, and
     *   isaacsim::simulation::waitForPendingTeardowns() does not wait for it.
     * - Run control goes to the host when its server accepts control
     *   (isaacsim::server::simulation::SimulationServerConfig::acceptControl): play(), pause(), step(), stepTo(),
     *   stepToAsync(), runUntil() and stop() send the host's control participant commands, so a process without
     *   participants, or a stage, can drive the host's run; getState(), inspectTiming(), waitForRunChange() and wait()
     *   of such a process follow the host's run until it leaves the run: once it fails, stops or closes, they report
     *   its own state and outcome, a step or wait in progress returns it, and further commands and input writes are
     *   refused with its failure or StatusCode::ePreconditionFailed, without reaching the host; once its close() is
     *   admitted, every data call, command and stepToAsync() is refused with the run_retired detail, stop() and fail()
     *   do nothing, and getCurrentTime() reads 0. As a local simulation,
     *   it refuses run commands with StatusCode::ePreconditionFailed before create(). A step whose command the host has
     *   not taken within the join deadline fails with StatusCode::eTimeout. A host that does not accept control refuses
     *   them with StatusCode::eNotSupported, and wait() without participants then fails with
     *   StatusCode::ePreconditionFailed; getState() and inspectTiming() of a process without participants then report
     *   SimulationState::eUnspecified, with the host's current time, so waitUntilPaused() waits until its timeout. A
     * step reads the host's state, then sends its command, so with several controllers another one may start the run in
     * between. stop() asks the host to stop first, so destroying the simulation on a native participant's worker, which
     * stops it, ends a controllable host's run normally; stop() waits up to the deadline for the host to answer. A
     * failure the host reports carries its message, as StatusCode::eInternalError. play() resumes a running run as
     * well, as the reference's play does: it removes the target of a bounded run, where a local play() refuses a
     * running simulation. A stepToAsync() that has not completed waits on a thread of its own, which polls the host;
     * close() ends its wait and waits for it to finish its current host read, up to the deadline plus
     * RemoteContextConfig::pollInterval for a host that does not answer, and for its completion to return, so close the
     * simulation before the process exits; a completion that closes the simulation waits for no other completion. A
     * stepToAsync() whose process leaves the run as it starts runs its completion on the calling thread before
     * returning. Suspending participants is not supported.
     *
     * As in the host's process, call create() on the simulation before attaching participants.
     *
     * @return The simulation; it outlives the context while it is referenced.
     */
    std::shared_ptr<isaacsim::simulation::Simulation> getSimulation() const noexcept;

    /**
     * @copydoc interfaces::IData::read
     * @note In the simulation phase or stage-free, the read opts in to the host's context, which names the type of
     * values that keep a unit component axis (see the class). Untyped numbers of rank three travel as the tuple array
     * of their element type and last extent, such as `float2[]` for joint limits of shape `(prims, dofs, 2)`: `float`,
     * `int` and `half` with 2 to 4 components, and `double` with 2 to 4, 9 or 16. Other values the protocol cannot
     * carry, such as several arrays for one value (the raw contact data that RigidContact.get_raw_contact_data()
     * reads), values of rank four or more, and other widths, such as link transforms of 7 numbers, are absent, or
     * refused with StatusCode::eNotSupported when read from the running engine. A predicate or type selection lists its
     * prims first, then reads them by path, so during a run the two can come from different states.
     */
    interfaces::Result<interfaces::Values> read(const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /** @copydoc interfaces::IData::readColumns */
    interfaces::Result<interfaces::Values> readColumns(const interfaces::Query& paths,
                                                       std::string_view attribute,
                                                       const std::vector<int64_t>& columns,
                                                       std::optional<interfaces::Timestamp> time = std::nullopt) const override;

    /**
     * @copydoc interfaces::IData::readWithTimestamps
     * @note In the simulation phase or stage-free, values are laid out as read() lays them out. Before the host's
     * first start, a read without a time reads the initial world, whose values are stamped with time zero, as host code
     * stamps them; a read at a time fails with StatusCode::eOutOfRange, and `usd-path` has no publication times to
     * read.
     */
    interfaces::Result<interfaces::TimestampedValues> readWithTimestamps(
        const interfaces::Query& paths,
        std::string_view attribute,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;
    /**
     * @copydoc interfaces::IData::readAttributes
     * @note In the simulation phase or stage-free, this read opts in to the host's context, as
     * RemoteSimulationData::readAttributes() does: a host's SimulationServer answers the table the host's context
     * reads, in one call. A column carries the type its prims declare, and its rows are laid out as the host's context
     * lays them out (isaacsim::usd::ovstage::toStageLayout()). A column without a shared declaration keeps the
     * protocol's layout, so the rows of an untyped `uint64[]` column, and the dictionary ids of a USD `string[]` one,
     * which the host's OVStage stage stores in the layout of `uint64` values, arrive without the unit axis the host's
     * rows have, as do one-component rows of a column whose prims declare different types. A USD `string` arrives as
     * its `uint64` dictionary id without a type name; a string name Isaac's schemas declare is text, which a table
     * refuses. readBatch() reads this table.
     */
    interfaces::Result<interfaces::AttributeTable> readAttributes(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;
    /**
     * @copydoc interfaces::IData::readBatch
     * @note In the simulation phase or stage-free, the batch is checked as IData's default checks it, and a selection
     * it refuses fails the batch. The host's table is then read as readAttributes() reads it, at the batch's time, and
     * packed. When the host declines the table:
     * - a refusal that allows the scalar fallback (common::interfaces::details::allowsScalarFallback()), such as host
     *   code's batch gives before the first start or while paused, goes to the caller, which then reads each column;
     * - any other refusal with StatusCode::eNotSupported, such as of text, of poses and masses the host's context
     *   derives, of engine data the run does not publish, or of values the protocol cannot carry, is recovered from:
     *   each column is read from the host's context, also from a companion, at the batch's time, and the first
     *   column's failure is the batch's;
     * - a refusal with StatusCode::eInvalidArgument and no details, as the host's table reports an absent prim or value
     *   without naming it, is the batch's, unless a column read from the host names the absence, which is then the
     *   batch's (common::interfaces::details::isAbsent(), with the path, and a missing prim reported as a missing
     *   value, as read() reports it);
     * - any other refusal, and a failure of the packing, such as rows of different shapes, is the batch's.
     *
     * Read at a time, every column reads that sealed state, and a column can fail with StatusCode::eOutOfRange once
     * the host no longer keeps it. Read without a time, the batch is not one state, an exception to IData's contract:
     * while the host's run is paused, the host's table reads its columns live and not atomically, so a write while
     * they are read can show in one column and not the other; and a batch recovered column by column reads its columns
     * one after another, at a held activation from its one state, though another client's write can land between
     * them, while paused live, and in a free run from different steps. No wire form reads the published state of one
     * step with the values the host derives, so the recovered columns are not pinned to one step.
     *
     * Two exclusions hold the values that single reads of each attribute give where host code's batch declines, in the
     * layout the next paragraph describes: before the first start or while paused, a batch of stage attributes, which
     * host code declines to the scalar fallback and the host's table serves, or which is recovered column by column, as
     * for text; and during a run, a batch with engine data the run does not publish, such as a simulated body's masses,
     * which host code refuses with `simulation_running`.
     *
     * A batch that the host's table serves packs the rows of that table as this context reads it (readAttributes()), so
     * each column has those rows' layout with a leading path axis, which can differ from what read() gives, another
     * exception to IData's contract: those rows hold a value per prim as one element, and an untyped array without the
     * unit axis that the host's rows have. An engine value per prim, such as `rigid-body:disable-simulations`, reads
     * `(prims, 1)` where read() gives `(prims,)`, and so does a `uint64` value, or a USD `string` as its dictionary id,
     * during a run or at a time. Before the first start, or while paused without a time, an untyped `uint64[]` column,
     * and the dictionary ids of a `string[]` one, read `(prims, elements)` where read() gives `(prims, elements, 1)`.
     * Columns of a declared type keep read()'s layout, as do batches recovered column by column. Read such an attribute
     * with read() where its layout matters.
     */
    interfaces::Result<std::vector<interfaces::Values>> readBatch(
        const interfaces::Query& paths,
        const std::vector<std::string>& attributes,
        std::optional<interfaces::Timestamp> time = std::nullopt) const override;
    /**
     * @copydoc interfaces::IData::write
     * @note A write at a time is refused with StatusCode::eInvalidArgument before anything is sent or applied, in
     * either phase: the context has no participant identity, so it sets no simulation time.
     * The write goes as given, apart from the schema type naming of the class description: a host's context
     * takes computed fields, such as poses, masses and articulation properties, as it takes host code's write. Untyped
     * numbers of rank three travel as the tuple array that decodes to their shape and dtype, such as `float2[]`, and
     * other untyped values of rank three or more fail with StatusCode::eInvalidArgument, unless the host stores a type
     * that keeps their shape.
     */
    interfaces::Result<void> write(const interfaces::Query& paths,
                                   std::string_view attribute,
                                   interfaces::Values values,
                                   std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /**
     * @copydoc interfaces::IData::writeBatch
     * @note A batch at a time is refused with StatusCode::eInvalidArgument before anything is sent or applied, as
     * write() refuses one. The writes go as write() sends them, in one request that the host takes or refuses whole,
     * also from a companion; in the authoring phase they go to this process's stage. Columns are named with the
     * declared and stored types of the class description. Before the first start, a column that does not hold one row
     * per prim, other than one row the client writes to every prim, is refused with StatusCode::eInvalidArgument, as
     * the protocol cannot carry it, where host code's batch is refused with the scalar-fallback detail if every
     * selected prim has the attribute, with StatusCode::eNotFound if only some have it, and with
     * StatusCode::eInvalidArgument too if none has it.
     */
    interfaces::Result<void> writeBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                        std::optional<interfaces::Timestamp> time = std::nullopt) override;

    /** @copydoc interfaces::IStage::create */
    interfaces::Result<void> create() override;
    /** @copydoc interfaces::IStage::create */
    interfaces::Result<void> create(const interfaces::StageSource& source) override;
    /** @copydoc interfaces::IStage::save */
    interfaces::Result<void> save() const override;
    /** @copydoc interfaces::IStage::save */
    interfaces::Result<void> save(const interfaces::StageSink& sink) const override;
    /** @copydoc interfaces::IStage::addReferenceToStage */
    interfaces::Result<void> addReferenceToStage(std::string_view usdPath,
                                                 const interfaces::Query& paths,
                                                 std::string_view typeName) override;
    /** @copydoc interfaces::IStage::setParameter */
    interfaces::Result<void> setParameter(std::string_view provider,
                                          std::string_view name,
                                          interfaces::Parameter value) override;
    /** @copydoc interfaces::IStage::getParameter */
    interfaces::Result<interfaces::Parameter> getParameter(std::string_view provider,
                                                           std::string_view name) const override;

    /** @copydoc interfaces::IPrim::getSchemaAttributes */
    interfaces::Result<std::vector<interfaces::SchemaAttribute>> getSchemaAttributes(
        const std::string& typeName, const std::vector<std::string>& appliedSchemas) const override;
    /** @copydoc interfaces::IPrim::canApplyApiSchema */
    interfaces::Result<bool> canApplyApiSchema(const std::string& typeName, const std::string& apiSchema) const override;
    /** @copydoc interfaces::IPrim::getVariantSets */
    interfaces::Result<std::vector<interfaces::VariantSets>> getVariantSets(const interfaces::Query& paths) const override;
    /** @copydoc interfaces::IPrim::getVariantSelection */
    interfaces::Result<std::vector<interfaces::VariantSelection>> getVariantSelection(
        const interfaces::Query& paths) const override;
    /** @copydoc interfaces::IPrim::setVariantSelection */
    interfaces::Result<void> setVariantSelection(const interfaces::Query& paths,
                                                 const interfaces::VariantSelection& variants) override;
    /** @copydoc interfaces::IPrim::applyApi */
    interfaces::Result<std::vector<bool>> applyApi(const interfaces::Query& paths,
                                                   std::string_view schemaType,
                                                   std::optional<std::string_view> instanceName = std::nullopt) override;
    /** @copydoc interfaces::IPrim::removeApi */
    interfaces::Result<std::vector<bool>> removeApi(const interfaces::Query& paths,
                                                    std::string_view schemaType,
                                                    std::optional<std::string_view> instanceName = std::nullopt) override;
    /**
     * @brief Check whether each selected prim is, or derives from, a schema type.
     * @param[in] paths Prims to inspect. Explicit paths preserve order and duplicates.
     * @param[in] schemaType Schema type name.
     * @return One flag per selected prim, or the provider's error. With no local stage, returns
     * StatusCode::eNotSupported if the host does not support the prim type hierarchy filter,
     * StatusCode::eInvalidArgument for a malformed path, or StatusCode::eNotFound for an explicit path the host
     * omits from World State, such as an over.
     * @details Stage-free inspection resolves paths and checks their types in separate reads. For consistent
     * results, keep the host's prim structure and any values used in the selection predicates stable for the call.
     */
    interfaces::Result<std::vector<bool>> isA(const interfaces::Query& paths, std::string_view schemaType) const override;
    /** @copydoc interfaces::IPrim::hasApi */
    interfaces::Result<std::vector<bool>> hasApi(const interfaces::Query& paths,
                                                 std::string_view schemaType,
                                                 std::optional<std::string_view> instanceName = std::nullopt) const override;
    /** @copydoc interfaces::IPrim::definePrim */
    interfaces::Result<void> definePrim(const interfaces::Query& paths, std::string_view typeName) override;
    /** @copydoc interfaces::IPrim::clonePrim */
    interfaces::Result<void> clonePrim(std::string_view source, const std::vector<std::string>& targets) override;
    /** @copydoc interfaces::IPrim::removePrim */
    interfaces::Result<void> removePrim(const interfaces::Query& paths) override;
    /** @copydoc interfaces::IPrim::movePrim */
    interfaces::Result<void> movePrim(std::string_view from, std::string_view to) override;
    /** @copydoc interfaces::IPrim::createPrimAttribute */
    interfaces::Result<void> createPrimAttribute(const interfaces::Query& paths,
                                                 std::string_view attribute,
                                                 std::string_view typeName) override;
    /** @copydoc interfaces::IPrim::removePrimAttribute */
    interfaces::Result<void> removePrimAttribute(const interfaces::Query& paths, std::string_view attribute) override;
    /** @copydoc interfaces::IPrim::getPrimAttributeConnections */
    interfaces::Result<std::vector<interfaces::AttributeConnections>> getPrimAttributeConnections(
        const interfaces::Query& paths, std::string_view attribute) const override;
    /** @copydoc interfaces::IPrim::setPrimAttributeConnections */
    interfaces::Result<void> setPrimAttributeConnections(const interfaces::Query& paths,
                                                         std::string_view attribute,
                                                         const std::vector<interfaces::AttributeConnections>& sources) override;
    /** @copydoc interfaces::IPrim::getPrimRelationshipTargets */
    interfaces::Result<std::vector<std::vector<std::string>>> getPrimRelationshipTargets(
        const interfaces::Query& paths, std::string_view relationship) const override;
    /** @copydoc interfaces::IPrim::setPrimRelationshipTargets */
    interfaces::Result<void> setPrimRelationshipTargets(const interfaces::Query& paths,
                                                        std::string_view relationship,
                                                        const std::vector<std::vector<std::string>>& targets) override;
    /** @copydoc interfaces::IPrim::getPrimPropertyMetadata */
    interfaces::Result<interfaces::Values> getPrimPropertyMetadata(const interfaces::Query& paths,
                                                                   std::string_view property,
                                                                   std::string_view key) const override;
    /** @copydoc interfaces::IPrim::setPrimPropertyMetadata */
    interfaces::Result<void> setPrimPropertyMetadata(const interfaces::Query& paths,
                                                     std::string_view property,
                                                     std::string_view key,
                                                     const interfaces::Values& values) override;

private:
    /** @brief Read the host's values of one attribute as its context reads them, in the layout it gives them. */
    interfaces::Result<interfaces::TimestampedValues> _readHost(const interfaces::Query& paths,
                                                                std::string_view attribute,
                                                                std::optional<interfaces::Timestamp> time,
                                                                bool timestamped) const;
    // The factory is documented as a free function; Doxygen would also list it here, under a label exhale cannot link.
    /// @cond INTERNAL
    friend ISAACSIM_CONTEXT_REMOTE_API interfaces::Result<std::shared_ptr<RemoteContext>> makeRemoteContext(
        RemoteContextConfig config);
    friend ISAACSIM_CONTEXT_REMOTE_API interfaces::Result<std::shared_ptr<RemoteContext>> makeRemoteContext(
        RemoteContextConfig config, int64_t stageId, isaacsim::context::usd::Backend backend);
    /// @endcond

    class Impl;
    explicit RemoteContext(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Constructs a context, without a stage, that joins a simulation another process hosts.
 *
 * @param[in] config The simulation to join.
 * @return The stage-free context if configured, otherwise a context in the authoring phase. Call create() before
 * authoring. StatusCode::eInvalidArgument for stage-free mode with synced inputs, a null connection, an empty
 * simulation identifier, a deadline or poll interval that is not positive, an access token
 * that is not 32 bytes, or an input of RemoteContextConfig::syncedInputs without prims, with a path that is not
 * absolute, or with an attribute that is empty, contains `*`, or starts with `_` or `usd-`; StatusCode::eNotSupported
 * for a connection that lacks a capability the protocol needs.
 */
ISAACSIM_CONTEXT_REMOTE_API interfaces::Result<std::shared_ptr<RemoteContext>> makeRemoteContext(RemoteContextConfig config);

/**
 * @brief Constructs a context over an open stage that the caller keeps owning, which joins a simulation another
 * process hosts.
 * @details As isaacsim::context::local::makeLocalContext(int64_t, isaacsim::context::usd::Backend): an
 * OpenUSD stage starts the authoring phase, an OVStage stage the simulation phase, and the context only detaches the
 * stage. Keep it open while the context and the simulation's native participants use it.
 *
 * @param[in] config The simulation to join.
 * @param[in] stageId Identifier of an open stage of @p backend.
 * @param[in] backend USD runtime that opened the stage.
 * @return The context, StatusCode::eInvalidArgument for invalid settings or stage-free mode, or for an OVStage stage
 * outside the simulation stage convention, StatusCode::eNotSupported if the connection lacks a required capability, or
 * StatusCode::eNotFound if no open stage of @p backend has the identifier.
 */
ISAACSIM_CONTEXT_REMOTE_API interfaces::Result<std::shared_ptr<RemoteContext>> makeRemoteContext(
    RemoteContextConfig config, int64_t stageId, isaacsim::context::usd::Backend backend);

} // namespace remote
} // namespace context
} // namespace isaacsim
