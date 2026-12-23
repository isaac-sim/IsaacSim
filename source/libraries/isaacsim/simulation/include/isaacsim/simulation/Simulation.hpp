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

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulation.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/IRunBoundData.hpp>
#include <isaacsim/simulation/Export.h>
#include <isaacsim/simulation/SimulationView.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;

/** @brief Default running wall time each participant has to initialize and take its first step. */
constexpr interfaces::Duration g_kDefaultStartupTimeout = std::chrono::seconds(60);

/** @brief Default running wall time a participant has to complete one activation. */
constexpr interfaces::Duration g_kDefaultActivationTimeout = std::chrono::seconds(15);

/**
 * @brief Owner that coordinates the activations of locally attached participants and their data on an OVStage stage.
 * @details The simulation borrows an open OVStage stage, which the caller keeps open until the simulation is
 * closed. Participants exchange data through the stage: each activation reads its input and its writes are
 * published at its own (time, position) coordinate, in order. Author the stage before the first start; afterwards
 * the simulation has exclusive use of it until close(): authoring functions throw and closing the stage is refused.
 * Attribute values that an OVStage UsdContext over the stage writes meanwhile are input to the run
 * (usd::ovstage::IRunAccess::writeInput()); see usd::ovstage::findRunInput(). A stage has one simulation: from creation
 * until close() releases the stage once no native participant is attached, or destruction, no other simulation can be
 * created over it.
 *
 * Stage input record: by default each seal of the run writes the stage's input record
 * (usd::ovstage::WorldState::recordStageInputs()), from which renderers of the stage tell which of their reads the
 * run's writes since their last read can make incomplete. Native participants report what each output wrote
 * (isaacsim::common::ovstage::IOrdinalParticipant::lastOutputWrites()). Writer contract: during a run on an opted-in
 * stage every stage write goes through Isaac (WorldState, application publications, or native participants
 * inside activations that report their writes); raw native writes, scoped floor advances, non-default admission
 * policies and selective history on that stage are unsupported and may yield stale images.
 *
 * Lifecycle:
 * 1. create() moves the simulation to ePaused.
 * 2. Attach participants with attachParticipant() and bind a SimulationView for each application participant with
 *    bindView(). Fixed-rate controllers can also attach during execution. Views may bind afterwards, within the
 *    startup timeout for initial progress.
 * 3. play(), step(), or stepTo() starts execution and initializes participants on the first start. Application
 *    workers call SimulationView::step() in a loop; native participants run on host-owned workers.
 * 4. stop() ends execution. close() stops, joins the host workers, and closes native participants in reverse
 *    position order. Stopping and failure are terminal.
 *
 * Execution: activations run in timestamp then pipeline-position order. The stage keeps only the latest value of
 * each attribute, so an activation starts only after every output it could observe is published and every
 * earlier reader has finished. Workers run asynchronously to control calls. Virtual time is not
 * paced against wall-clock time. Startup and activation timeouts count only time spent eRunning; a timeout
 * fails the simulation with eTimeout.
 *
 * Threading: all methods may be called from any thread. Stopping wakes views blocked in
 * SimulationView::step() without waiting for application workers, so applications must join their workers
 * before releasing data those workers use. If the last reference to the owner is released on one of the
 * simulation's own workers, the run is stopped and teardown finishes on a separate thread; call
 * waitForPendingTeardowns() before process exit in that case, and before creating another simulation over the stage,
 * which such a teardown keeps until it finishes. If it is released on a thread inside a context call on the stage,
 * which close() would wait for, the run is stopped and the simulation closes on that thread when the call returns.
 * Destruction cannot report or retry a failed participant close; call close() to observe and retry failures.
 *
 * Data: the simulation has no data calls. Code outside the simulation reads and writes the stage's data through a
 * context over the stage, such as a LocalContext of isaacsim.context.local, and participants through their views.
 *
 * Errors: failed calls return an error status; only the constructors throw. Create a simulation with
 * makeSimulation(), which returns its errors instead. A failure of the run is retained and returned from later
 * control and view calls.
 */
class ISAACSIM_SIMULATION_API Simulation final : public interfaces::ISimulation,
                                                 public interfaces::ISimulationControl,
                                                 public interfaces::details::IRunBoundData
{
public:
    /**
     * @brief Construct a simulation in the eCreated state over an open OVStage stage.
     * @details Prefer makeSimulation(), which reports the same errors as a result.
     * @param[in] stageId Identifier of an open stage from isaacsim::usd::ovstage that follows the simulation stage
     * convention, such as a stage from isaacsim::usd::ovstage::createSimulationStage() or one that a USD context
     * created.
     * @param[in] startupTimeout Positive running wall time each participant has to initialize and take its first
     * step after the first start.
     * @param[in] activationTimeout Positive running wall time a participant has to complete one activation.
     * @throws isaacsim::common::interfaces::StatusError With eInvalidArgument if either timeout is not positive or the
     * stage is outside the simulation stage convention (isaacsim::usd::ovstage::checkSimulationStage()); with
     * ePreconditionFailed if another simulation over the stage has not been closed; or with the stage's error, such as
     * eInvalidArgument if the stage is not open.
     */
    explicit Simulation(int64_t stageId,
                        interfaces::Duration startupTimeout = g_kDefaultStartupTimeout,
                        interfaces::Duration activationTimeout = g_kDefaultActivationTimeout);
    /**
     * @overload
     * @brief Construct a simulation with control over stage input recording.
     * @param[in] stageId Identifier of an open stage that follows the simulation stage convention.
     * @param[in] startupTimeout Positive running wall time for participant initialization and the first step.
     * @param[in] activationTimeout Positive running wall time per participant activation.
     * @param[in] recordStageInputs Whether seals write the stage input record. Use false only for runs with no
     * viewport, external renderer, or rendered sensors: renderers of the stage stay correct without the record but
     * may read the complete stage for each frame. The setting lasts for the life of this simulation.
     * @throws isaacsim::common::interfaces::StatusError Under the same conditions as the default stage constructor.
     */
    Simulation(int64_t stageId,
               interfaces::Duration startupTimeout,
               interfaces::Duration activationTimeout,
               bool recordStageInputs);
    /**
     * @brief Construct a simulation that forwards control and attachment to an execution.
     * @details The simulation installs the view factory of the execution, so no participant may be attached to it
     * yet. Releasing the last reference to the execution on one of its own threads must be safe: the simulation
     * stops it there, but leaves its destruction to the execution's owners.
     * @param[in] execution Execution with no participants attached. Must not be null.
     * @throws isaacsim::common::interfaces::StatusError With eInvalidArgument if execution is null, or the error of an
     * execution that rejects the view factory.
     */
    explicit Simulation(std::shared_ptr<interfaces::details::IExecution> execution);
    /**
     * @brief Stop the simulation and join its workers, closing native participants.
     * @details If destroyed on one of the simulation's own workers, stops the run and leaves teardown to a
     * background thread. See waitForPendingTeardowns(). If destroyed on a thread inside a context call on the stage,
     * which close() would wait for, stops the run, logs a warning, and closes on that thread when the call returns.
     */
    ~Simulation() override;
    /** @brief A simulation is not copyable. */
    Simulation(const Simulation&) = delete;
    /** @brief A simulation is not copyable. */
    Simulation& operator=(const Simulation&) = delete;

    /**
     * @brief Move the simulation from eCreated to ePaused, ready for attachments, views, and execution.
     * @return Success, or ePreconditionFailed if the simulation was already created or has stopped or failed.
     */
    interfaces::Result<void> create() override;
    /**
     * @brief Remove a fixed-rate participant without stopping the simulation.
     * @details Waits for admitted work and its output to finish before releasing the participant's scheduling
     * obligations. Calls on its old endpoint then fail with eUnavailable. An identity cannot be reused in the
     * same simulation. Reactive participants, their producers, native ordinal engines, and initializing application
     * views cannot be removed. Initially attached host participants must finish initialization first. Do not call
     * from a participant callback.
     * @param[in] identity Identity of the participant to remove.
     * @return Success; eNotFound for an unknown identity; eNotSupported for an unsupported participant or
     * execution; ePreconditionFailed after termination, from a participant callback, or for an initially attached
     * participant that has not finished initialization; or a drain or cleanup error.
     */
    interfaces::Result<void> removeParticipant(const std::string& identity);
    /** @copydoc interfaces::ISimulationControl::inspectTiming */
    interfaces::Result<interfaces::SimulationTiming> inspectTiming() const override;
    /** @copydoc interfaces::ISimulationControl::stepTo */
    interfaces::Result<void> stepTo(interfaces::Timestamp target) override;
    /** @copydoc interfaces::ISimulationControl::stepToAsync */
    interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> stepToAsync(
        interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> completion) override;

    /** @copydoc interfaces::ISimulationControl::runUntil */
    interfaces::Result<std::optional<interfaces::Timestamp>> runUntil(std::optional<interfaces::Timestamp> target) override;

    /** @copydoc interfaces::ISimulationControl::pause */
    interfaces::Result<void> pause() override;
    /** @copydoc interfaces::ISimulationControl::waitForRunChange */
    interfaces::Result<interfaces::SimulationTiming> waitForRunChange(const interfaces::SimulationTiming& seen,
                                                                      interfaces::Duration timeout) override;
    /**
     * @brief Wait until the state is ePaused, sleeping on the run's changes as waitForRunChange() does.
     * @details Returns at once while paused, and otherwise at the first pause it observes. Changes that another thread
     * makes to the run without pausing it, such as runUntil(), are waited through, and so is a start from another
     * thread that comes before this wait observes the pause. Once paused no activation is open. A simulation joined
     * to another process's run follows that run's pause only without participants of its own, and only when the host
     * accepts control, as otherwise its state is unspecified and the wait lasts until its timeout; with participants,
     * the state follows its own participants. On a joined simulation, the first observation of the run is bounded by
     * the join deadline rather than the timeout. Waits through the blocking-wait hook of isaacsim.usd.ovstage, so a
     * caller holding the Python interpreter lock waits without it. Not from a participant callback or a participant's
     * close(), nor from the thread of a local application participant inside its open activation, nor from a thread
     * inside a context call over the stage, which the pause may wait for.
     * @param[in] timeout Longest wait; the largest duration waits without bound, and a negative one ends at once.
     * @return True once paused; false once the timeout passed, or the simulation stopped normally or was closed first;
     * the error that failed the simulation; ePreconditionFailed on a host worker thread, such as a participant
     * callback's, from a participant's close(), on the thread of a local application participant inside its open
     * activation, or on a thread that holds a context lease (isaacsim::usd::ovstage::IRunAccess::acquire()); or the
     * failure to observe the run.
     */
    interfaces::Result<bool> waitUntilPaused(interfaces::Duration timeout);

    /**
     * @brief Attach an application participant that will bind a view.
     * @details Attachment is possible after create(). After the first start, only fixed-rate participants without
     * initialization may be attached. The scheduler grows its ordering map for new positions. Bind a view for the
     * identity with bindView(). The new participant's local time starts at zero, mapped after existing
     * simulation progress.
     * Initial participants must have completed startup before adding another participant.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] reactive True to activate when a selected producer publishes, false to activate at a fixed rate.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2. Participants at lower positions
     * run before those at higher positions at the same time.
     * @param[in] triggerProducers Identities of the attached participants whose publications trigger a reactive
     * participant. Must be empty if reactive is false.
     * @param[in] initialization True to give the participant an initialization activation before its first, as
     * native participants have: it initializes in ascending position with them, reading the output of those before
     * it, and what it writes is published before time zero. Its view's first step() returns that activation, at
     * time -1, and its second step() the first ordinary one.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success; ePreconditionFailed before create(), before initial startup completes, or after termination;
     * eInvalidArgument for an invalid position, unschedulable future time, trigger producers on a fixed-rate
     * participant, an empty identity, or an output rate that is zero, has a period below one nanosecond, or has a
     * reduced numerator or denominator above INT64_MAX; or
     * eAlreadyExists if the position is occupied or the identity was used already; or eNotSupported for reactive
     * or initializing additions after the first start. An unknown trigger producer is reported at the first start.
     */
    interfaces::Result<void> attachParticipant(std::string identity,
                                               bool reactive,
                                               uint32_t position,
                                               std::vector<std::string> triggerProducers = {},
                                               bool initialization = false,
                                               std::optional<interfaces::RationalRate> outputRate = std::nullopt);
    /**
     * @brief Attach a fixed-rate participant that the host drives on its own worker.
     * @details The participant supplies its own cadence through getNextActivationTime(). At the first start,
     * native participants are initialized one at a time in ascending position, and no participant activates at
     * time zero until all have initialized. The host closes the participant in close(). A participant instance
     * may be attached to one simulation only. The participant must implement interfaces::IViewParticipant or
     * isaacsim::common::ovstage::IOrdinalParticipant. After the first start, only IViewParticipant is supported; the
     * scheduler grows its ordering map for new positions.
     * They initialize and execute after existing simulation progress, starting their own timeline at zero.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] participant Participant to drive. Must not be null.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success; eInvalidArgument if participant is null, the position is invalid, the identity is empty, or
     * the output rate is invalid as for the overload above; ePreconditionFailed if called before create() or after
     * termination; eNotSupported if the participant implements none of these capabilities, is a native ordinal
     * participant added after startup, or is a native ordinal participant given an output rate without
     * supportsOutputRate(); or eAlreadyExists if the position or participant instance is already attached, or the
     * identity was used already. Binding a view for this identity is rejected with eInvalidArgument.
     */
    interfaces::Result<void> attachParticipant(std::string identity,
                                               std::shared_ptr<interfaces::IParticipant> participant,
                                               uint32_t position,
                                               std::optional<interfaces::RationalRate> outputRate = std::nullopt);
    /**
     * @brief Attach a host-driven participant with fixed-rate or reactive scheduling.
     * @details Fixed-rate attachments query getNextActivationTime(). Reactive attachments activate at time zero,
     * then on publications from selected producers, without querying getNextActivationTime(). They require
     * interfaces::IViewParticipant, or an IOrdinalParticipant that opts in through
     * supportsReactiveActivation(). Initialization, publication, and close follow the same lifecycle as fixed-rate
     * attachments. Reactive participants cannot be suspended. A reactive participant positioned before a trigger
     * producer activates one nanosecond after that producer's publication. Binding an application view for this
     * identity is rejected.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] participant Participant to drive. Must not be null or attached already.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] reactive True to activate on producer publications, false to query the participant's cadence.
     * @param[in] triggerProducers Identities of producers that trigger this participant. Must be empty if
     * reactive is false. An unknown producer is reported at the first start.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success; eInvalidArgument for invalid attachment arguments, including an output rate that is invalid as
     * for the first overload; ePreconditionFailed if called before create() or after termination; eNotSupported if the
     * host cannot drive the participant in this mode, a reactive participant is added after startup, or a native
     * ordinal participant is given an output rate without supportsOutputRate(); or
     * eAlreadyExists if the position, identity, or participant instance is already attached.
     */
    interfaces::Result<void> attachParticipant(std::string identity,
                                               std::shared_ptr<interfaces::IParticipant> participant,
                                               uint32_t position,
                                               bool reactive,
                                               std::vector<std::string> triggerProducers = {},
                                               std::optional<interfaces::RationalRate> outputRate = std::nullopt);
    /**
     * @brief Reject producer lists supplied without an explicit reactive flag.
     * @param[in] identity Unused.
     * @param[in] participant Unused.
     * @param[in] position Unused.
     * @param[in] triggerProducers Unused.
     */
    interfaces::Result<void> attachParticipant(std::string identity,
                                               std::shared_ptr<interfaces::IParticipant> participant,
                                               uint32_t position,
                                               std::initializer_list<std::string> triggerProducers) = delete;
    /**
     * @brief Deleted overload that rejects raw participant pointers.
     * @details Without it a raw pointer would silently convert to the reactive flag of the view overload.
     * @tparam Pointee Type pointed to by the rejected argument.
     * @param[in] identity Unused.
     * @param[in] participant Unused.
     * @param[in] position Unused.
     * @param[in] triggerProducers Unused.
     */
    template <class Pointee>
    interfaces::Result<void> attachParticipant(std::string identity,
                                               Pointee* participant,
                                               uint32_t position,
                                               std::vector<std::string> triggerProducers = {}) = delete;
    /**
     * @brief Bind a view to an attached application participant.
     * @details Views may bind after create() while the simulation is nonterminal, including after play(). A view with a
     * rate is fixed-rate and its attachment must not be reactive; a view without a rate is reactive and its
     * attachment must be. Only zero output latency is supported: output is published at the activation's own time.
     * @param[in] context Identity of the attached participant, its rate as integer or fractional Hz, and its
     * output latency.
     * @return The view; eNotSupported if the latency is nonzero; eInvalidArgument for an invalid rate, a rate
     * that does not match the attachment's activation mode, or the identity of a native participant;
     * eNotFound if the identity is not attached; eAlreadyExists if it already has a view; or
     * ePreconditionFailed if called before create() or after termination.
     */
    interfaces::Result<std::shared_ptr<SimulationView>> bindView(const interfaces::SimulationViewContext& context);

    /**
     * @brief Bind an attached application participant whose view runs in another process.
     * @details As bindView(), but returns the participant's execution endpoint, which a host serves to the
     * participant's process, for example over the World State protocol's participant route; the remote view keeps
     * the participant's cadence. The endpoint does not keep the simulation alive.
     * @param[in] context Identity of the attached participant, its rate, and its output latency.
     * @return The endpoint, or the errors of bindView().
     */
    interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>> bindEndpoint(
        const interfaces::SimulationViewContext& context);

    /**
     * @brief Suspend a fixed-rate participant, holding its activations from the next one not yet admitted.
     * @details The other participants keep running and simulation time advances without it, as long as one of them
     * activates or a bounded step() sets a target; a continuous run in which every participant is suspended does not
     * advance. A suspended application participant's step() waits until it is resumed. Use it to pause part of a
     * simulation, such as physics, while the rest, such as rendering and user interface participants, keeps running.
     * @param[in] identity Identity of an attached participant.
     * @return Success; eNotFound for an unknown identity; eNotSupported for a reactive participant; or
     * ePreconditionFailed once the simulation is terminal.
     */
    interfaces::Result<void> suspendParticipant(const std::string& identity);

    /**
     * @brief Resume a suspended participant.
     * @details If simulation time advanced past the participant's next activation while it was suspended, its timeline
     * moves forward: the activation runs at the next coordinate not yet completed, its times stay continuous on its
     * own timeline, and its epoch increases. Its first activation after resuming reads every input published while
     * it was suspended. The epoch of each reactive participant that it triggers, directly or through other reactive
     * participants, increases too.
     * @param[in] identity Identity of an attached participant.
     * @return Success; eNotFound for an unknown identity; eNotSupported for a reactive participant;
     * eInvalidArgument if its next activation cannot be scheduled after completed progress; or ePreconditionFailed
     * once the simulation is terminal.
     */
    interfaces::Result<void> resumeParticipant(const std::string& identity);

    /**
     * @brief Report whether a participant is suspended.
     * @param[in] identity Identity of an attached participant.
     * @return True if suspended, or eNotFound for an unknown identity.
     */
    interfaces::Result<bool> isParticipantSuspended(const std::string& identity) const;

    /**
     * @brief Start or resume continuous execution and return without waiting for it to progress.
     * @details The first start establishes the protocol coordinate mapping and starts the native participants' workers.
     * Execution continues until stop(), failure, or close(). Like every start (step(), stepTo(), stepToAsync(),
     * runUntil()), it first waits for the context leases taken while nothing ran
     * (isaacsim::usd::ovstage::IRunAccess::acquire()), and lets no new one start meanwhile.
     * @return Success; ePreconditionFailed if the simulation is neither ePaused nor pausing, see pause(), or no
     * participant is attached, or on a thread that holds such a lease; eNotFound if a reactive trigger names an unknown
     * producer; eInvalidArgument if the pipeline ordering cannot be represented or staged input cannot be scheduled; a
     * stage failure at the first start; or the retained error if the simulation has failed.
     */
    interfaces::Result<void> play() override;
    /**
     * @brief Run for a bounded duration and wait until it completes.
     * @details Execution pauses at the target, which may lie between participants' activation times. The
     * first call establishes the protocol coordinate mapping, as for play(). If the simulation stops normally, or is
     * paused before the target, while waiting, the call succeeds at the time reached.
     * @param[in] duration Positive length of the run in nanoseconds of simulation time.
     * @return Success once the target is reached; eInvalidArgument if the duration is not positive, the target
     * overflows, or the target cannot be scheduled; the same errors as play() for a failed start; or the error that
     * failed the simulation.
     */
    interfaces::Result<void> step(interfaces::Duration duration) override;
    /**
     * @brief Stop execution normally and permanently.
     * @details Wakes every view blocked in SimulationView::step(), which then returns false, and wakes control
     * calls. Does not wait for application workers or native participants. A failure that occurred earlier is
     * kept. Safe to call from a participant callback and repeatedly.
     */
    void stop() override;
    /**
     * @brief Wait until the run has ended, whether stopped, failed or closed.
     * @details Over a remote execution, the run is the host's, and it ends for this process when its participants
     * see it end. Do not call it from a participant callback, which the end of the run waits for.
     * @return Success after a normal stop, or the error that failed the simulation.
     */
    interfaces::Result<void> wait();
    /**
     * @brief Fail the simulation permanently with an error.
     * @details If the simulation has already stopped or failed, it keeps the earlier outcome. The error is returned
     * from waiting and subsequent control and view calls.
     * @param[in] error Failure to retain.
     */
    void fail(interfaces::Status error) override;
    /**
     * @brief Stop, join host workers, and close native participants in reverse position order.
     * @details Every native participant whose initialize() was attempted is closed, even if initialization
     * failed. A participant that is closed is released by the host. A participant whose close fails keeps its
     * resources, the first such failure is returned, and the next call retries it. Once no native participant is
     * attached, the stage is released, so another simulation may be created over it. Application workers are not
     * joined; join them before releasing their data. It waits for the context calls over the stage that start before
     * it has joined its workers; one that starts later waits for close() to finish, and one from a participant's
     * close() is refused.
     * @return Success; the first participant close failure; or ePreconditionFailed if called from a native
     * participant callback, including its own close(), because it would join its own thread, or on a thread that holds
     * a context lease, which it would wait for. Call stop() there
     * instead, and do not release the last owner reference there.
     */
    interfaces::Result<void> close() override;
    /**
     * @brief Get the lifecycle state.
     * @return eCreated before create(), ePaused when idle or holding at a bounded target, eRunning while
     * executing, pausing included (see pause()), eCompleted after a normal stop, or eFailed after a failure.
     */
    interfaces::SimulationState getState() const override;
    /**
     * @brief Get the confirmed simulation time.
     * @return The time in nanoseconds up to which every activation of a participant that is not suspended has
     * completed. A suspended participant's pending activation may lie behind it.
     */
    interfaces::Timestamp getCurrentTime() const override;
    /**
     * @brief Get the run access this simulation registered for its stage (usd::ovstage::registerRunAccess()), which a
     * context over the stage routes its calls through (interfaces::details::IRunBoundData).
     * @return The access, owned, at the address of its usd::ovstage::IRunAccess; null once close() has begun, also when
     * a native participant then fails to close and the stage stays registered, or the simulation is destroyed inside a
     * context call on its stage, and for a simulation constructed over another execution, which registers none.
     */
    std::shared_ptr<const void> servedRun() const override;

    /**
     * @brief Get the stage this simulation registered its run access for (servedRun()).
     * @return The stage's identifier, also once close() has begun; -1 for a simulation constructed over another
     * execution, which registers none.
     */
    int64_t servedStageId() const override;

private:
    std::shared_ptr<interfaces::details::IExecution> m_execution;
};

/**
 * @brief Wait for teardowns that moved to background threads.
 * @details A teardown moves to a background thread when the last owner reference is released on one of the
 * simulation's own workers. Call this before process exit if a participant may release its owner, so that
 * participant close() and resource release finish before static destruction. Returns immediately when no such
 * teardown is outstanding. Covers all simulations created by this module.
 */
ISAACSIM_SIMULATION_API void waitForPendingTeardowns();

/**
 * @brief Create a simulation over an open OVStage stage.
 * @param[in] stageId Identifier of an open stage from isaacsim::usd::ovstage that follows the simulation stage
 * convention, such as a stage from isaacsim::usd::ovstage::createSimulationStage() or one that a USD context
 * created.
 * @param[in] startupTimeout Positive running wall time each participant has to initialize and take its first
 * step after the first start.
 * @param[in] activationTimeout Positive running wall time a participant has to complete one activation.
 * @return A new simulation in the eCreated state; eInvalidArgument if either timeout is not positive or the stage is
 * outside the simulation stage convention (isaacsim::usd::ovstage::checkSimulationStage(), which also logs the
 * refusal); ePreconditionFailed if another simulation over the stage has not been closed, including a
 * joined participant's simulation whose run uses the stage; or the stage's error, such as eInvalidArgument if the
 * stage is not open.
 */
ISAACSIM_SIMULATION_API interfaces::Result<std::shared_ptr<Simulation>> makeSimulation(
    int64_t stageId,
    interfaces::Duration startupTimeout = g_kDefaultStartupTimeout,
    interfaces::Duration activationTimeout = g_kDefaultActivationTimeout);

/**
 * @overload
 * @brief Create a simulation with control over stage input recording.
 * @param[in] stageId Identifier of an open stage that follows the simulation stage convention.
 * @param[in] startupTimeout Positive running wall time for participant initialization and the first step.
 * @param[in] activationTimeout Positive running wall time per participant activation.
 * @param[in] recordStageInputs Whether seals write the stage input record. Use false only for runs with no viewport,
 * external renderer, or rendered sensors: renderers of the stage stay correct without the record but may read the
 * complete stage for each frame. The setting lasts for the life of this simulation.
 * @return A new simulation in the eCreated state, or the same errors as the default overload.
 */
ISAACSIM_SIMULATION_API interfaces::Result<std::shared_ptr<Simulation>> makeSimulation(
    int64_t stageId, interfaces::Duration startupTimeout, interfaces::Duration activationTimeout, bool recordStageInputs);

/**
 * @brief Binds an attached participant whose view runs in another process, by its identity, for a server to serve,
 * as isaacsim::server::simulation::SimulationServerConfig::bindParticipant does.
 */
using EndpointBinder =
    std::function<interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>>(const std::string& identity)>;

/**
 * @brief Make a binder that binds every participant it is asked for with Simulation::bindEndpoint() at one rate.
 * @details The binder holds a reference to the simulation. It binds any attached participant a client names, so a host
 * that binds some participants in its own process, or whose remote participants run at different rates, writes its own
 * binder.
 * @param[in] simulation Simulation whose participants are bound. Must not be null.
 * @param[in] rate Exact rate of every participant bound, or no value to bind each one as reactive.
 * @return The binder, which returns the errors of bindEndpoint(), such as eNotFound for an identity that is not
 * attached; or eInvalidArgument if simulation is null.
 */
ISAACSIM_SIMULATION_API interfaces::Result<EndpointBinder> makeEndpointBinder(std::shared_ptr<Simulation> simulation,
                                                                              std::optional<interfaces::RationalRate> rate);

} // namespace simulation
} // namespace isaacsim
