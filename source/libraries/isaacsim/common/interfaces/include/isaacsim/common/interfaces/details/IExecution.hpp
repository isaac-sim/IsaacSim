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

#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/**
 * @brief Per-call controls of an endpoint call that may wait.
 */
struct ExecutionCallContext
{
    /**
     * @brief Absolute end of the call's wait budget, or the maximum time point for none.
     */
    std::chrono::steady_clock::time_point deadline{ std::chrono::steady_clock::time_point::max() };
};

/**
 * @brief One attribute column of a step write's payload.
 */
struct StagedColumn
{
    /**
     * @brief Prims written.
     */
    std::vector<std::string> paths;

    /**
     * @brief Attribute name.
     */
    std::string attribute;

    /**
     * @brief Values, one row per prim.
     */
    Values values;

    /**
     * @brief Output time, which must be the activation's own time on the participant's timeline, or no value.
     */
    std::optional<Timestamp> time;
};

/**
 * @brief The step write of one activation: the time progression that ends it.
 * @details The outputs of the activation are staged before it with IExecutionEndpoint::stageWrite() and
 * IExecutionEndpoint::stageStructure(), or carried in its payload; the step write publishes them with the
 * activation, atomically.
 */
struct StepWrite
{
    /**
     * @brief The next activation on the participant's timeline: for a fixed-rate participant its exact time, for a
     * reactive participant the time by which it activates without producer output. No value for none.
     */
    std::optional<Timestamp> deadline;

    /**
     * @brief The participant's new minimum output latency, applied from the next activation, or no value to keep it.
     */
    std::optional<Duration> latencyMin;

    /**
     * @brief Outputs staged with the step write, as stageWrite() stages them, only if the step write is accepted:
     * a rejected step write stages none of them, so a corrected attempt can carry them again.
     */
    std::vector<StagedColumn> payload;
};

/**
 * @brief How a wait for an activation ended.
 */
enum class ActivationOutcome
{
    /**
     * @brief An activation is open at ActivationReply::time.
     */
    eActivation,

    /**
     * @brief The run stopped normally; no activation follows.
     */
    eStopped,

    /**
     * @brief The call's wait budget ended first. The caller waits again.
     */
    eNotReady,
};

/**
 * @brief Reply of one wait for an activation.
 */
struct ActivationReply
{
    /**
     * @brief How the wait ended.
     */
    ActivationOutcome outcome{ ActivationOutcome::eNotReady };

    /**
     * @brief Time of the activation on the participant's timeline; meaningful for ActivationOutcome::eActivation.
     */
    Timestamp time{ 0 };

    /**
     * @brief Timeline epoch of the activation, which counts the participant's timeline moves, and for a reactive
     * participant, those of the participants that trigger it, directly or through other reactive participants.
     */
    uint64_t epoch{ 0 };
};

/**
 * @brief Status detail, set to true, that marks an endpoint call's failure as the retained failure of the run.
 */
constexpr std::string_view g_kRunFailedDetail = "runFailed";

/**
 * @brief What an execution knows of one participant's place in the run, as the progression protocol stages it.
 */
struct EndpointBinding
{
    /**
     * @brief Unique participant identity.
     */
    std::string identity;

    /**
     * @brief Pipeline position: the participant's position within each time step.
     */
    uint32_t position{ 0 };

    /**
     * @brief True if the participant activates on producer output instead of at a fixed rate.
     */
    bool reactive{ false };

    /**
     * @brief Identities of the producers that trigger a reactive participant.
     */
    std::vector<std::string> producers;

    /**
     * @brief Activation rate of a fixed-rate participant, once known.
     */
    std::optional<RationalRate> rate;

    /**
     * @brief Minimum output latency of the participant.
     */
    Duration latencyMin{ 0 };

    /**
     * @brief Ordinal of the participant's initialization activation, for a participant that has one, once
     * IExecutionEndpoint::open() succeeded; no value otherwise.
     */
    std::optional<int64_t> initializationOrdinal;

    /** @brief Optional output grid assigned by the host. */
    std::optional<RationalRate> outputRate = std::nullopt;
};

/**
 * @class IExecutionEndpoint
 * @brief One participant's access to the execution that schedules it, following the OV Sim progression endpoint.
 * @details A participant's step is two calls: its step write(), which ends the open activation, publishes the outputs
 * staged during it, and requests the next one; then waitForActivation(), which waits for that activation to open. The
 * first step write declares the participant's initial progress instead of ending an activation. A participant whose
 * binding has an EndpointBinding::initializationOrdinal starts with a wait instead: its first activation is its
 * initialization, at progression::g_kInitializationTimeNs, which its first step write ends. Reads and staged
 * outputs belong to the open activation.
 *
 * An endpoint does not keep its execution alive: once the execution is gone, calls fail with
 * StatusCode::ePreconditionFailed and the timeline accessors report zero. After close(), parked and later calls fail
 * with StatusCode::eUnavailable. Once the run has ended, open() and write() fail with StatusCode::eStopped after a
 * normal stop and with the retained failure after a failure, and waitForActivation() returns
 * ActivationOutcome::eStopped or the failure; a retained failure carries g_kRunFailedDetail set to true. Reads and
 * staging calls need an open activation, which an ended run has none of, so they fail with
 * StatusCode::ePreconditionFailed; open() tells why. participantFailed() has no run left to fail. Methods may be called
 * from any thread, but one participant steps from one thread at a time.
 */
class IExecutionEndpoint
{
public:
    virtual ~IExecutionEndpoint() = default;

    /**
     * @brief Open the endpoint: wait until the participant may take its first step.
     * @param[in] context Wait budget of the call.
     * @return True once open, false if the wait budget ended first, or the failure.
     */
    virtual Result<bool> open(const ExecutionCallContext& context) = 0;

    /**
     * @brief Stage one attribute written by the open activation or initialization.
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Output time, which must be the activation's own time on the participant's timeline, or no value.
     * @return Success, or the failure; StatusCode::ePreconditionFailed when no activation is open or the open
     * activation has no output time. An implementation that validates outputs only with the step write reports their
     * failures there.
     */
    virtual Result<void> stageWrite(const Query& paths,
                                    std::string_view attribute,
                                    const Values& values,
                                    std::optional<Timestamp> time) = 0;

    /**
     * @brief Stage a subtree clone or a prim removal for publication with the open activation's output.
     * @param[in] paths Absolute prim paths: the clone targets, or the prims to remove.
     * @param[in] source Absolute path of the subtree to clone, or empty to remove paths.
     * @return Success, or the failure; StatusCode::ePreconditionFailed for a valid edit when the open activation has
     * no output time, and StatusCode::eNotSupported from an implementation that does not edit prims.
     */
    virtual Result<void> stageStructure(const std::vector<std::string>& paths, const std::string& source) = 0;

    /**
     * @brief Send the step write: end the open activation, publish its staged outputs, and request the next one.
     * @details A step write that its own checks or its payload's reject, such as an invalid deadline or latency or a
     * repeated column, publishes nothing, stages none of its payload, and leaves the activation open. A failure after
     * the activation has ended, such as a resumed timeline that cannot be scheduled, is reported with the activation
     * already ended.
     * @param[in] step The time progression.
     * @param[in] context Wait budget of the call; an implementation that does not wait ignores it.
     * @return Success, or the failure; StatusCode::eInvalidArgument for a deadline that does not follow the open
     * activation or cannot be scheduled, StatusCode::eNotSupported for a latency the execution does not support, and
     * StatusCode::ePreconditionFailed when an earlier step write still waits for its activation, before an
     * initialization activation opens, when the step carries a payload on an activation without an output time, or
     * when the execution itself steps the participant, as for a participant it drives.
     */
    virtual Result<void> write(const StepWrite& step, const ExecutionCallContext& context) = 0;

    /**
     * @brief Wait for the activation that the last step write requested.
     * @details Waiting again while an activation is open returns that activation again.
     * @param[in] context Wait budget of the call.
     * @return The reply, or the failure; StatusCode::ePreconditionFailed before the first step write of a participant
     * without an initialization activation, or when the execution itself steps the participant.
     */
    virtual Result<ActivationReply> waitForActivation(const ExecutionCallContext& context) = 0;

    /**
     * @brief Read one attribute as seen by the open activation or initialization.
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The values, or the failure; StatusCode::ePreconditionFailed when no activation is open.
     */
    virtual Result<Values> read(const Query& paths, std::string_view attribute, std::optional<Timestamp> time) = 0;

    /**
     * @brief Read several numeric attributes together as seen by the open activation or initialization.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The table, whose time is on the participant's timeline, or the failure; StatusCode::eNotSupported from
     * the default implementation.
     */
    virtual Result<AttributeTable> readAttributes(const Query& /*paths*/,
                                                  const std::vector<std::string>& /*attributes*/,
                                                  std::optional<Timestamp> /*time*/)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Multi-attribute reads are unavailable", {} });
    }

    /**
     * @brief Get the time of the open or last activation on the participant's timeline.
     * @return The time in nanoseconds, or zero before the first activation and once the execution is gone.
     */
    virtual Timestamp getCurrentTime() const = 0;

    /**
     * @brief Get the publication time assigned to the current or most recent activation.
     * @details The default returns getCurrentTime(), for an implementation whose activations all publish.
     * @return Its local timestamp, or no value when the activation skips output.
     */
    virtual std::optional<Timestamp> getOutputTime() const
    {
        return getCurrentTime();
    }

    /**
     * @brief Get the participant's binding: its identity, position, activation mode, producers, rate and latency.
     * @return The binding, or the failure; StatusCode::ePreconditionFailed once the execution is gone, and
     * StatusCode::eUnavailable after close().
     */
    virtual Result<EndpointBinding> getBinding() const = 0;

    /**
     * @brief Get the timeline epoch of the open or last activation, which counts the participant's timeline moves, and
     * for a reactive participant, those of the participants that trigger it, directly or through other reactive
     * participants.
     * @return The epoch, or zero once the execution is gone.
     */
    virtual uint64_t getEpoch() const = 0;

    /**
     * @brief Report a permanent failure of the participant.
     * @details The execution decides what the failure means for the run; later calls of this endpoint fail.
     * @param[in] message Description of the failure.
     * @return Success, or the failure to report it.
     */
    virtual Result<void> participantFailed(std::string_view message) = 0;

    /**
     * @brief Close the endpoint: parked and later calls fail with StatusCode::eUnavailable. Idempotent.
     */
    virtual void close() noexcept = 0;
};

/**
 * @class IExecution
 * @brief Schedules the participants of one simulation and moves their data in and out of its world state.
 * @details A simulation forwards its control and attachment to an execution, and gives each participant's view an
 * IExecutionEndpoint of it. Implementations decide where participants run and how progress is agreed; their errors
 * follow ISimulation and ISimulationControl.
 *
 * Releasing the last reference must not join a thread that is running the release, so an owner releasing the
 * execution from a thread for which isOnExecutionThread() is true stops it and finishes teardown elsewhere.
 */
class IExecution
{
public:
    /**
     * @brief Function that wraps a participant's endpoint in the view passed to an IViewParticipant.
     */
    using ViewFactory = std::function<std::shared_ptr<ISimulationView>(std::shared_ptr<IExecutionEndpoint>)>;

    virtual ~IExecution() = default;

    /**
     * @brief Set the factory that creates the view passed to each IViewParticipant.
     * @param[in] factory Factory called with the participant's endpoint, outside any lock of the execution.
     * @return Success, or StatusCode::ePreconditionFailed once a participant is attached or execution has started.
     */
    virtual Result<void> setViewFactory(ViewFactory factory) = 0;

    /**
     * @brief Finish creation, moving from SimulationState::eCreated to SimulationState::ePaused.
     * @return Success, or the failure.
     */
    virtual Result<void> create() = 0;

    /**
     * @brief Attach an application participant that will bind a view.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] reactive True to activate on producer output, false to activate at a fixed rate.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] producers Identities of the producers that trigger a reactive participant; empty for a fixed-rate
     * one.
     * @param[in] initialization True to give the participant an initialization activation, at
     * progression::g_kInitializationTimeNs, before its first: its first wait for an activation, with no step write
     * before it, returns that one, and its first step write ends it and publishes its output before time zero.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success, or the failure.
     */
    virtual Result<void> attach(std::string identity,
                                bool reactive,
                                uint32_t position,
                                std::vector<std::string> producers,
                                bool initialization = false,
                                std::optional<RationalRate> outputRate = std::nullopt) = 0;

    /**
     * @brief Attach a participant that the execution drives itself.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] participant Participant to drive. Must not be null or attached already.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] reactive True to activate on producer output without querying the participant's cadence.
     * @param[in] producers Identities of the producers that trigger a reactive participant; empty for a fixed-rate
     * one.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success, or the failure; StatusCode::eInvalidArgument if participant is null.
     */
    virtual Result<void> attach(std::string identity,
                                std::shared_ptr<IParticipant> participant,
                                uint32_t position,
                                bool reactive,
                                std::vector<std::string> producers,
                                std::optional<RationalRate> outputRate = std::nullopt) = 0;

    /**
     * @brief Finish admitted work and remove a participant without ending the simulation.
     * @param[in] identity Identity of the participant to remove.
     * @return Success, or eNotSupported when the execution has no dynamic membership support.
     */
    virtual Result<void> removeParticipant(const std::string& /*identity*/)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Dynamic participant removal is not supported" });
    }

    /**
     * @brief Bind a view to an attached application participant.
     * @param[in] context Identity of the participant and its rate; the rate is given exactly for a fixed-rate
     * participant.
     * @return The participant's endpoint, or the failure.
     */
    virtual Result<std::shared_ptr<IExecutionEndpoint>> bind(const SimulationViewContext& context) = 0;

    /**
     * @brief Start continuous or bounded execution.
     * @param[in] duration Length of a bounded run in nanoseconds, or no value to run until stopped.
     * @return The absolute target time of a bounded run, no value for continuous execution, or the failure.
     */
    virtual Result<std::optional<Timestamp>> start(std::optional<Duration> duration) = 0;

    /**
     * @brief Start a bounded run to an absolute target.
     * @param[in] target Absolute target time in nanoseconds, later than the current time.
     * @return Success, or the failure.
     */
    virtual Result<void> startTo(Timestamp target) = 0;

    /**
     * @brief Start a bounded run to an absolute target and report its completion asynchronously.
     * @details A normal stop, or a pause() before the target, completes the wait with success. The completion may
     * run on the caller's thread before this returns, when the run already ended.
     * @param[in] target Absolute target time in nanoseconds, later than the current time.
     * @param[in] completion Function called once with the outcome. Must not be empty.
     * @return The wait handle, or the failure.
     */
    virtual Result<std::unique_ptr<IWaitHandle>> stepToAsync(Timestamp target,
                                                             std::function<void(Result<void>)> completion) = 0;

    /**
     * @brief Run until an absolute time, or until stopped: start a run while ePaused, or move the target of the run
     * in progress while eRunning.
     * @details A target earlier than the run can stop at is raised to the earliest time it can stop at. Bounded runs
     * waiting for a later target complete when the run pauses before it. Returns without waiting.
     * @param[in] target Absolute target time in nanoseconds, or no value to run until stopped.
     * @return The target the run stops at, no value for continuous execution, or the failure.
     */
    virtual Result<std::optional<Timestamp>> runUntil(std::optional<Timestamp> target) = 0;

    /**
     * @brief Pause the run in progress at the earliest time it can stop at; nothing while ePaused.
     * @details Returns without waiting; the state becomes ePaused once the run reaches that time and no activation is
     * open; until then it stays eRunning.
     * @return Success, or the failure.
     */
    virtual Result<void> pause() = 0;

    /**
     * @brief Wait until the run changes from an observation, as isRunChange() reports it, or a timeout passes.
     * @param[in] seen The observation the caller last saw.
     * @param[in] timeout Longest wait.
     * @return The current observation, changed or not once the timeout passed; or the failure to observe it.
     */
    virtual Result<SimulationTiming> waitForRunChange(const SimulationTiming& seen, Duration timeout) = 0;

    /**
     * @brief Wait for a bounded run to finish.
     * @param[in] target Absolute target time in nanoseconds, as returned by start().
     * @return Success once the target is reached, the run paused before it after runUntil() or pause() moved its
     * target, or the run stopped normally; or the retained failure.
     */
    virtual Result<void> waitForTarget(Timestamp target) = 0;

    /**
     * @brief Wait until the run has ended, after a normal stop or a failure.
     * @return Success after a normal stop, or the run's failure.
     */
    virtual Result<void> waitForEnd() = 0;

    /**
     * @brief Observe state, time, target, failure and the open input position together.
     * @return The observation.
     */
    virtual SimulationTiming inspectTiming() const = 0;

    /**
     * @brief Suspend a fixed-rate participant, holding its activations from the next one not yet admitted.
     * @param[in] identity Identity of an attached participant.
     * @return Success, or the failure.
     */
    virtual Result<void> suspend(const std::string& identity) = 0;

    /**
     * @brief Resume a suspended participant.
     * @param[in] identity Identity of an attached participant.
     * @return Success, or the failure.
     */
    virtual Result<void> resume(const std::string& identity) = 0;

    /**
     * @brief Report whether a participant is suspended.
     * @param[in] identity Identity of an attached participant.
     * @return True if suspended, or the failure.
     */
    virtual Result<bool> isSuspended(const std::string& identity) const = 0;

    /** @brief Stop the run normally and wake every waiting participant with a normal-stop result. */
    virtual void stop() = 0;

    /**
     * @brief Fail the run, keeping the error for waiting and subsequent callers.
     * @param[in] error Failure to retain.
     */
    virtual void fail(Status error) = 0;

    /**
     * @brief Stop, finish every participant's work, and close the participants the execution drives.
     * @param[in] retryFailed If true, participants whose earlier close failed are closed again.
     * @return Success, or the first failure; StatusCode::ePreconditionFailed, without stopping, when called from a
     * thread for which isOnExecutionThread() is true.
     */
    virtual Result<void> close(bool retryFailed) = 0;

    /**
     * @brief Get the lifecycle state.
     * @return The current state.
     */
    virtual SimulationState getState() const = 0;

    /**
     * @brief Get the confirmed simulation time.
     * @return The time in nanoseconds up to which every running participant has completed.
     */
    virtual Timestamp getCurrentTime() const = 0;

    /**
     * @brief Report whether the calling thread belongs to this execution: one of its workers, or a thread inside
     * close().
     * @details Such a thread cannot close the execution or release its last reference, since both wait for it.
     * @return True if the calling thread belongs to this execution.
     */
    virtual bool isOnExecutionThread() const = 0;
};

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
