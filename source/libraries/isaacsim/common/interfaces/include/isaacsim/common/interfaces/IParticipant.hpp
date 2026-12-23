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

#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <memory>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Simulation time assigned to one participant activation.
 */
struct ParticipantActivation
{
    /**
     * @brief Timestamp of this activation on the participant's timeline. It equals simulation time for an initial
     * participant until its first timeline move; a participant added during execution starts its own time at zero.
     */
    Timestamp time = 0;

    /**
     * @brief Time since this participant's preceding activation on its timeline; zero for its first activation.
     */
    Duration elapsed{ 0 };

    /**
     * @brief Number of times the participant's timeline moved forward on resumption. A change since the preceding
     * activation tells the participant that simulation time advanced without it, and that its input since that
     * activation covers the whole suspension. A reactive participant cannot be suspended; its epoch counts the timeline
     * moves of the participants that trigger it, directly or through other reactive participants. It may be nonzero at
     * the first activation, for a participant suspended before it, and may grow by more than one between activations.
     */
    uint64_t epoch = 0;

    /**
     * @brief False when this activation falls between the participant's scheduled outputs, so it must not publish.
     * @details Always true for a participant attached without an output rate.
     */
    bool publishesOutput = true;
};

/**
 * @class IParticipant
 * @brief Engine or adapter scheduled directly by an orchestration host.
 * @details The host owns the participant's pipeline position, startup ordering, and progress; the participant
 * owns its data and, for fixed-rate attachment, its cadence. Hosts supporting reactive attachment of view or
 * opted-in ordinal participants may schedule execution from producer publications without querying the cadence.
 * A participant also implements a capability through which the host drives it: IViewParticipant for data and prim
 * operations, or a fast path such as isaacsim::common::ovstage::IOrdinalParticipant on an OVStage stage. A host rejects
 * a participant whose capabilities it cannot drive when the participant is attached.
 *
 * Initialization, cadence queries, and execution run on one host-owned worker thread per participant, so an
 * implementation needs no internal synchronization for those calls. close() runs after that worker has joined, on
 * the thread that removes the participant, closes the owner, or releases its last reference. Every call must return in
 * bounded time: timeouts fail the run, but closing the owner still waits for a call in progress. Capability queries
 * such as IOrdinalParticipant::supportsReactiveActivation() run on the caller's thread at attachment, before
 * initialization; their results must remain stable for the participant's lifetime.
 *
 * Lifecycle: the participant is initialized once. Initially attached participants initialize before any participant's
 * time-zero activation, in ascending pipeline position. A host that supports attachment during execution initializes
 * later participants after existing progress. For fixed-rate attachment, getNextActivationTime() returns zero for the
 * first activation and a strictly later time after each activation. Reactive attachment starts at zero and follows
 * producer triggers. close() runs once initialization has been attempted, even if it failed, so partially acquired
 * resources can be released; if close() fails, the host keeps the participant and retries on the owner's next explicit
 * close, never from destruction. Any other failure fails the simulation, unless the run has already stopped, in which
 * case it is not reported. Initialization counts against the startup timeout from the start of the participant's own
 * turn, and execution against the activation timeout. Attach an instance to at most one host; the host releases it
 * after closing it.
 */
class IParticipant
{
public:
    /**
     * @brief Destroys the participant.
     */
    virtual ~IParticipant() = default;

    /**
     * @brief Requests the next activation: zero first, then strictly after the previous activation.
     * @details Hosts do not query this method when the participant is attached reactively.
     *
     * @return The time of the next activation on the participant's timeline, or the failure, which fails the
     * simulation.
     */
    virtual Result<Timestamp> getNextActivationTime() const = 0;

    /**
     * @brief Releases engine resources.
     *
     * @return Success, or the failure; a failure means the participant still holds its resources.
     */
    virtual Result<void> close() = 0;
};

/**
 * @class IViewParticipant
 * @brief Scheduled participant using activation-scoped data and prim operations through a view.
 * @details The host owns the worker and advances the view. execute() must return instead of calling step();
 * step() on this host-driven view returns ePreconditionFailed. onPublished() acknowledges successful output
 * publication independently of the next activation; in a process that joins a remote run, it follows the host's
 * acceptance of the output instead, which may precede publication (see RemoteContext::getSimulation() in
 * isaacsim.context.remote). Stop or failure can interrupt acknowledgement;
 * onStopped() must handle unacknowledged work. execute() and onPublished() must not block on external
 * requests: close() waits for the worker to return before releasing resources. onStopped() cancels queued work
 * when the worker exits, including after another participant or publication fails. Write the stage only through the
 * view: a host that reports publication times does not see a direct write to its stage, such as through a borrowed
 * stage handle, which may then report a time earlier than its write.
 */
class IViewParticipant : public IParticipant
{
public:
    /**
     * @brief Observes successful publication of the preceding activation before waiting for another activation.
     * @details Runs on the participant worker, outside the publication lock. It must not read or write activation
     * data. Acknowledges sealed activations, including empty ones, but not initialization; in a process that joins a
     * remote run, activations the host accepted, which it may seal later. Stop or failure may
     * interrupt acknowledgement; onStopped() must handle outstanding work. It must not block.
     * @return Success, or a failure that ends the run.
     */
    virtual Result<void> onPublished()
    {
        return {};
    }

    /**
     * @brief Cancels outstanding requests when the worker exits, before owner close.
     * @details Runs once on the worker after successful initialization. Must not block or access the view.
     * @return Success, or a failure reported by the owner's close() after the worker has joined.
     */
    virtual Result<void> onStopped()
    {
        return {};
    }

    /**
     * @brief Borrows the participant's view during initialization.
     * @param[in] view View retained until close; use its data operations only during initialization or execute.
     * @return Success or initialization failure.
     */
    virtual Result<void> initialize(std::shared_ptr<ISimulationView> view) = 0;

    /**
     * @brief Performs one scheduled activation and stages its output.
     * @param[in] activation Timing on this participant's timeline.
     * @return Whether work was performed, or a failure that ends the run.
     */
    virtual Result<bool> execute(const ParticipantActivation& activation) = 0;
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
