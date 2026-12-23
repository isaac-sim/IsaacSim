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

#include <isaacsim/common/exceptions/details/CallScope.hpp>
#include <isaacsim/common/interfaces/AttributeTable.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/interfaces/details/ProgressionSchema.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/simulation/details/ActivationWaits.hpp>
#include <isaacsim/simulation/details/DynamicPlacement.hpp>
#include <isaacsim/simulation/details/Endpoint.hpp>
#include <isaacsim/simulation/details/EndpointHandle.hpp>
#include <isaacsim/simulation/details/Errors.hpp>
#include <isaacsim/simulation/details/ExecutionControl.hpp>
#include <isaacsim/simulation/details/IWorldStore.hpp>
#include <isaacsim/simulation/details/InputQueue.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>
#include <isaacsim/simulation/details/ParticipantWorker.hpp>
#include <isaacsim/simulation/details/PublicationGate.hpp>
#include <isaacsim/simulation/details/ReactiveActivations.hpp>
#include <isaacsim/simulation/details/WriteAdmission.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;


/**
 * @brief Refuse input of a masked articulation field (interfaces::details::isMaskedArticulationField()), such as
 * `articulation:dof-positions:masked`, which is write-only: physics applies it, or a context converts it into the
 * attributes it changes, and no reader takes it from the published state. A context converts the fields it can before
 * handing input over, so the fields no context converts are refused.
 * @param[in] attribute Attribute name.
 * @return Success, or eInvalidArgument for a masked articulation field.
 */
inline interfaces::Result<void> refuseMaskedInput(std::string_view attribute)
{
    if (!interfaces::details::isMaskedArticulationField(attribute))
    {
        return {};
    }
    return makeError(interfaces::StatusCode::eInvalidArgument,
                     "'" + std::string(attribute) +
                         "' is a masked articulation field, which is write-only and has no stored form; write it to "
                         "physics, or write the whole field");
}

/**
 * @brief Schedules the activations of locally attached participants and publishes their output to a world store.
 * @details The IExecution of a single process; views forward to their participant through an EndpointHandle.
 * Participants are attached after create(). Fixed-rate application and IViewParticipant participants can also
 * join after the first start; storage ordering grows without changing earlier coordinates.
 * Each is either an application participant, which binds a view and calls step() from its own worker, or a native
 * participant driven by a host-owned worker. Every activation reads the store as of its input ordinal, the ordinal just
 * before its own (time, position) coordinate, and stages its writes; the writes are published at its output ordinal
 * once its activation completes.
 *
 * A dispatcher thread, started by create(), advances the store's write floor to the lowest ordinal that every
 * participant has promised not to read below or write at: an active participant promises its input ordinal, a
 * pending one the input ordinal of its next activation, and staged output keeps the floor below its ordinal.
 * Output is published, and sealed, once the floor reaches the ordinal just below it, and an activation is admitted
 * once the floor covers its input. Because every pending activation bounds the floor by its input, activations of
 * all participants run one at a time in (time, position) order. Native participants, and application participants
 * attached with an initialization activation, initialize in ascending position, each at a reserved ordinal before time
 * zero, and see the output of those initialized before them. An application participant's initialization activation
 * opens at its turn, at time -1, without a step write requesting it, and its first step write ends it.
 *
 * A native participant is driven through a capability it implements. When the store is an OVStage stage and the
 * participant implements isaacsim::common::ovstage::IOrdinalParticipant, it runs natively: it receives the stage and
 * its ordinals, writes the store directly under exclusive use instead of staging writes, and its reported output
 * triggers reactive consumers. Otherwise it must implement isaacsim::common::interfaces::IViewParticipant, which
 * receives a view from the view factory; a participant that the store cannot drive is rejected when attached.
 *
 * A fixed-rate participant can be suspended and resumed while the simulation runs. A suspended participant's pending
 * activation is held and bounds nothing, so the other participants keep running. Each participant has its own timeline:
 * the times its activations report and request, which equal simulation time until it is first resumed. On resumption,
 * if its pending activation lies behind sealed progress, its timeline moves forward so that the activation runs at the
 * earliest coordinate not yet sealed, and its epoch increases. Activation times and elapsed times are reported on the
 * participant's timeline, so they stay continuous across a suspension; publication and scheduling use simulation time.
 * A reactive participant cannot be suspended, but its trigger producers can. When a producer's timeline moves, the
 * epoch of each reactive participant it triggers, directly or through other reactive participants, increases. The
 * increase lands on the first activation triggered, directly or through other reactive participants, by the producer's
 * output after the move. If the producer or a reactive participant in between publishes nothing, the increase waits for
 * its next publication. Simulation time advances while a participant that is not suspended activates, or up to a
 * bounded run's target; a continuous run in which every participant is suspended does not advance.
 *
 * Failures, including participant timeouts and publication failures, are kept and returned from later calls.
 * Public methods may be called from any thread. close() joins every host worker and must be called from a thread
 * that is not one. Call close() before releasing the last reference: participant views briefly hold a
 * reference on host workers, and destruction on a host worker cannot join them.
 */
class LocalExecution final : public interfaces::details::IExecution,
                             public IEndpointHost,
                             public std::enable_shared_from_this<LocalExecution>
{
public:
    /**
     * @brief Construct the host without starting any thread; create() starts the dispatcher.
     * @details Construct it through std::make_shared or a std::shared_ptr, which participant views use.
     * @param[in] store World store that output is published to. Must not be null.
     * @param[in] startupTimeout Positive time each participant has to declare initial progress.
     * @param[in] activationTimeout Positive time a participant has to complete one activation.
     */
    LocalExecution(std::shared_ptr<IWorldStore> store,
                   interfaces::Duration startupTimeout,
                   interfaces::Duration activationTimeout)
        : m_store(std::move(store)),
          m_commands(std::make_shared<::isaacsim::usd::ovstage::details::RunCommands>()),
          m_control(
              startupTimeout,
              activationTimeout,
              [this]
              {
                  {
                      std::lock_guard<std::mutex> lock(m_mutex);
                      _changed();
                      for (const auto& endpoint : m_endpoints)
                      {
                          endpoint->changed.notify_all();
                      }
                      // A run that has ended keeps no activation open: a view thread waiting for its next step is
                      // no longer inside one. Its calls already in progress are counted (enterActivationCall()), so
                      // close() still waits for them.
                      _endActivationMarksLocked();
                  }
                  // The commands the run's end dropped are destroyed here, outside every lock.
                  (void)m_commands->releaseRetired();
              },
              [this] { m_commands->close(); })
    {
    }
    /**
     * @brief The run's command journal (usd::ovstage::IRunAccess::runCommands()), from its first start over a stage;
     * null before it.
     */
    std::shared_ptr<::isaacsim::usd::ovstage::details::RunCommands> runCommands() const
    {
        return m_commandsStarted.load(std::memory_order_acquire) ? m_commands : nullptr;
    }

    /** @brief Stop the run, join every worker, and close native participants. Close failures are not reported. */
    ~LocalExecution() override
    {
        // Destruction cannot report a failed participant close and does not retry one;
        // owners call close() to observe and retry failures.
        (void)close(false);
        // Probes borrow this object. Finish their callbacks while the control state is still alive. close() above
        // stopped the run normally, so every probe resolves with success or the retained failure. The error
        // terminal covers a probe that cannot resolve because close() was rejected on a host worker thread or from a
        // participant's close().
        if (m_controlWaits)
        {
            m_controlWaits->close(interfaces::Unexpected(interfaces::Status{
                                      interfaces::StatusCode::ePreconditionFailed,
                                      "The simulation was destroyed before the target was reached" }),
                                  true);
        }
    }

    /**
     * @brief Set the factory that creates the view passed to each IViewParticipant.
     * @param[in] factory Factory called with the participant's EndpointHandle.
     * @return Success, or ePreconditionFailed if a participant is already attached or execution has started.
     */
    interfaces::Result<void> setViewFactory(ViewFactory factory) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_prepared || !m_endpoints.empty())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "Configure views before attaching participants");
        }
        m_viewFactory = std::move(factory);
        return {};
    }

    /**
     * @brief Finish creation, moving to ePaused, and start the dispatcher thread.
     * @return Success, or ePreconditionFailed if creation already finished, the simulation is terminal, or the host is
     * not owned by a std::shared_ptr created from a LocalExecution pointer.
     */
    interfaces::Result<void> create() override
    {
        if (weak_from_this().expired())
        {
            // Endpoint handles and participant data reach the host through weak_from_this(), which a std::shared_ptr
            // only sets up when it adopts a LocalExecution pointer, not an IExecution one.
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "LocalExecution must be owned by a std::shared_ptr created from a LocalExecution pointer");
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        auto result = m_control.finishCreation();
        if (!result)
        {
            return result;
        }
        // Reserve first so registering the started thread cannot fail.
        m_hostThreads.reserve(m_hostThreads.size() + 1);
        m_worker = std::thread([this] { _run(); });
        m_hostThreads.push_back(m_worker.get_id());
        return {};
    }

    /**
     * @brief Retire a fixed-rate participant after finishing admitted work and its publication.
     * @details Blocks until admitted work finishes. The participant must not have reactive consumers. Identities
     * cannot be reused; its position may be reused. Host workers and the active participant cannot call this method.
     * @param[in] identity Identity of the participant to remove.
     * @return Success, eNotFound for an unknown identity, eNotSupported for unsupported participants, or
     * ePreconditionFailed on a host worker, self-removal, an initial participant whose startup is incomplete, or an
     * ended simulation. A run or cleanup failure is returned.
     */
    interfaces::Result<void> removeParticipant(const std::string& identity) override
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.removeParticipant");
        if (isOnHostWorker() || _isClosingOnThisThread())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Remove participants from an owner thread");
        }
        std::lock_guard<std::mutex> join(m_joinMutex);
        std::unique_lock<std::mutex> lock(m_mutex);
        const auto found = std::find_if(
            m_endpoints.begin(), m_endpoints.end(), [&](const auto& item) { return item->identity == identity; });
        if (found == m_endpoints.end())
        {
            return _unknownParticipant(identity);
        }
        auto endpoint = *found;
        auto removable = _checkRemovable(*endpoint);
        if (!removable)
        {
            return removable;
        }
        endpoint->removing = true;
        if (m_control.getState() != interfaces::SimulationState::eRunning)
        {
            _withdrawRemovedAdmissionsLocked();
        }
        endpoint->changed.notify_all();
        _changed();
        endpoint->changed.wait(lock,
                               [&]
                               {
                                   return m_control.getTerminalOutcome().has_value() ||
                                          (!endpoint->active && !endpoint->ready && endpoint->publication.empty() &&
                                           !endpoint->publishing && !endpoint->acknowledging &&
                                           (!endpoint->worker.joinable() || endpoint->workerExited));
                               });
        if (auto terminal = m_control.getTerminalOutcome())
        {
            return *terminal ? makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended") :
                               interfaces::Result<void>(interfaces::Unexpected(terminal->getError()));
        }
        auto detached = m_control.detach(identity);
        if (!detached)
        {
            return detached;
        }
        endpoint->pending = false;
        endpoint->retired = true;
        m_retiredEndpoints.push_back(endpoint);
        m_endpoints.erase(std::remove(m_endpoints.begin(), m_endpoints.end(), endpoint), m_endpoints.end());
        endpoint->changed.notify_all();
        _changed();
        auto worker = std::move(endpoint->worker);
        lock.unlock();
        return _retire(*endpoint, std::move(worker));
    }

    /**
     * @brief Attach an application participant that will bind a view.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] reactive True to activate on producer output, false to activate at a fixed rate.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] producers Identities of the producers that trigger a reactive participant. Must be empty if
     * reactive is false.
     * @param[in] initialization True to give the participant an initialization activation before its first, at
     * interfaces::details::progression::g_kInitializationTimeNs: it initializes in position order with the native
     * participants, and its first wait for an activation, which needs no step write before it, returns that one.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success; ePreconditionFailed before create(), after termination, or before existing startup completes;
     * eInvalidArgument for an invalid position, producers on a fixed-rate participant, an empty identity, or an
     * output rate that interfaces::details::progression::normalizeOutputRate() rejects; eNotSupported for a dynamic
     * reactive or initializing attachment; or eAlreadyExists if the position is occupied or the identity was used.
     * Pending dynamic registrations do not block existing participants.
     */
    interfaces::Result<void> attach(std::string identity,
                                    bool reactive,
                                    uint32_t position,
                                    std::vector<std::string> producers,
                                    bool initialization = false,
                                    std::optional<interfaces::RationalRate> outputRate = std::nullopt) override
    {
        auto endpoint = std::make_shared<Endpoint>();
        endpoint->identity = std::move(identity);
        endpoint->position = position;
        endpoint->reactive = reactive;
        endpoint->producers = std::move(producers);
        endpoint->initialization = initialization;
        return _add(std::move(endpoint), outputRate);
    }

    /**
     * @brief Attach a fixed-rate participant that the host drives on its own worker.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] participant Participant to drive. Must not be null or attached already.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @return The result of attaching the participant with fixed-rate scheduling and no trigger producers.
     */
    interfaces::Result<void> attach(std::string identity,
                                    std::shared_ptr<interfaces::IParticipant> participant,
                                    uint32_t position)
    {
        return attach(std::move(identity), std::move(participant), position, false, {});
    }

    /**
     * @brief Attach a participant that the host drives on its own worker.
     * @note Both scheduling arguments have no default so that a four-argument view attachment with an empty producer
     * list selects the application overload on every supported compiler.
     * @param[in] identity Unique nonempty participant identity.
     * @param[in] participant Participant to drive. Must not be null or attached already, and must implement
     * isaacsim::common::interfaces::IViewParticipant or, on an OVStage store,
     * isaacsim::common::ovstage::IOrdinalParticipant.
     * @param[in] position Unique pipeline position from 1 through UINT32_MAX - 2.
     * @param[in] reactive True to activate on producer output without querying the participant's cadence.
     * Participants implementing IOrdinalParticipant must opt in through supportsReactiveActivation().
     * @param[in] producers Identities of the producers that trigger a reactive participant. Must be empty if
     * reactive is false.
     * @param[in] outputRate Optional publication frequency in Hz. The first activation reaching each grid point may
     * publish at its own timestamp. Omit to allow output on every activation.
     * @return Success; eInvalidArgument if participant is null, the position is invalid, the identity is empty,
     * producers are set on a non-reactive participant, or normalizeOutputRate() rejects the output rate; eNotSupported
     * if the participant implements no capability this store can drive, its ordinal capability does not support
     * reactive attachment or the output rate, or it implements IViewParticipant and no view factory is set;
     * ePreconditionFailed before create(), after termination, or before existing startup completes; eInvalidArgument
     * if dynamic ordering cannot be represented; eNotSupported for dynamic reactive or ordinal-native attachments; or
     * eAlreadyExists if the position or participant instance is attached, or the identity was used.
     */
    interfaces::Result<void> attach(std::string identity,
                                    std::shared_ptr<interfaces::IParticipant> participant,
                                    uint32_t position,
                                    bool reactive,
                                    std::vector<std::string> producers,
                                    std::optional<interfaces::RationalRate> outputRate = std::nullopt) override
    {
        if (!participant)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Native participant is null");
        }
        auto* view = dynamic_cast<interfaces::IViewParticipant*>(participant.get());
        auto* native = getNativeCapability(*participant);
        if (!view && !native)
        {
            return makeError(interfaces::StatusCode::eNotSupported, "Participant has no supported execution capability");
        }
        // Keep eligibility independent of the store: ordinal-capable engines must opt in to reactive scheduling.
        if (reactive && native && !native->supportsReactiveActivation())
        {
            return makeError(
                interfaces::StatusCode::eNotSupported, "IOrdinalParticipant does not support reactive attachment");
        }
        if (outputRate && native && !native->supportsOutputRate())
        {
            return makeError(
                interfaces::StatusCode::eNotSupported, "Ordinal participant does not support an output rate");
        }
        if (!isDrivable(view, native, m_store->getNativeStage().has_value()))
        {
            return makeError(interfaces::StatusCode::eNotSupported,
                             "Participant implements only IOrdinalParticipant, which needs an OVStage store");
        }
        auto endpoint = std::make_shared<Endpoint>();
        endpoint->identity = std::move(identity);
        endpoint->position = position;
        endpoint->reactive = reactive;
        endpoint->producers = std::move(producers);
        endpoint->participant = std::move(participant);
        endpoint->view = view;
        if (native)
        {
            // Asked here, outside the host mutex, which the start that applies the population holds.
            try
            {
                endpoint->population = native->getStagePopulation();
            }
            catch (const std::exception& exception)
            {
                return makeError(
                    interfaces::StatusCode::eInternalError,
                    "Participant '" + endpoint->identity + "' threw naming its stage population: " + exception.what());
            }
        }
        // A native participant is driven by its host worker, so it never binds a view.
        endpoint->bound = true;
        return _add(std::move(endpoint), outputRate);
    }

    /**
     * @brief Bind a view to an attached application participant.
     * @param[in] context Identity of the participant and its rate; the rate must be given exactly when the
     * participant is not reactive.
     * @return The participant's endpoint; ePreconditionFailed if the simulation is terminal or has not been created;
     * eNotFound if the identity is not attached; eInvalidArgument if it is a native participant or the rate does
     * not match the activation mode; or eAlreadyExists if a view is already bound.
     */
    interfaces::Result<std::shared_ptr<Endpoint>> bindEndpoint(const interfaces::SimulationViewContext& context)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_control.getTerminalOutcome() || m_control.getState() == interfaces::SimulationState::eCreated)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Bind views on a nonterminal simulation");
        }
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->removing || endpoint->identity != context.identity)
            {
                continue;
            }
            if (endpoint->participant)
            {
                return makeError(
                    interfaces::StatusCode::eInvalidArgument, "A native participant has no application view");
            }
            if (endpoint->bound)
            {
                return makeError(interfaces::StatusCode::eAlreadyExists, "Participant already has a view");
            }
            if (endpoint->reactive == static_cast<bool>(context.rate))
            {
                return makeError(
                    interfaces::StatusCode::eInvalidArgument, "View rate must match the attachment's activation mode");
            }
            endpoint->bound = true;
            endpoint->rate = context.rate;
            return endpoint;
        }
        return _unknownParticipant(context.identity);
    }

    /**
     * @brief Bind a view to an attached application participant, for the participant's view to forward to.
     * @param[in] context Identity of the participant and its rate.
     * @return An EndpointHandle of the participant's endpoint, or the errors of bindEndpoint().
     */
    interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>> bind(
        const interfaces::SimulationViewContext& context) override
    {
        auto endpoint = bindEndpoint(context);
        if (!endpoint)
        {
            return interfaces::Unexpected(endpoint.getError());
        }
        return std::shared_ptr<interfaces::details::IExecutionEndpoint>(
            std::make_shared<EndpointHandle>(weak_from_this(), endpoint.getValue()));
    }

    /**
     * @brief Start continuous or bounded execution.
     * @details The first successful call establishes initial ordering, takes exclusive use of the store, reserves an
     * initialization ordinal per native participant and per application participant with an initialization
     * activation, and starts the native participant workers. A start rejected
     * for its state, duration, target, configuration or staged input does not take exclusive use; one that a
     * concurrent stop or failure ends while it starts may keep it. Returns without waiting for the run to progress.
     * @param[in] duration Length of a bounded run in nanoseconds, or an empty optional to run until stopped.
     * @return The absolute target time of a bounded run, or an empty optional for continuous execution; the
     * retained failure if the simulation failed; ePreconditionFailed if the simulation is neither ePaused nor pausing,
     * see pause(); eNotFound if a reactive trigger names an unknown producer; eInvalidArgument if the pipeline ordering
     * cannot be represented or the duration is invalid; eNotSupported if a participant implements only
     * IOrdinalParticipant and the store is no longer an OVStage stage; or a store failure.
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> start(std::optional<interfaces::Duration> duration) override
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        // A start that would be refused returns at once, without waiting for owner leases.
        if (auto checked = m_control.checkStart(duration); !checked)
        {
            return interfaces::Unexpected(checked.getError());
        }
        if (auto refused = _refuseStartUnderIdleLease())
        {
            return *refused;
        }
        const PendingStart pending(*this, lock);
        return _start(duration);
    }

    /**
     * @brief Admit a bounded run to an absolute target atomically with respect to other control calls.
     * @details Behaves as start() with the duration from the current time to the target, so a rejected target
     * reports the same error as start() would for that duration. Returns without waiting for the run to progress.
     * @param[in] target Absolute target time in nanoseconds. Must be later than the current time.
     * @return Success; or the errors of start(), including eInvalidArgument for a target at or before the current
     * time once the simulation is ePaused.
     */
    interfaces::Result<void> startTo(interfaces::Timestamp target) override
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        // A past target maps to a zero duration, which the check refuses; time only advances, so a target refused
        // here would still be refused after the wait below.
        const auto before = m_control.getCurrentTime();
        if (auto checked = m_control.checkStart(interfaces::Duration(target > before ? target - before : 0)); !checked)
        {
            return interfaces::Unexpected(checked.getError());
        }
        if (auto refused = _refuseStartUnderIdleLease())
        {
            return *refused;
        }
        const PendingStart pending(*this, lock);
        // Read again after the wait, which releases m_mutex.
        const auto current = m_control.getCurrentTime();
        auto started = _start(interfaces::Duration(target > current ? target - current : 0));
        return started ? interfaces::Result<void>{} :
                         interfaces::Result<void>(interfaces::Unexpected(started.getError()));
    }

    /**
     * @brief Run until an absolute time, or until stopped: set the target of the run in progress, or start one.
     * @details While ePaused this starts a run, as start() or startTo() would. While eRunning it moves the target of
     * the run in progress, which needs no new start: later extends it, no target makes the run continuous, and an
     * earlier one pulls it in. The run cannot stop before the time step its sealed output has reached, so an earlier
     * target is raised to that step, the earliest time the run can stop at; a target at the confirmed time pauses as
     * pause() does, and while the run is pausing an earlier target changes nothing. Activations already admitted past
     * the target finish when the run continues. Bounded runs waiting for a later target complete when the run pauses
     * before it, at the progress reached. Returns without waiting.
     * @param[in] target Absolute target time in nanoseconds, or an empty optional to run until stopped.
     * @return The target the run stops at, or an empty optional for continuous execution; the retained failure if the
     * simulation failed; ePreconditionFailed if it is not ePaused or eRunning; eInvalidArgument for a target at or
     * before the current time while ePaused, or one that cannot be scheduled; or the errors of start().
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> runUntil(std::optional<interfaces::Timestamp> target) override
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        std::optional<PendingStart> pending;
        if (m_control.getState() != interfaces::SimulationState::eRunning)
        {
            // A run that would start waits for owner leases first; one that would be refused returns at once.
            if (auto checked = m_control.checkStart(std::nullopt); !checked)
            {
                return interfaces::Unexpected(checked.getError());
            }
            if (target && *target <= m_control.getCurrentTime())
            {
                return makeError(interfaces::StatusCode::eInvalidArgument,
                                 "The run target must be later than the current time of a paused simulation");
            }
            if (auto refused = _refuseStartUnderIdleLease())
            {
                return *refused;
            }
            // The wait releases m_mutex, so the state is read again below: another thread may have started the run.
            pending.emplace(*this, lock);
        }
        if (m_control.getState() != interfaces::SimulationState::eRunning)
        {
            if (!target)
            {
                return _start(std::nullopt);
            }
            // The start's own checks come first, so a refusal reads as it would for startTo().
            if (auto checked = m_control.checkStart(std::nullopt); !checked)
            {
                return interfaces::Unexpected(checked.getError());
            }
            const auto current = m_control.getCurrentTime();
            if (*target <= current)
            {
                return makeError(interfaces::StatusCode::eInvalidArgument,
                                 "The run target must be later than the current time of a paused simulation");
            }
            return _start(interfaces::Duration(*target - current));
        }
        if (!target)
        {
            auto changed = m_control.setRunTarget(std::nullopt);
            if (!changed)
            {
                return interfaces::Unexpected(changed.getError());
            }
            _changed();
            return std::optional<interfaces::Timestamp>{};
        }
        const auto stopAt = std::max(*target, _earliestStop());
        if (!m_mapping->getCycleEnd(stopAt))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Run target cannot be scheduled");
        }
        auto changed = m_control.setRunTarget(stopAt);
        if (!changed)
        {
            return interfaces::Unexpected(changed.getError());
        }
        _settlePauseLocked();
        _changed();
        return std::optional<interfaces::Timestamp>{ stopAt };
    }

    /**
     * @brief Pause the run in progress at the earliest time it can stop at.
     * @details As runUntil() with the current time: the run stops at the time step its sealed output has reached,
     * finishing that step, or during time step zero where it stands. Pausing a simulation that is already ePaused
     * does nothing. Returns without waiting; the
     * state becomes ePaused once the run reaches that time and no activation is open. Until then the state stays
     * eRunning, and once the run has reached that time nothing more is admitted: an activation still open, such as an
     * initialization, holds the pause up for at most its startup or activation timeout, after which the run fails. A
     * start, or a run target past the current time, meanwhile resumes the run. An activation admitted but not yet
     * opened does not hold the pause up; it opens once the run runs again, and removing its participant while paused
     * withdraws it.
     * @return Success; the retained failure if the simulation failed; or ePreconditionFailed if it is not ePaused or
     * eRunning.
     */
    interfaces::Result<void> pause() override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        const auto state = m_control.getState();
        if (state == interfaces::SimulationState::ePaused)
        {
            return {};
        }
        if (state != interfaces::SimulationState::eRunning)
        {
            if (const auto outcome = m_control.getTerminalOutcome(); outcome && !*outcome)
            {
                return interfaces::Unexpected(outcome->getError());
            }
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Only a RUNNING simulation can pause");
        }
        auto changed = m_control.setRunTarget(_earliestStop());
        if (!changed)
        {
            return changed;
        }
        _settlePauseLocked();
        _changed();
        return {};
    }

    /**
     * @brief Observe state, time, target, failure and the open input position together.
     * @details Takes the scheduling lock, so the fields come from one consistent point. The input position is
     * observed only; it is not reserved.
     * @return The observation. nextInputTime is empty once the simulation is terminal or ordinal space is exhausted.
     */
    interfaces::SimulationTiming inspectTiming() const override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        auto timing = m_control.inspectTiming();
        if (timing.state != interfaces::SimulationState::eCompleted &&
            timing.state != interfaces::SimulationState::eFailed)
        {
            timing.nextInputTime = _nextInputTime();
        }
        return timing;
    }

    /**
     * @brief Wait until the run changes from an observation, as interfaces::isRunChange() reports it, or a timeout
     * passes.
     * @details Waits on the run's change signal without the scheduling lock, so the run makes progress meanwhile.
     * @param[in] seen The observation the caller last saw.
     * @param[in] timeout Longest wait.
     * @return The current observation, as inspectTiming() returns it.
     */
    interfaces::Result<interfaces::SimulationTiming> waitForRunChange(const interfaces::SimulationTiming& seen,
                                                                      interfaces::Duration timeout) override
    {
        (void)m_control.waitForRunChange(seen, timeout);
        return inspectTiming();
    }

    /**
     * @brief Admit a bounded run to an absolute target and report its completion asynchronously.
     * @details The completion runs on a dispatcher thread shared by this object's control waits, or, when the run
     * already ended as the wait registers, on the caller's thread before this returns. A normal stop, or a pause()
     * before the target, completes the wait with success; a failure completes it with the retained error. Destroying
     * this object off its host workers and outside a participant's close() stops the run normally, so a pending wait
     * then completes with success at the time reached. Cancelling or destroying the returned handle suppresses the
     * completion but does not cancel the admitted run.
     * @param[in] target Absolute target time in nanoseconds. Must be later than the current time.
     * @param[in] completion Function called once with the outcome. Must not be empty.
     * @return The wait handle; eInvalidArgument for an empty completion; or the errors of startTo().
     */
    interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> stepToAsync(
        interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> completion) override
    {
        if (!completion)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Completion callback is empty");
        }
        auto started = startTo(target);
        if (!started)
        {
            return interfaces::Unexpected(started.getError());
        }
        {
            // Created after admission, so a rejected call starts no dispatcher. A target the run has already
            // reached is resolved by the first probe.
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_controlWaits)
            {
                m_controlWaits = std::make_unique<ActivationWaits>();
            }
        }
        return m_controlWaits->add(
            [this, target]() -> std::optional<interfaces::Result<bool>>
            {
                auto outcome = m_control.pollBounded(target);
                if (!outcome)
                {
                    return std::nullopt;
                }
                return *outcome ? interfaces::Result<bool>(true) :
                                  interfaces::Result<bool>(interfaces::Unexpected(outcome->getError()));
            },
            {},
            [completion = std::move(completion)](interfaces::Result<bool> outcome)
            {
                completion(outcome ? interfaces::Result<void>{} :
                                     interfaces::Result<void>(interfaces::Unexpected(outcome.getError())));
            });
    }

    /**
     * @brief Complete the participant's previous activation, then wait for its next one.
     * @details The first call declares initial progress instead. Completing an activation hands its staged
     * writes over for publication. An invalid next time or reactive deadline is rejected before the previous
     * activation is completed. Blocks until the dispatcher admits the next activation or the simulation stops
     * or fails.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] next Time requested for the next activation of a fixed-rate participant, or an empty optional.
     * @param[in] interval Interval after the current activation at which a reactive participant activates without
     * input, or an empty optional. Ignored on the first call.
     * @return True if an activation was granted, false after a normal stop, or the retained failure; or
     * eInvalidArgument if the next time does not follow the current one or cannot be scheduled. Other errors
     * are those of ExecutionControl and ReactiveActivations.
     */
    interfaces::Result<bool> step(Endpoint& endpoint,
                                  std::optional<interfaces::Timestamp> next,
                                  std::optional<interfaces::Duration> interval)
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        std::optional<interfaces::Timestamp> deadline;
        if (endpoint.reactive && interval)
        {
            deadline = endpoint.time.load() + interval->count();
        }
        auto written = _writeStep(lock, endpoint, next, deadline);
        if (!written || !written.getValue())
        {
            return written;
        }
        auto reply = _awaitActivation(lock, endpoint, std::chrono::steady_clock::time_point::max(), nullptr);
        if (!reply)
        {
            return interfaces::Unexpected(std::move(reply.getError()));
        }
        return reply.getValue().outcome == interfaces::details::ActivationOutcome::eActivation;
    }

    /**
     * @brief Send a participant's step write: complete its open activation, or declare its initial progress, and
     * request its next activation, without waiting for it.
     * @details A step write that its own checks reject completes nothing and leaves the activation open; a resumed
     * timeline that cannot be scheduled fails after the activation has completed.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] deadline For a fixed-rate participant the exact time of its next activation on its timeline; for a
     * reactive participant the time by which it activates without input, ignored on the first step write. No value
     * for none.
     * @return True once written, false after a normal stop, or the retained failure; ePreconditionFailed if an
     * earlier step write still waits for its activation or the host drives the participant; or the errors of step().
     */
    interfaces::Result<bool> writeStep(Endpoint& endpoint, std::optional<interfaces::Timestamp> deadline)
    {
        // A host-driven view's participant is stepped by its host worker, the only path that waits for publication
        // acknowledgement. view is set at attach and never changes, so it is read without the lock.
        if (endpoint.view)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "The host steps participant '" + endpoint.identity + "'; its view cannot step it");
        }
        std::unique_lock<std::mutex> lock(m_mutex);
        return endpoint.reactive ? _writeStep(lock, endpoint, std::nullopt, deadline) :
                                   _writeStep(lock, endpoint, deadline, std::nullopt);
    }

    /**
     * @brief Send a participant's step write with a payload, which is staged only if the step write is accepted.
     * @details The payload's columns and the step write are checked before any column is staged, so a rejected step
     * write stages nothing and leaves the activation open for a corrected attempt.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] payload Columns to stage with the step write.
     * @param[in] deadline As for the overload without a payload.
     * @return As the overload without a payload; eNotSupported for output with the first step write of an application
     * participant without an initialization activation, which has no activation, and ePreconditionFailed for one
     * sent before the initialization activation opens; or for a payload column, ePreconditionFailed without an open
     * activation or on an activation without an output time, eNotSupported for another output time, eWriteConflict for
     * a repeated or non-monotonic column, or the store's failure for values it cannot write.
     */
    interfaces::Result<bool> writeStep(Endpoint& endpoint,
                                       const std::vector<interfaces::details::StagedColumn>& payload,
                                       std::optional<interfaces::Timestamp> deadline) override
    {
        if (payload.empty() || endpoint.view)
        {
            return writeStep(endpoint, deadline);
        }
        std::vector<Output> outputs;
        outputs.reserve(payload.size());
        if (auto ended = _copyStepPayload(endpoint, payload, outputs))
        {
            return std::move(*ended);
        }
        std::unique_lock<std::mutex> lock(m_mutex);
        if (auto terminal = m_control.getTerminalOutcome())
        {
            return *terminal;
        }
        if (!endpoint.active)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
        }
        if (!endpoint.getOutputTime())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "This activation has no output slot");
        }
        const auto next = endpoint.reactive ? std::nullopt : deadline;
        const auto reactiveDeadline = endpoint.reactive ? deadline : std::nullopt;
        // Checked here, before staging, so a rejected step write stages nothing; _writeStep() checks again under the
        // same lock, which then passes.
        auto valid = _checkStep(endpoint, next, reactiveDeadline);
        if (!valid)
        {
            return interfaces::Unexpected(std::move(valid.getError()));
        }
        for (const auto& column : payload)
        {
            if (column.time && (isInitializing(endpoint) || *column.time != endpoint.localTime.load()))
            {
                return makeError(interfaces::StatusCode::eNotSupported, "Writes are published at the activation time");
            }
        }
        const auto now = endpoint.time.load();
        std::vector<WriteAdmission::Request> requests;
        requests.reserve(outputs.size());
        for (const auto& output : outputs)
        {
            requests.push_back({ &output.paths, &output.attribute, now });
        }
        auto& admission = isInitializing(endpoint) ? *endpoint.initializationWrites : m_admission;
        auto prepared = admission.prepare(requests, &endpoint.written);
        if (!prepared)
        {
            return interfaces::Unexpected(std::move(prepared.getError()));
        }
        prepared.getValue().commit();
        for (auto& output : outputs)
        {
            endpoint.outputs.push_back(std::move(output));
        }
        return _writeStep(lock, endpoint, next, reactiveDeadline);
    }

    /**
     * @brief Wait for the activation that a participant's last step write requested.
     * @details Waiting again while an activation is open returns that activation again.
     * @param[in,out] endpoint Endpoint of the calling participant.
     * @param[in] until End of the wait.
     * @param[in] closed Flag that ends the wait with eUnavailable once set, or null; set it with wake().
     * @return The reply, the retained failure, eUnavailable once closed is set, or ePreconditionFailed if no step
     * write waits for an activation or the host drives the participant.
     */
    interfaces::Result<interfaces::details::ActivationReply> waitForActivation(Endpoint& endpoint,
                                                                               std::chrono::steady_clock::time_point until,
                                                                               const std::atomic<bool>* closed) override
    {
        if (endpoint.view)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "The host steps participant '" + endpoint.identity + "'; its view cannot step it");
        }
        std::unique_lock<std::mutex> lock(m_mutex);
        return _awaitActivation(lock, endpoint, until, closed);
    }

    /**
     * @brief Wait until a participant may take its first step: at once, or for one with an initialization activation,
     * until the first start reserved its initialization ordinal.
     * @param[in] endpoint Endpoint of the participant.
     * @param[in] until End of the wait.
     * @param[in] closed Flag that ends the wait with eUnavailable once set, or null; set it with wake().
     * @return True once it may, false if the wait ended first or the simulation ended, or eUnavailable once closed
     * is set.
     */
    interfaces::Result<bool> openEndpoint(Endpoint& endpoint,
                                          std::chrono::steady_clock::time_point until,
                                          const std::atomic<bool>* closed) override
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        const auto done = [&]
        {
            return !endpoint.initialization || m_prepared || m_control.getTerminalOutcome().has_value() ||
                   (closed && closed->load());
        };
        if (until == std::chrono::steady_clock::time_point::max())
        {
            endpoint.changed.wait(lock, done);
        }
        else if (!endpoint.changed.wait_until(lock, until, done))
        {
            return false;
        }
        if (closed && closed->load())
        {
            return makeClosedError(&endpoint);
        }
        return !m_control.getTerminalOutcome() && (!endpoint.initialization || m_prepared);
    }

    /**
     * @brief Wake the calls of a participant that wait for its activation, so they observe a flag set before.
     * @param[in] endpoint Endpoint of the participant.
     */
    void wake(Endpoint& endpoint) override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        endpoint.changed.notify_all();
    }

    /**
     * @brief Get a participant's initialization ordinal, if it has an initialization activation and the first start
     * reserved the ordinal.
     * @param[in] endpoint Endpoint of the participant.
     * @return The ordinal, or no value.
     */
    std::optional<uint64_t> getReservedInitializationOrdinal(const Endpoint& endpoint) const override
    {
        // Reserved at the first start, under the host lock.
        std::lock_guard<std::mutex> lock(m_mutex);
        if (endpoint.initialization && endpoint.initializationOrdinal)
        {
            return *endpoint.initializationOrdinal;
        }
        return std::nullopt;
    }

    /**
     * @brief Read one attribute as seen by a participant's current activation or initialization.
     * @param[in] endpoint Endpoint of the reading participant.
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The values; ePreconditionFailed if the participant has no active activation or the simulation is
     * terminal; eOutOfRange if time is not earlier than the activation or its value is no longer retained; or a
     * store failure.
     */
    interfaces::Result<interfaces::Values> read(Endpoint& endpoint,
                                                const interfaces::Paths& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time)
    {
        return read(endpoint, interfaces::Query(paths), attribute, time);
    }

    /**
     * @brief Read one attribute for a participant's current activation or initialization, from a path selection.
     * @param[in] endpoint Endpoint of the reading participant.
     * @param[in] paths Prims to read.
     * @param[in] attribute Attribute name.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The same results as the interfaces::Paths overload.
     */
    interfaces::Result<interfaces::Values> read(Endpoint& endpoint,
                                                const interfaces::Query& paths,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp> time) override
    {
        uint64_t ordinal = 0;
        std::optional<StoreCall> call;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!endpoint.active || m_control.getTerminalOutcome() || !_enterStore(call))
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Reads require an active activation");
            }
            ordinal = endpoint.inputOrdinal;
            if (time)
            {
                if (isInitializing(endpoint) || *time >= endpoint.localTime.load())
                {
                    return makeError(
                        interfaces::StatusCode::eOutOfRange, "Read time must precede the current activation");
                }
                auto end = m_mapping->getCycleEnd(toSimulationTime(endpoint, *time));
                if (!end)
                {
                    return interfaces::Unexpected(end.getError());
                }
                ordinal = std::min(ordinal, static_cast<uint64_t>(end.getValue()));
            }
        }
        // The active endpoint's input lease excludes publication while the store is read.
        return m_store->read(paths, attribute, ordinal);
    }

    /**
     * @brief Read several numeric attributes together for a participant's current activation or initialization.
     * @param[in] endpoint Endpoint of the reading participant.
     * @param[in] paths Prims to read.
     * @param[in] attributes Attribute names, each once.
     * @param[in] time Earlier time on the participant's timeline to read the state after, or no value for this
     * activation's input.
     * @return The table, whose time is on the participant's timeline, or the same failures as read().
     */
    interfaces::Result<interfaces::AttributeTable> readAttributes(Endpoint& endpoint,
                                                                  const interfaces::Query& paths,
                                                                  const std::vector<std::string>& attributes,
                                                                  std::optional<interfaces::Timestamp> time) override
    {
        uint64_t ordinal = 0;
        interfaces::Timestamp tableTime = 0;
        std::optional<StoreCall> call;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!endpoint.active || m_control.getTerminalOutcome() || !_enterStore(call))
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Reads require an active activation");
            }
            ordinal = endpoint.inputOrdinal;
            tableTime = endpoint.localTime.load();
            if (time)
            {
                if (isInitializing(endpoint) || *time >= endpoint.localTime.load())
                {
                    return makeError(
                        interfaces::StatusCode::eOutOfRange, "Read time must precede the current activation");
                }
                auto end = m_mapping->getCycleEnd(toSimulationTime(endpoint, *time));
                if (!end)
                {
                    return interfaces::Unexpected(end.getError());
                }
                ordinal = std::min(ordinal, static_cast<uint64_t>(end.getValue()));
                tableTime = *time;
            }
        }
        // The active endpoint's input lease excludes publication while the store is read.
        auto table = m_store->readAttributes(paths, attributes, ordinal);
        if (table)
        {
            table.getValue().time = tableTime;
        }
        return table;
    }

    /**
     * @brief Stage one attribute written by a participant's current activation or initialization.
     * @details The values are copied and published when the activation completes. A column may be written once
     * per activation and, across activations, at strictly increasing times.
     * @param[in] endpoint Endpoint of the writing participant.
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Output time, which must be the activation's own time on the participant's timeline, or no
     * value.
     * @return Success; ePreconditionFailed if the participant has no active activation, the activation has no output
     * time, or the simulation is terminal; eNotSupported for another output time; eWriteConflict for a repeated or
     * non-monotonic column; or a validation failure of the store.
     */
    interfaces::Result<void> write(Endpoint& endpoint,
                                   const interfaces::Paths& paths,
                                   std::string_view attribute,
                                   const interfaces::Values& values,
                                   std::optional<interfaces::Timestamp> time)
    {
        return write(endpoint, interfaces::Query(paths), attribute, values, time);
    }

    /**
     * @brief Stage one attribute written by a participant's current activation or initialization, for a path
     * selection.
     * @param[in] endpoint Endpoint of the writing participant.
     * @param[in] paths Prims to write. Must be an explicit path list.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Output time, which must be the activation's own time on the participant's timeline, or no
     * value.
     * @return The same results as the interfaces::Paths overload; eNotSupported if paths is not an explicit path
     * list; or the validation failure of a malformed selection.
     */
    interfaces::Result<void> write(Endpoint& endpoint,
                                   const interfaces::Query& paths,
                                   std::string_view attribute,
                                   const interfaces::Values& values,
                                   std::optional<interfaces::Timestamp> time) override
    {
        // The selection is checked before the activation state, as a remote endpoint does.
        auto selected = interfaces::details::QueryAccess::requirePathList(paths);
        if (!selected)
        {
            return interfaces::Unexpected(selected.getError());
        }
        // Check before touching the store: a view may outlive the simulation and its stage. close() waits for the
        // registered call before releasing the stage.
        std::optional<StoreCall> call;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!endpoint.active || m_control.getTerminalOutcome())
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
            }
            if (!endpoint.getOutputTime())
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "This activation has no output slot");
            }
            if (!_enterStore(call))
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
            }
        }
        auto checked = m_store->checkWrite(paths, attribute, values);
        call.reset();
        if (!checked)
        {
            return checked;
        }
        auto output = makeOwnedOutput(paths, std::move(selected.getValue()), attribute, values);
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!endpoint.active || m_control.getTerminalOutcome())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
        }
        if (!endpoint.getOutputTime())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "This activation has no output slot");
        }
        const auto now = endpoint.time.load();
        if (time && (isInitializing(endpoint) || *time != endpoint.localTime.load()))
        {
            return makeError(interfaces::StatusCode::eNotSupported, "Writes are published at the activation time");
        }
        // Initialization output precedes time zero, so it only has to avoid repeated columns.
        auto& admission = isInitializing(endpoint) ? *endpoint.initializationWrites : m_admission;
        auto prepared = admission.prepare(output.paths, output.attribute, now, &endpoint.written);
        if (!prepared)
        {
            return interfaces::Unexpected(prepared.getError());
        }
        endpoint.outputs.push_back(std::move(output));
        prepared.getValue().commit();
        return {};
    }

    /**
     * @brief Stage a subtree clone or a prim removal for publication with this activation's output.
     * @param[in] endpoint Endpoint of the editing participant.
     * @param[in] paths Absolute prim paths: the clone targets, or the prims to remove.
     * @param[in] source Absolute path of the subtree to clone, or empty to remove paths.
     * @return Success; eInvalidArgument if paths is empty, or if source is not empty and is not a valid path, or a
     * path is not valid, where a valid path starts with '/', is longer than "/", and contains none of ".{}[]" and no
     * NUL character;
     * ePreconditionFailed if the participant has no active activation, the activation has no output time, or the
     * simulation is terminal; eWriteConflict if a listed prim was already edited in this activation or at the same or a
     * later time; or eInternalError if bookkeeping cannot be allocated.
     */
    interfaces::Result<void> editStructure(Endpoint& endpoint,
                                           const std::vector<std::string>& paths,
                                           const std::string& source) override
    {
        const auto valid = [](const std::string& path)
        {
            return path.size() > 1 && path.front() == '/' && path.find_first_of(".{}[]") == std::string::npos &&
                   path.find('\0') == std::string::npos;
        };
        if (paths.empty())
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Prim edits require at least one prim path");
        }
        if (!source.empty() && !valid(source))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Prim edits require absolute prim paths; the clone source '" + source + "' is not one");
        }
        if (const auto invalid = std::find_if_not(paths.begin(), paths.end(), valid); invalid != paths.end())
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Prim edits require absolute prim paths; '" + *invalid + "' is not one");
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        if (!endpoint.active || m_control.getTerminalOutcome())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Prim edits require an active activation");
        }
        if (!endpoint.getOutputTime())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "This activation has no output slot");
        }
        auto& admission = isInitializing(endpoint) ? *endpoint.initializationWrites : m_admission;
        auto prepared = admission.prepare(paths, "usd-prim-type", endpoint.time.load(), &endpoint.written);
        if (!prepared)
        {
            return interfaces::Unexpected(prepared.getError());
        }
        Output output;
        output.paths = paths;
        output.source = source;
        output.kind = source.empty() ? Output::Kind::eRemove : Output::Kind::eClone;
        endpoint.outputs.push_back(std::move(output));
        prepared.getValue().commit();
        return {};
    }

    /**
     * @brief Stage one attribute as outside-in input, at pipeline position zero.
     * @details The values are copied and published at (time, 0), before every participant at that time. Input
     * does not trigger reactive participants, which select participant producers. Input shares the per-column
     * write ledger with participants, so a column written as input at a time cannot also be written by a
     * participant at or before that time.
     * @param[in] paths Prims to write.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Input time, or no value for the earliest time not yet sealed.
     * @return Success; eOutOfRange if time is already sealed or no input position remains; eInvalidArgument if the
     * time cannot be scheduled after the first start, or for a masked articulation field (refuseMaskedInput());
     * eWriteConflict for a repeated or non-monotonic column;
     * ePreconditionFailed if the simulation is terminal or closed, or if called by a native participant during its
     * native call; or a validation failure of the store.
     */
    interfaces::Result<void> writeInput(const interfaces::Paths& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time)
    {
        return writeInput(interfaces::Query(paths), attribute, values, time);
    }

    /**
     * @brief Stage one attribute as outside-in input, for a path selection.
     * @param[in] paths Prims to write. Must be an explicit path list.
     * @param[in] attribute Attribute name.
     * @param[in] values Values, one row per path.
     * @param[in] time Input time, or no value for the earliest time not yet sealed.
     * @return The same results as the interfaces::Paths overload; eNotSupported if paths is not an explicit path
     * list; or the validation failure of a malformed selection.
     */
    interfaces::Result<void> writeInput(const interfaces::Query& paths,
                                        std::string_view attribute,
                                        const interfaces::Values& values,
                                        std::optional<interfaces::Timestamp> time)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.writeInput");
        if (_inNativeCall())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "A native participant cannot write through the owner during its native call");
        }
        auto call = _enterStoreLocked();
        if (!call)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation is closed");
        }
        auto selected = interfaces::details::QueryAccess::requirePathList(paths);
        if (!selected)
        {
            return interfaces::Unexpected(selected.getError());
        }
        if (auto masked = refuseMaskedInput(attribute); !masked)
        {
            return masked;
        }
        // Own the write before waiting for the lease: the wait may release the interpreter lock, and another Python
        // thread may then change a buffer the values borrow.
        auto output = makeOwnedOutput(paths, std::move(selected.getValue()), attribute, values);
        // Validation reads the store, so exclude publication; a closed gate means ended.
        auto lease = _acquireInput();
        if (!lease)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended");
        }
        auto checked = _refusePhysicsOutput(output.attribute);
        if (checked)
        {
            checked = m_store->checkWrite(output.query, output.attribute, output.values);
        }
        const std::string attributeName(m_store->getWriteAttributeName(output.attribute));
        lease.reset();
        call.reset();
        if (!checked)
        {
            return checked;
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        auto at = _chooseInputTimeLocked(time);
        if (!at)
        {
            return interfaces::Unexpected(at.getError());
        }
        auto prepared = m_admission.prepare(output.paths, attributeName, at.getValue());
        if (!prepared)
        {
            return interfaces::Unexpected(prepared.getError());
        }
        m_inputs.push(at.getValue(), std::move(output));
        prepared.getValue().commit();
        _changed();
        return {};
    }

    /**
     * @brief Stage several outside-in writes for publication together at one input time.
     * @param[in] writes Attribute columns to stage, each an explicit path list.
     * @param[in] time Explicit input time in nanoseconds, or no value for the next input position.
     * @return Success; the failures of writeInput() for any column, before any column is staged.
     */
    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& writes,
                                             std::optional<interfaces::Timestamp> time)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.writeInputBatch");
        if (writes.empty())
        {
            return {};
        }
        if (_inNativeCall())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "A native participant cannot write through the owner during its native call");
        }
        std::vector<std::string> attributeNames;
        attributeNames.reserve(writes.size());
        std::vector<interfaces::AttributeWrite> batch;
        batch.reserve(writes.size());
        {
            auto call = _enterStoreLocked();
            if (!call)
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation is closed");
            }
            for (const auto& write : writes)
            {
                if (auto selected = interfaces::details::QueryAccess::requirePathList(write.paths); !selected)
                {
                    return interfaces::Unexpected(std::move(selected.getError()));
                }
                if (auto masked = refuseMaskedInput(write.attribute); !masked)
                {
                    return masked;
                }
            }
            // Own the writes before waiting for the lease, as writeInput() does.
            for (const auto& write : writes)
            {
                batch.push_back({ write.paths, write.attribute, makeOwnedValues(write.values) });
            }
            auto lease = _acquireInput();
            if (!lease)
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended");
            }
            for (const auto& write : batch)
            {
                if (auto refused = _refusePhysicsOutput(write.attribute); !refused)
                {
                    return refused;
                }
            }
            if (auto checked = m_store->checkWriteBatch(batch); !checked)
            {
                return checked;
            }
            for (const auto& write : batch)
            {
                attributeNames.emplace_back(m_store->getWriteAttributeName(write.attribute));
            }
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        auto at = _chooseInputTimeLocked(time);
        if (!at)
        {
            return interfaces::Unexpected(at.getError());
        }
        std::vector<WriteAdmission::Request> requests;
        requests.reserve(batch.size());
        for (size_t index = 0; index < batch.size(); ++index)
        {
            requests.push_back({ interfaces::details::QueryAccess::pathList(batch[index].paths), &attributeNames[index],
                                 at.getValue() });
        }
        auto prepared = m_admission.prepare(requests);
        if (!prepared)
        {
            return interfaces::Unexpected(prepared.getError());
        }
        m_inputs.push(at.getValue(), std::move(batch));
        prepared.getValue().commit();
        _changed();
        return {};
    }

    /**
     * @brief Whether a start can still make the first run: the first start has not prepared and the simulation has not
     * ended. Takes m_mutex.
     */
    bool beforeFirstStart() const
    {
        return _beforeFirstStart();
    }

    /**
     * @brief Wait for a bounded run to finish.
     * @param[in] target Absolute target time in nanoseconds, as returned by start().
     * @return Success once the target is reached, the run paused before it after runUntil() or pause() moved its
     * target, or the simulation stopped normally; or the retained failure.
     */
    interfaces::Result<void> waitForTarget(interfaces::Timestamp target) override
    {
        return m_control.waitForBounded(target);
    }

    /**
     * @brief Wait until the simulation has ended: stopped, failed, or closed.
     * @return Success after a normal stop, or the retained failure.
     */
    interfaces::Result<void> waitForEnd() override
    {
        return m_control.waitForEnd();
    }

    /**
     * @brief Suspend a fixed-rate participant, holding its activations from the next one not yet admitted.
     * @details An activation already admitted still runs. While suspended, the participant bounds nothing, so the
     * others keep running and simulation time advances without it. Suspending a suspended participant has no effect.
     * @param[in] identity Identity of an attached participant.
     * @return Success; eNotFound for an unknown identity; eNotSupported for a reactive participant; or
     * ePreconditionFailed if the simulation is terminal.
     */
    interfaces::Result<void> suspend(const std::string& identity) override
    {
        return _setSuspended(identity, true);
    }

    /**
     * @brief Resume a suspended participant.
     * @details If its pending activation lies behind sealed progress, its timeline moves forward so that the
     * activation runs at the earliest coordinate not yet sealed, and its epoch increases; the activation then reads
     * every input published while it was suspended. Resuming a participant that is not suspended has no effect.
     * @param[in] identity Identity of an attached participant.
     * @return Success; eNotFound for an unknown identity; eNotSupported for a reactive participant;
     * eInvalidArgument if its next activation cannot be scheduled after sealed progress; or ePreconditionFailed if
     * the simulation is terminal.
     */
    interfaces::Result<void> resume(const std::string& identity) override
    {
        return _setSuspended(identity, false);
    }

    /**
     * @brief Report whether a participant is suspended.
     * @param[in] identity Identity of an attached participant.
     * @return True if suspended; eNotFound for an unknown identity.
     */
    interfaces::Result<bool> isSuspended(const std::string& identity) const override
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->identity == identity)
            {
                return endpoint->suspended;
            }
        }
        return _unknownParticipant(identity);
    }

    /** @brief Stop the run normally and wake every waiting participant with a normal-stop result. */
    void stop() override
    {
        m_control.stop();
    }
    /**
     * @brief Fail the run, keeping the error for waiting and subsequent callers.
     * @param[in] error Failure to retain.
     */
    void fail(interfaces::Status error) override
    {
        m_control.fail(std::move(error));
    }
    /**
     * @brief Stop, join every worker, then close native participants in reverse position order.
     * @details Every participant whose initialize() was attempted is closed. A participant whose close fails
     * keeps its resources and the first such failure is returned. Participants that are closed, or never
     * initialized, are released afterwards.
     * @param[in] retryFailed If true, participants whose earlier close failed are closed again. If false, a
     * failed close is not repeated.
     * @return Success; the first participant close or worker-exit failure; or ePreconditionFailed, without stopping, if
     * called on a host worker thread or from a participant's close().
     */
    interfaces::Result<void> close(bool retryFailed) override
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.close");
        // Check before the join lock: a concurrent close may hold it while joining this thread,
        // and a participant's close() runs on the closing thread while it is held.
        if (isOnHostWorker())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "close() cannot run on a host worker thread; call stop() from a participant instead");
        }
        if (_isClosingOnThisThread())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "close() cannot be called from a participant's close()");
        }
        if (holdsOwnerCall())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "close() cannot run while the calling thread holds a context call on the simulation, "
                             "which close() would wait for");
        }
        // The run no longer serves callers that check it is still the same, even if a native participant fails to
        // close and the stage stays registered.
        m_closeBegun.store(true);
        // Stop before waiting for another remover or closer: that owner may be waiting for an application
        // activation which only a terminal outcome can interrupt.
        stop();
        std::lock_guard<std::mutex> join(m_joinMutex);
        ClosingScope closing(m_closingThread);
        const CloseInProgress inProgress(*this);
        _joinWorkers();
        {
            // No activation continues after close(); end the marks of those a view still held.
            std::lock_guard<std::mutex> lock(m_mutex);
            _endActivationMarksLocked();
        }
        auto failure = _closeParticipants(retryFailed);
        _collectStoppedFailures(failure);
        // Count every native participant still attached, including one whose earlier close failed and was skipped.
        const bool nativeAttached =
            std::any_of(m_initializationOrder.begin(), m_initializationOrder.end(),
                        [](const Endpoint* endpoint)
                        { return endpoint->native != nullptr && endpoint->initializeCalled && !endpoint->closed; });
        // Authoring, and another simulation over the stage, may resume once every native participant has detached; one
        // that failed to close may still use the stage natively.
        if (!nativeAttached)
        {
            m_store->endExclusiveUse();
            m_store->releaseRunAccess();
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stageReleased = true;
        }
        _releaseParticipants();
        if (failure)
        {
            return interfaces::Unexpected(*failure);
        }
        return {};
    }
    /**
     * @brief Get the lifecycle state.
     * @return The current state.
     */
    interfaces::SimulationState getState() const override
    {
        return m_control.getState();
    }
    /**
     * @brief Get the confirmed simulation time.
     * @return The time in nanoseconds up to which every activation of a participant that is not suspended has
     * completed.
     */
    interfaces::Timestamp getCurrentTime() const override
    {
        return m_control.getCurrentTime();
    }
    /**
     * @brief Get the terminal outcome, if any.
     * @return The retained failure as an error, false after a normal stop, or an empty optional if the
     * simulation is not terminal.
     */
    std::optional<interfaces::Result<bool>> getTerminalOutcome() const override
    {
        return m_control.getTerminalOutcome();
    }
    /**
     * @brief Report whether the calling thread is this host's dispatcher or one of its participant workers.
     * @return True if the calling thread is a host worker.
     */
    bool isOnHostWorker() const
    {
        // Thread ids, unlike a thread_local marker, compare equal across shared libraries that
        // each compile this header with hidden visibility.
        const auto self = std::this_thread::get_id();
        std::lock_guard<std::mutex> lock(m_mutex);
        return std::find(m_hostThreads.begin(), m_hostThreads.end(), self) != m_hostThreads.end();
    }

    /**
     * @brief Report whether the calling thread is a host worker or is inside close().
     * @return True if the calling thread is a host worker or is inside close().
     */
    bool isOnExecutionThread() const override
    {
        return isOnHostWorker() || _isClosingOnThisThread();
    }

    /**
     * @brief Report whether the calling thread opened an activation of this host that is still open, such as an
     * application participant's thread between its view's steps.
     * @return True if the calling thread is in its own open activation.
     */
    bool isInOwnActivation() const
    {
        const auto self = std::this_thread::get_id();
        std::lock_guard<std::mutex> lock(m_mutex);
        return std::any_of(m_endpoints.begin(), m_endpoints.end(),
                           [&](const std::shared_ptr<Endpoint>& endpoint)
                           { return endpoint->active && endpoint->activationThread == self; });
    }

    /**
     * @brief Report whether the calling thread holds an owner lease (acquireOwner()) or a counted activation call
     * (enterActivationCall()) of this host, which a wait for the simulation's progress or close() would wait for.
     * @details Calls are counted by the thread that took them.
     * @return True if the calling thread holds one.
     */
    bool holdsOwnerCall() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return m_storeThreads.count(std::this_thread::get_id()) != 0;
    }

    /**
     * @brief Get the run access that the store registered for the stage, until close() begins.
     * @return The access, as IWorldStore::getRunAccess() gives it; null without one, and once a close() has begun, or
     * closeAfterOwnerCalls() named a thread to close on, even if a native participant then fails to close and the
     * access stays registered.
     */
    std::shared_ptr<const void> servedRun() const
    {
        return m_closeBegun.load() ? nullptr : m_store->getRunAccess();
    }

    /**
     * @brief Get the OVStage stage whose runs serve contexts over it: the store's, when it registered a run access.
     * @return The stage's identifier, also once close() has begun; -1 for a store without run access.
     */
    int64_t servedStageId() const
    {
        const auto native = m_store->getRunAccess() ? m_store->getNativeStage() : std::nullopt;
        return native ? native->stageId : -1;
    }

    /**
     * @brief Close the host once the calling thread's owner calls end, for an owner released inside one of them,
     * which close() would wait for.
     * @details The last of the calling thread's owner leases and counted activation calls to end closes the host on
     * that thread, waiting through the blocking-wait hook, as close(false) does. Only the end of such a lease or call
     * on that thread triggers it; one released on another thread leaves the close to the last reference.
     */
    void closeAfterOwnerCalls()
    {
        // The owner is gone, so the run no longer serves callers that check it is the same.
        m_closeBegun.store(true);
        m_deferredCloser.store(std::this_thread::get_id());
    }

    /**
     * @brief Exclude publication for a caller that uses the stage outside the simulation, for the life of the lease.
     * @details Waits, through the blocking-wait hook, for a start in progress, a close() in progress and a publication
     * in progress; on a thread that holds no other owner lease of this host, also for a publication that is waiting for
     * the leases held, such as a native participant's step, so that callers taking leases back to back cannot hold it
     * off. A thread that already holds one does not wait for that publication, which waits for its lease. While nothing
     * runs, the lease also holds off start(), startTo() and runUntil() until it is
     * released, and close() waits for it. A run reads ePaused only once no activation is open (see pause()), so a
     * lease never waits for an activation. The lease reports a run in progress (RunLease::isRunning()) when it was
     * taken while the state was eRunning, pausing included, and the run had not ended.
     * Under a call scope (common::exceptions::details::enterCallScope()), these waits end at its deadline and once its
     * caller gave up, and the lease is refused if either happened by the time it would be granted; nothing is then
     * held. Without one they wait as long as it takes.
     * @return The lease, which reports no run in progress when the run that was in progress when the call came paused
     * or ended before it was granted; ePreconditionFailed if called by a native participant during its native call, or
     * once close() has begun, after it finishes: "The simulation is closed" once it released the stage, otherwise that
     * a native participant failed to close; or at once on the closing thread itself. eTimeout once the call scope's
     * deadline passed, or eCancelled once its caller gave up.
     */
    interfaces::Result<::isaacsim::usd::ovstage::RunLease> acquireOwner()
    {
        if (_inNativeCall())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "A native participant cannot use its stage through the owner during its native call");
        }
        // Released in reverse: the input lease, then the idle count, then the store call; the host outlives them.
        struct Hold
        {
            std::shared_ptr<LocalExecution> host;
            std::optional<StoreCall> call;
            bool idle = false;
            /// Whether the input lease is counted for its thread (m_inputLeaseThreads).
            bool counted = false;
            /// Thread that took the lease, whose idle leases a start on it must not wait for, and whose later leases
            /// must not wait for a publication that waits for this one.
            std::thread::id thread = std::this_thread::get_id();
            std::optional<PublicationGate::Lease> input;

            Hold() = default;
            Hold(const Hold&) = delete;
            Hold& operator=(const Hold&) = delete;
            ~Hold()
            {
                input.reset();
                if (counted)
                {
                    std::lock_guard<std::mutex> lock(host->m_mutex);
                    const auto held = host->m_inputLeaseThreads.find(thread);
                    if (--held->second == 0)
                    {
                        host->m_inputLeaseThreads.erase(held);
                    }
                }
                if (idle)
                {
                    {
                        std::lock_guard<std::mutex> lock(host->m_mutex);
                        --host->m_idleOwners;
                        const auto held = host->m_idleLeaseThreads.find(thread);
                        if (--held->second == 0)
                        {
                            host->m_idleLeaseThreads.erase(held);
                        }
                    }
                    host->m_idleReleased.notify_all();
                }
                call.reset();
                host->_closeIfDeferred();
            }
        };
        auto hold = std::make_shared<Hold>();
        hold->host = shared_from_this();
        OwnerWait wait(::isaacsim::common::exceptions::details::currentCallScope());
        bool closed = false;
        // A thread that already holds an input lease does not wait for a publication that waits for that lease.
        bool reentrant = false;
        for (;;)
        {
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                // A thread that already holds an idle lease does not wait for a start that waits for that lease.
                if (m_pendingStarts == 0 || _holdsIdleLease())
                {
                    reentrant = m_inputLeaseThreads.count(hold->thread) != 0;
                    if (!_enterStore(hold->call))
                    {
                        closed = true;
                        break;
                    }
                    if (!_isRunInProgressLocked())
                    {
                        ++m_idleOwners;
                        ++m_idleLeaseThreads[hold->thread];
                        hold->idle = true;
                    }
                    break;
                }
            }
            // A start waits for idle leases; let it run first, so lease takers cannot starve it. The wait takes m_mutex
            // only inside the blocking-wait hook, which may retake an interpreter lock after it returns.
            const bool settled = ::isaacsim::usd::ovstage::blockingWait(
                [&]
                {
                    std::unique_lock<std::mutex> lock(m_mutex);
                    return wait(m_startsSettled, lock, [&] { return m_pendingStarts == 0; });
                });
            if (!settled)
            {
                return wait.refusal();
            }
        }
        if (closed)
        {
            return _refuseClosedOwner(wait);
        }
        // A new caller waits for a publication that is waiting for the leases held, so callers taking leases back to
        // back cannot hold the physics step off.
        hold->input = reentrant ? _acquireInput(wait) : _acquireOutsideInput(wait);
        if (!hold->input && wait.gaveUp())
        {
            return wait.refusal();
        }
        // Once the gate closes nothing new publishes, but a publication that already began may still be writing.
        if (!hold->input && !_waitForPublication(wait))
        {
            return wait.refusal();
        }
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (hold->input)
            {
                ++m_inputLeaseThreads[hold->thread];
                hold->counted = true;
            }
            // A run in progress when the call came may have paused or ended while it waited: the call is then served as
            // one that comes now, with a lease taken while nothing runs, which holds off the next start.
            if (!hold->idle && !_isRunInProgressLocked())
            {
                ++m_idleOwners;
                ++m_idleLeaseThreads[hold->thread];
                hold->idle = true;
            }
        }
        // The budget is checked once more before the lease is granted, so a caller that gave up is never admitted;
        // the hold's counts unwind as it is released.
        if (auto refused = wait.refuseSpent())
        {
            return std::move(*refused);
        }
        // An idle lease holds off every start, so a run cannot begin under it; a running one may end meanwhile.
        const bool running = !hold->idle;
        return ::isaacsim::usd::ovstage::RunLease(std::move(hold), running);
    }

    /**
     * @brief Count a call that a context makes inside an activation of this simulation, so close() waits for it.
     * @details The activation already excludes publication; the returned lease only keeps close() from closing the
     * participants, the engine among them, while the call uses them.
     * @return The lease; ePreconditionFailed once close() has begun, unless the calling thread is already inside a
     * counted call.
     */
    interfaces::Result<::isaacsim::usd::ovstage::RunLease> enterActivationCall()
    {
        struct Hold
        {
            std::shared_ptr<LocalExecution> host;
            std::optional<StoreCall> call;

            Hold() = default;
            Hold(const Hold&) = delete;
            Hold& operator=(const Hold&) = delete;
            ~Hold()
            {
                call.reset();
                host->_closeIfDeferred();
            }
        };
        auto hold = std::make_shared<Hold>();
        hold->host = shared_from_this();
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!_enterStore(hold->call))
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation is closing");
            }
        }
        // The activation excludes the simulation's step, so the call is served as inside it.
        return ::isaacsim::usd::ovstage::RunLease(std::move(hold), false);
    }

    /**
     * @brief Mark the calling thread as inside the participant's open activation, until it completes.
     * @param[in] endpoint Endpoint of the calling participant.
     */
    void markActivation(Endpoint& endpoint) override
    {
        std::weak_ptr<const void> token;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            auto open = _openActivationToken(endpoint);
            if (!open)
            {
                return;
            }
            token = std::move(*open);
        }
        ::isaacsim::usd::ovstage::markActivation(_activationStage(), this, std::move(token));
    }

private:
    friend class ParticipantWorker<LocalExecution>;

    /**
     * @brief Refuse run input of a physics output name (common::interfaces::details::isPhysicsOutputName()) while an
     * engine attached in this process computes it (::isaacsim::usd::ovstage::details::hasPhysicsOutputs()): physics
     * writes those names.
     * @details The caller holds an input lease. Physics' initialization runs under exclusive use, so it never overlaps
     * the decision; a participant's removal during a run may clear the flag concurrently, and the write is then taken.
     * @param[in] attribute Attribute written.
     * @return Success, or StatusCode::ePreconditionFailed.
     */
    interfaces::Result<void> _refusePhysicsOutput(std::string_view attribute) const
    {
        if (!interfaces::details::isPhysicsOutputName(attribute) ||
            !::isaacsim::usd::ovstage::details::hasPhysicsOutputs(servedStageId()))
        {
            return {};
        }
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::ePreconditionFailed,
            "'" + std::string(attribute) +
                "' is computed by physics attached in this process and cannot be written as run input",
            { { "attribute", std::string(attribute) } } });
    }

    /** @brief Marks this thread as closing participants until destruction, so reentrant close() is refused. */
    class ClosingScope
    {
    public:
        /**
         * @brief Mark the calling thread as closing.
         * @param[in] closing Thread marker of the host.
         */
        explicit ClosingScope(std::atomic<std::thread::id>& closing) : m_closing(closing)
        {
            m_closing.store(std::this_thread::get_id());
        }
        ~ClosingScope()
        {
            m_closing.store(std::thread::id{});
        }
        ClosingScope(const ClosingScope&) = delete;
        ClosingScope& operator=(const ClosingScope&) = delete;

    private:
        std::atomic<std::thread::id>& m_closing;
    };

    /** @brief Registration of a call inside the store, released on destruction. */
    class StoreCall
    {
    public:
        /**
         * @brief Adopt a registration already counted in the host's m_storeCalls.
         * @param[in] host Host whose store the call is inside.
         */
        explicit StoreCall(LocalExecution& host) noexcept : m_host(&host), m_thread(std::this_thread::get_id())
        {
        }
        StoreCall(StoreCall&& other) noexcept : m_host(std::exchange(other.m_host, nullptr)), m_thread(other.m_thread)
        {
        }
        StoreCall& operator=(StoreCall&&) = delete;
        StoreCall(const StoreCall&) = delete;
        StoreCall& operator=(const StoreCall&) = delete;
        ~StoreCall()
        {
            if (!m_host)
            {
                return;
            }
            std::lock_guard<std::mutex> lock(m_host->m_mutex);
            const auto thread = m_host->m_storeThreads.find(m_thread);
            if (thread != m_host->m_storeThreads.end() && --thread->second == 0)
            {
                m_host->m_storeThreads.erase(thread);
            }
            if (--m_host->m_storeCalls == 0)
            {
                m_host->m_storeIdle.notify_all();
            }
        }

    private:
        LocalExecution* m_host;
        /// Thread that entered the store; its later calls may nest inside this one after close() begins.
        std::thread::id m_thread;
    };

    /** @brief Forgets a host worker after its scoped callback context has been released on every exit path. */
    class HostThreadExit
    {
    public:
        /**
         * @brief Guard the calling host worker until it exits.
         * @param[in] host Host that registered the worker.
         */
        explicit HostThreadExit(LocalExecution& host) noexcept : m_host(host)
        {
        }
        ~HostThreadExit()
        {
            m_host._forgetHostThread();
        }
        HostThreadExit(const HostThreadExit&) = delete;
        HostThreadExit& operator=(const HostThreadExit&) = delete;

    private:
        LocalExecution& m_host;
    };

    /**
     * @brief Check whether a participant can be removed now. Caller holds m_mutex.
     * @param[in] endpoint Attached participant to remove.
     * @return Success; eNotSupported for a participant kind that removal never supports; or ePreconditionFailed
     * after termination, during an initial participant's startup, or from the participant's own activation.
     */
    interfaces::Result<void> _checkRemovable(const Endpoint& endpoint) const
    {
        if (m_control.getTerminalOutcome())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended");
        }
        if (endpoint.reactive || (endpoint.participant && getNativeCapability(*endpoint.participant)) ||
            endpoint.initialization ||
            std::any_of(
                m_endpoints.begin(), m_endpoints.end(), [&](const auto& item) { return triggers(endpoint, *item); }))
        {
            return makeError(interfaces::StatusCode::eNotSupported,
                             "Remove fixed-rate participants without initialization or reactive dependencies");
        }
        // Unlike the unsupported kinds above, this clears once startup completes, so a later retry can succeed.
        if (isInitializing(endpoint) && !endpoint.dynamic)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Participant startup is incomplete");
        }
        if (endpoint.active && endpoint.activationThread == std::this_thread::get_id())
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "A participant cannot remove its own activation");
        }
        return {};
    }

    /**
     * @brief Join a retired participant's worker, close the participant, and release it. Caller holds m_joinMutex
     * but not m_mutex.
     * @param[in,out] endpoint Endpoint already detached and moved to m_retiredEndpoints; its participant is closed
     * and released.
     * @param[in] worker The endpoint's worker, moved out under m_mutex, or an empty thread; joined here.
     * @return Success, or the failure the participant reported after stopping or from close().
     */
    interfaces::Result<void> _retire(Endpoint& endpoint, std::thread worker)
    {
        if (worker.joinable())
        {
            worker.join();
        }
        // Final reference release can run a participant destructor or Python finalizer. Keep reentrant close
        // guarded throughout cleanup, including removal before initialize() was ever called.
        ClosingScope closing(m_closingThread);
        std::optional<interfaces::Status> failure = std::move(endpoint.stoppedFailure);
        endpoint.stoppedFailure.reset();
        if (endpoint.participant && endpoint.initializeCalled && !endpoint.closed)
        {
            endpoint.closeAttempted = true;
            auto closed = callGuarded(endpoint, [&] { return endpoint.participant->close(); });
            endpoint.closed = closed.hasValue();
            if (!closed && !failure)
            {
                failure = closed.getError();
            }
        }
        if (!endpoint.participant || endpoint.closed || !endpoint.initializeCalled)
        {
            // Deleters may acquire the GIL, so release outside the scheduler lock.
            std::shared_ptr<interfaces::IParticipant> released;
            {
                std::lock_guard<std::mutex> ownership(m_mutex);
                m_participantInstances.erase(endpoint.participant.get());
                released = std::move(endpoint.participant);
            }
        }
        return failure ? interfaces::Result<void>(interfaces::Unexpected(*failure)) : interfaces::Result<void>{};
    }

    /**
     * @brief Join the dispatcher and every participant worker, then wait for the view and owner calls inside the
     * store; afterwards no store call starts. Caller holds m_joinMutex but not m_mutex.
     */
    void _joinWorkers()
    {
        if (m_worker.joinable())
        {
            m_worker.join();
        }
        std::vector<std::thread> workers;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            for (const auto& endpoint : m_endpoints)
            {
                if (endpoint->worker.joinable())
                {
                    workers.push_back(std::move(endpoint->worker));
                }
            }
        }
        for (auto& worker : workers)
        {
            worker.join();
        }
        {
            // Views and the owner run on threads close() does not join; wait for those inside the store.
            std::unique_lock<std::mutex> lock(m_mutex);
            m_closed = true;
            m_storeIdle.wait(lock, [&] { return m_storeCalls == 0; });
        }
    }

    /**
     * @brief Close the participants whose initialize() was attempted, in reverse initialization order. Caller holds
     * m_joinMutex after joining every worker.
     * @param[in] retryFailed If true, participants whose earlier close failed are closed again.
     * @return The first close failure, or no value.
     */
    std::optional<interfaces::Status> _closeParticipants(bool retryFailed)
    {
        std::optional<interfaces::Status> failure;
        for (auto item = m_initializationOrder.rbegin(); item != m_initializationOrder.rend(); ++item)
        {
            Endpoint& endpoint = **item;
            if (!endpoint.initializeCalled || endpoint.closed || (endpoint.closeAttempted && !retryFailed))
            {
                continue;
            }
            endpoint.closeAttempted = true;
            auto closed = callGuarded(endpoint, [&] { return endpoint.participant->close(); });
            if (closed)
            {
                endpoint.closed = true;
            }
            else if (!failure)
            {
                failure = closed.getError();
            }
        }
        return failure;
    }

    /**
     * @brief Report the failures participants returned when they stopped, once. Caller holds m_joinMutex after
     * joining every worker.
     * @param[in,out] failure The first close failure, or no value; set to the first stop failure if none, and given
     * the others as details.
     */
    void _collectStoppedFailures(std::optional<interfaces::Status>& failure)
    {
        // Worker exit can occur after a terminal outcome, when fail() cannot replace it. Report those
        // failures through close(), preserving them alongside any resource-cleanup failure.
        for (const auto* endpoint : m_initializationOrder)
        {
            if (endpoint->stoppedFailure)
            {
                if (!failure)
                {
                    failure = *endpoint->stoppedFailure;
                }
                else
                {
                    failure->details.insert_or_assign(
                        "on_stopped:" + endpoint->identity, endpoint->stoppedFailure->message);
                }
            }
        }
        for (auto* endpoint : m_initializationOrder)
        {
            endpoint->stoppedFailure.reset();
        }
    }

    /**
     * @brief Release the participants the host will never call again, outside m_mutex. Caller holds m_joinMutex
     * after closing participants.
     */
    void _releaseParticipants()
    {
        // Drop participants the host will never call again, including every participant when the
        // run never started, so one that references its owner (for example a Python participant
        // holding its simulation) does not form a cycle. Release them outside m_mutex: a Python
        // participant's deleter takes the GIL.
        std::vector<std::shared_ptr<interfaces::IParticipant>> released;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            auto retained = m_endpoints;
            retained.insert(retained.end(), m_retiredEndpoints.begin(), m_retiredEndpoints.end());
            for (const auto& endpoint : retained)
            {
                if (endpoint->participant && (endpoint->closed || !endpoint->initializeCalled))
                {
                    m_participantInstances.erase(endpoint->participant.get());
                    released.push_back(std::move(endpoint->participant));
                }
            }
        }
        released.clear();
    }

    /**
     * @brief Report whether the calling thread is inside close(), for example in a participant's close().
     * @return True if the calling thread is closing this host.
     */
    bool _isClosingOnThisThread() const noexcept
    {
        return m_closingThread.load() == std::this_thread::get_id();
    }

    /**
     * @brief Register a call inside the store, unless close() has begun. Caller holds m_mutex.
     * @details A call nested inside one the calling thread already registered, such as a write that a context makes
     * under its owner lease, is registered even after close() began: close() is waiting for the outer call, which must
     * finish. Declare the registration before the lock guard, so it is released after the guard.
     * @param[out] call Set to the registration.
     * @return True if registered.
     */
    bool _enterStore(std::optional<StoreCall>& call)
    {
        const auto thread = std::this_thread::get_id();
        if (m_closed && m_storeThreads.find(thread) == m_storeThreads.end())
        {
            return false;
        }
        ++m_storeCalls;
        ++m_storeThreads[thread];
        call.emplace(*this);
        return true;
    }

    /** @brief End the activation marks of every endpoint; marked threads are no longer inside an activation. Caller
     * holds m_mutex. */
    void _endActivationMarksLocked()
    {
        for (const auto* endpoints : { &m_endpoints, &m_retiredEndpoints })
        {
            for (const auto& endpoint : *endpoints)
            {
                endpoint->activationToken.reset();
            }
        }
    }

    /**
     * @brief Counts a close() in progress, so owner leases refused meanwhile can wait for its outcome.
     */
    class CloseInProgress
    {
    public:
        explicit CloseInProgress(LocalExecution& host) : m_host(host)
        {
            std::lock_guard<std::mutex> lock(m_host.m_mutex);
            ++m_host.m_closesInProgress;
        }
        ~CloseInProgress()
        {
            {
                std::lock_guard<std::mutex> lock(m_host.m_mutex);
                --m_host.m_closesInProgress;
            }
            m_host.m_closeSettled.notify_all();
        }
        CloseInProgress(const CloseInProgress&) = delete;
        CloseInProgress& operator=(const CloseInProgress&) = delete;

    private:
        LocalExecution& m_host;
    };

    /**
     * @brief The waits of one owner lease (acquireOwner()), bounded by the call scope of the thread that takes it
     * (common::exceptions::details::currentCallScope()).
     * @details Under a scope with a deadline or a cancellation, each wait ends at the deadline, and gives up once the
     * caller gave up, which it checks as it wakes, at least every s_kCancellationPoll, without the waited lock.
     * Without one, a wait lasts until its condition holds, as a plain condition-variable wait. The pre-admission waits
     * of acquireOwner() are the only waits bounded this way; close(), also one that closeAfterOwnerCalls() defers to
     * the end of an owner call, never reads the scope.
     */
    class OwnerWait
    {
    public:
        /** @param[in] scope Call scope of the calling thread, or null for none. */
        explicit OwnerWait(const ::isaacsim::common::exceptions::details::CallScopeState* scope)
            : m_deadline(scope ? scope->deadline : std::nullopt), m_cancelled(scope ? scope->cancelled : nullptr)
        {
        }

        /**
         * @brief Wait on @p changed until @p ready holds, or until the scope's budget is spent.
         * @param[in] changed Condition variable signaled when @p ready may change.
         * @param[in,out] lock Held lock of @p changed; released while waiting and while checking the budget.
         * @param[in] ready Condition to wait for, called with @p lock held.
         * @return True once @p ready holds; false if the wait gave up.
         */
        template <class Ready>
        bool operator()(std::condition_variable& changed, std::unique_lock<std::mutex>& lock, const Ready& ready)
        {
            if (!m_deadline && !m_cancelled)
            {
                changed.wait(lock, ready);
                return true;
            }
            while (!ready())
            {
                lock.unlock();
                const bool spent = _isSpent();
                lock.lock();
                // The condition may have changed while the lock was released, and its signal is then gone.
                if (ready())
                {
                    return true;
                }
                if (spent)
                {
                    return false;
                }
                auto until = std::chrono::steady_clock::now() + s_kCancellationPoll;
                if (!m_cancelled || (m_deadline && *m_deadline < until))
                {
                    // A deadline far away is waited for a century at a time (saturatedDeadline()).
                    until = std::min(*m_deadline, interfaces::details::saturatedDeadline(interfaces::Duration::max()));
                }
                changed.wait_until(lock, until, ready);
            }
            return true;
        }

        /** @brief Whether a wait gave up. */
        bool gaveUp() const noexcept
        {
            return m_spent.has_value();
        }

        /** @brief The failure of a wait that gave up: eTimeout past the deadline, eCancelled once the caller gave up.
         */
        interfaces::Unexpected refusal() const
        {
            return m_spent == interfaces::StatusCode::eCancelled ?
                       makeError(interfaces::StatusCode::eCancelled,
                                 "The caller gave up on the call while it waited for the simulation") :
                       makeError(interfaces::StatusCode::eTimeout,
                                 "The call's deadline passed while it waited for the simulation");
        }

        /**
         * @brief Check the budget once more, right before a lease is granted.
         * @return The refusal if the deadline passed or the caller gave up; no value otherwise.
         */
        std::optional<interfaces::Unexpected> refuseSpent()
        {
            if (!_isSpent())
            {
                return std::nullopt;
            }
            return refusal();
        }

    private:
        /** @brief How often a wait under a cancellable scope asks whether its caller gave up. */
        static constexpr std::chrono::milliseconds s_kCancellationPoll{ 10 };

        /** @brief Whether the budget is spent, recording why. Called without the waited lock. */
        bool _isSpent()
        {
            if (m_cancelled && m_cancelled())
            {
                m_spent = interfaces::StatusCode::eCancelled;
                return true;
            }
            if (m_deadline && std::chrono::steady_clock::now() >= *m_deadline)
            {
                m_spent = interfaces::StatusCode::eTimeout;
                return true;
            }
            return false;
        }

        std::optional<std::chrono::steady_clock::time_point> m_deadline;
        std::function<bool()> m_cancelled;
        std::optional<interfaces::StatusCode> m_spent;
    };

    /**
     * @brief Refuse an owner lease after close() began, once that close() has finished.
     * @details A close() that releases the stage refuses with "The simulation is closed", so the caller can use the
     * stage without it. One that keeps the stage, because a native participant failed to close and may still use it,
     * says to retry close(). The closing thread itself, such as a participant's close(), does not wait for its own
     * close().
     * @param[in,out] wait Bounds the wait for close() to finish; a wait that gives up refuses with its own failure.
     */
    interfaces::Unexpected _refuseClosedOwner(OwnerWait& wait)
    {
        if (_isClosingOnThisThread())
        {
            // A participant's close() runs while close() closes the others in reverse initialization order, so the
            // engine may already be closed; the participant reads what it needs in its last activation instead.
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "The simulation is closing; a participant's close() cannot use the stage through a context, "
                             "so read what it needs during its last activation");
        }
        const bool settled = ::isaacsim::usd::ovstage::blockingWait(
            [&]
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                return wait(m_closeSettled, lock, [&] { return m_closesInProgress == 0; });
            });
        if (!settled)
        {
            return wait.refusal();
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_stageReleased)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation is closed");
        }
        return makeError(interfaces::StatusCode::ePreconditionFailed,
                         "The simulation keeps its stage because a native participant failed to close; retry close()");
    }

    /**
     * @brief Close the host if closeAfterOwnerCalls() named the calling thread and it no longer holds an owner call.
     * Called as each owner call ends, without m_mutex.
     */
    void _closeIfDeferred()
    {
        auto closer = std::this_thread::get_id();
        if (m_deferredCloser.load() != closer || holdsOwnerCall() ||
            !m_deferredCloser.compare_exchange_strong(closer, std::thread::id{}))
        {
            return;
        }
        // Joining the workers may wait for a Python participant that needs an interpreter lock this thread holds.
        ::isaacsim::usd::ovstage::blockingWait([&] { static_cast<void>(close(false)); });
    }

    /** @brief Whether the calling thread holds an owner lease taken while nothing ran. Caller holds m_mutex. */
    bool _holdsIdleLease() const
    {
        return m_idleLeaseThreads.count(std::this_thread::get_id()) != 0;
    }

    /**
     * @brief Refuse a start on a thread that holds an owner lease taken while nothing ran, which the start would wait
     * for. Caller holds m_mutex.
     * @return The refusal, or no value.
     */
    std::optional<interfaces::Unexpected> _refuseStartUnderIdleLease() const
    {
        if (!_holdsIdleLease())
        {
            return std::nullopt;
        }
        return makeError(interfaces::StatusCode::ePreconditionFailed,
                         "The calling thread holds a context call on the simulation, which a start waits for; start "
                         "the run after the call returns");
    }

    /**
     * @brief Whether a run is in progress for an owner lease: the state is eRunning, pausing included, and the run has
     * not ended. A run reads ePaused only once no activation is open (see pause()), so a lease taken then never
     * coexists with an activation. Caller holds m_mutex.
     * @return True if a run is in progress.
     */
    bool _isRunInProgressLocked() const
    {
        return !m_control.getTerminalOutcome() && m_control.getState() == interfaces::SimulationState::eRunning;
    }

    /** @brief Whether the first start has not prepared and the simulation has not ended. Takes m_mutex. */
    bool _beforeFirstStart() const
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        return !m_prepared && !m_control.getTerminalOutcome();
    }

    /** @brief Register a call inside the store, taking m_mutex, or no value after close() has begun. */
    std::optional<StoreCall> _enterStoreLocked()
    {
        std::optional<StoreCall> call;
        std::lock_guard<std::mutex> lock(m_mutex);
        _enterStore(call);
        return call;
    }

    /** @brief Report whether the calling thread is inside a native participant call of this host. */
    bool _inNativeCall() const noexcept
    {
        return ::isaacsim::usd::ovstage::findActivationOf(this) == ::isaacsim::usd::ovstage::ActivationKind::eExclusive;
    }

    /**
     * @brief Acquire an input lease for an owner call, waiting for a publication in progress through the blocking-wait
     * hook, so a caller that holds an interpreter lock does not block a native participant that needs it.
     * @return The lease, or no value once the gate is closed.
     */
    std::optional<PublicationGate::Lease> _acquireInput()
    {
        OwnerWait unbounded(nullptr);
        return _acquireInput(unbounded);
    }

    /**
     * @brief Acquire an input lease for an owner lease as _acquireInput() does, waiting through @p wait.
     * @param[in,out] wait Bounds the wait.
     * @return The lease, or no value once the gate is closed or @p wait gave up (OwnerWait::gaveUp()).
     */
    std::optional<PublicationGate::Lease> _acquireInput(OwnerWait& wait)
    {
        auto& gate = m_control.getPublicationGate();
        if (auto lease = gate.tryAcquireInput())
        {
            return lease;
        }
        return ::isaacsim::usd::ovstage::blockingWait([&] { return gate.acquireInput(wait); });
    }

    /**
     * @brief Acquire an input lease for an owner lease (acquireOwner()) of a thread that holds none, as
     * _acquireInput(OwnerWait&) does, but after any publication waiting for the leases held
     * (PublicationGate::acquireOutsideInput()).
     * @param[in,out] wait Bounds the wait.
     * @return The lease, or no value once the gate is closed or @p wait gave up (OwnerWait::gaveUp()).
     */
    std::optional<PublicationGate::Lease> _acquireOutsideInput(OwnerWait& wait)
    {
        auto& gate = m_control.getPublicationGate();
        if (auto lease = gate.tryAcquireOutsideInput())
        {
            return lease;
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.waitForOutsideInput");
        return ::isaacsim::usd::ovstage::blockingWait([&] { return gate.acquireOutsideInput(wait); });
    }

    /**
     * @brief Wait for a publication that began before the gate closed, through the blocking-wait hook and @p wait.
     * @param[in,out] wait Bounds the wait.
     * @return False if @p wait gave up.
     */
    bool _waitForPublication(OwnerWait& wait)
    {
        return ::isaacsim::usd::ovstage::blockingWait(
            [&] { return m_control.getPublicationGate().waitForPublication(wait); });
    }

    /**
     * @brief Get the token of the participant's open activation, made on first use. Caller holds m_mutex.
     * @param[in,out] endpoint Endpoint of the participant.
     * @return The token, which expires when the activation completes or the run ends, or no value when no activation
     * is open.
     */
    std::optional<std::weak_ptr<const void>> _openActivationToken(Endpoint& endpoint)
    {
        if (!endpoint.active || m_control.getTerminalOutcome())
        {
            return std::nullopt;
        }
        if (!endpoint.activationToken)
        {
            endpoint.activationToken = std::make_shared<const char>('\0');
        }
        return std::weak_ptr<const void>(endpoint.activationToken);
    }

    /**
     * @brief Stage that activations of this host run over, or -1 for a store without one.
     * @details Fixed at the first start, before any activation, so an activation's thread reads it without m_mutex.
     */
    int64_t _activationStage() const
    {
        return m_nativeStage ? m_nativeStage->stageId : -1;
    }

    /**
     * @brief Make the failure of a call that names an identity no participant has.
     * @param[in] identity The identity.
     * @return eNotFound, naming the identity.
     */
    static interfaces::Unexpected _unknownParticipant(const std::string& identity)
    {
        return makeError(interfaces::StatusCode::eNotFound, "Unknown participant '" + identity + "'");
    }

    /**
     * @brief Get a view of the roster, write floor, run control and input queue that places dynamic participants.
     * Caller holds m_mutex while using it.
     * @return The view.
     */
    DynamicPlacement _placement() const
    {
        return DynamicPlacement(m_endpoints, m_floor, m_control, m_inputs);
    }

    /** @brief Resolve a valid host input time while holding m_mutex. */
    interfaces::Result<interfaces::Timestamp> _chooseInputTimeLocked(std::optional<interfaces::Timestamp> time) const
    {
        if (m_control.getTerminalOutcome())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended");
        }
        return m_inputs.chooseTime(time, m_mapping, m_floor);
    }

    /**
     * @brief Find the earliest unsealed input time, or no value when ordinal space is exhausted.
     * @details Before ordinary execution, time zero remains open. Caller holds m_mutex.
     */
    std::optional<interfaces::Timestamp> _nextInputTime() const
    {
        return m_inputs.computeNextTime(m_mapping, m_floor);
    }

    /**
     * @brief Record a scheduling change and wake the dispatcher, and the participants whose waits it may end: dynamic,
     * removed, admitted, and the one whose initialization turn it is. Caller holds m_mutex.
     */
    void _changed()
    {
        ++m_generation;
        m_changed.notify_one();
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->dynamic || endpoint->removing || endpoint->ready)
            {
                endpoint->changed.notify_all();
            }
        }
        if (m_initializationTurn < m_initializationOrder.size())
        {
            m_initializationOrder[m_initializationTurn]->changed.notify_all();
        }
        if (m_controlWaits)
        {
            m_controlWaits->notify();
        }
    }

    /** @brief Wake initialization and publication waiters whose floor has been reached. Caller holds m_mutex. */
    void _notifyProgress()
    {
        if (!m_floor)
        {
            return;
        }
        if (m_initializationTurn < m_initializationOrder.size())
        {
            auto& endpoint = *m_initializationOrder[m_initializationTurn];
            if (endpoint.initializationOrdinal && *m_floor + 1 >= *endpoint.initializationOrdinal)
            {
                endpoint.changed.notify_all();
            }
        }
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->removing || (endpoint->dynamic && !endpoint->initialized) ||
                (endpoint->acknowledging && *m_floor >= endpoint->outputOrdinal))
            {
                endpoint->changed.notify_all();
            }
        }
    }

    /**
     * @brief Suspend or resume a fixed-rate participant; a resumption moves a pending activation past sealed progress.
     * @details Takes m_mutex.
     */
    interfaces::Result<void> _setSuspended(const std::string& identity, bool suspended)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_control.getTerminalOutcome())
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "The simulation has ended");
        }
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->removing || endpoint->identity != identity)
            {
                continue;
            }
            if (endpoint->reactive)
            {
                return makeError(interfaces::StatusCode::eNotSupported, "Only fixed-rate participants can be suspended");
            }
            if (endpoint->suspended == suspended)
            {
                return {};
            }
            if (!suspended)
            {
                endpoint->rebase = true;
                // A participant still running its activation is moved when it requests the next one.
                if (endpoint->pending)
                {
                    auto rebased = rebaseTimeline(*endpoint, m_mapping, m_floor);
                    if (!rebased)
                    {
                        endpoint->rebase = false;
                        return rebased;
                    }
                }
            }
            endpoint->suspended = suspended;
            _changed();
            return {};
        }
        return _unknownParticipant(identity);
    }

    /**
     * @brief Holds off new idle owner leases while a start waits for the outstanding ones, so lease takers cannot
     * starve it. Construct and destroy it while holding m_mutex.
     */
    class PendingStart
    {
    public:
        /**
         * @brief Wait until no owner lease taken while nothing ran is outstanding, so a run never starts under a
         * caller that uses the stage outside it.
         * @details Owner leases are released without waiting for the simulation, so the wait ends.
         * @param[in,out] host Host to start.
         * @param[in,out] lock Lock of the host's m_mutex, released while waiting.
         */
        PendingStart(LocalExecution& host, std::unique_lock<std::mutex>& lock) : m_host(host)
        {
            ++m_host.m_pendingStarts;
            m_host.m_idleReleased.wait(lock, [&] { return m_host.m_idleOwners == 0; });
        }
        /** @brief Let idle owner leases proceed again, once the start has run. */
        ~PendingStart()
        {
            --m_host.m_pendingStarts;
            m_host.m_startsSettled.notify_all();
        }
        PendingStart(const PendingStart&) = delete;
        PendingStart& operator=(const PendingStart&) = delete;

    private:
        LocalExecution& m_host;
    };

    /** @brief Start execution under the scheduling lock. */
    interfaces::Result<std::optional<interfaces::Timestamp>> _start(std::optional<interfaces::Duration> duration)
    {
        // Validate before the first start takes exclusive use of the store, so a rejected start has no effect.
        auto target = m_control.checkStart(duration);
        if (!target)
        {
            return interfaces::Unexpected(target.getError());
        }
        if (!m_prepared)
        {
            auto configured = _prepare(target.getValue());
            if (!configured)
            {
                return interfaces::Unexpected(configured.getError());
            }
        }
        else if (target.getValue() && !m_mapping->getCycleEnd(*target.getValue()))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Step target cannot be scheduled");
        }
        auto accepted = m_control.startRun(duration);
        if (!accepted)
        {
            return interfaces::Unexpected(accepted.getError());
        }
        if (!m_prepared)
        {
            // Allocate before starting threads, so a started worker is always registered.
            m_hostThreads.reserve(m_hostThreads.size() + m_initializationOrder.size());
            for (auto* endpoint : m_initializationOrder)
            {
                if (endpoint->participant)
                {
                    endpoint->worker =
                        std::thread([this, endpoint] { ParticipantWorker<LocalExecution>(*this, *endpoint).run(); });
                    m_hostThreads.push_back(endpoint->worker.get_id());
                }
            }
            m_prepared = true;
            // Endpoints with an initialization activation open now.
            for (const auto& endpoint : m_endpoints)
            {
                endpoint->changed.notify_all();
            }
        }
        _changed();
        return accepted.getValue();
    }

    /**
     * @brief The earliest time the run in progress can stop at: the confirmed time, or the time step its sealed
     * output has reached, whichever is later. Caller holds m_mutex.
     */
    interfaces::Timestamp _earliestStop() const
    {
        auto earliest = m_control.getCurrentTime();
        if (m_floor && m_mapping)
        {
            // A floor still in the initial world has reached no time step.
            if (const auto point = m_mapping->getExecutionPoint(static_cast<int64_t>(*m_floor)))
            {
                earliest = std::max(earliest, point.getValue().time);
            }
        }
        return earliest;
    }

    /** @brief Whether any participant is in an activation. Caller holds m_mutex. */
    bool _isActivationOpenLocked() const
    {
        return std::any_of(m_endpoints.begin(), m_endpoints.end(),
                           [](const std::shared_ptr<Endpoint>& endpoint) { return endpoint->active; });
    }

    /**
     * @brief Pause a pausing run once no activation is open, and wake the waiters of the pause. Caller holds m_mutex.
     * @details While the run is pausing nothing is admitted or opened, so the open activations end and the dispatcher
     * settles the pause then. An activation admitted but not yet opened does not hold the pause; it opens once the run
     * runs again.
     */
    void _settlePauseLocked()
    {
        if (!_isActivationOpenLocked() && m_control.settlePause())
        {
            _withdrawRemovedAdmissionsLocked();
            _changed();
        }
    }

    /**
     * @brief Withdraw the activations admitted to participants being removed that have not opened, while nothing runs.
     * Caller holds m_mutex.
     * @details Nothing opens while paused, and such an activation has done no work, so the removal drops it instead of
     * waiting for the next start. Only fixed-rate participants are removed, so no reactive input is consumed.
     */
    void _withdrawRemovedAdmissionsLocked()
    {
        for (const auto& endpoint : m_endpoints)
        {
            if (!endpoint->removing || !endpoint->ready)
            {
                continue;
            }
            endpoint->ready = false;
            endpoint->inputs.reset();
            // It fails only once the run has ended, which ends the removal as well.
            static_cast<void>(m_control.activationCompleted(endpoint->identity));
            endpoint->changed.notify_all();
        }
    }

    /**
     * @brief Check a step write's payload against the store and copy it, before the step write itself is checked.
     * Takes m_mutex.
     * @param[in,out] endpoint Endpoint of the calling participant; its step columns keep their queries.
     * @param[in] payload Columns of the step write.
     * @param[out] outputs Receives one owned output per column.
     * @return No value once outputs hold the checked copies; otherwise the result that ends the step write: the
     * terminal outcome, or the failure.
     */
    std::optional<interfaces::Result<bool>> _copyStepPayload(Endpoint& endpoint,
                                                             const std::vector<interfaces::details::StagedColumn>& payload,
                                                             std::vector<Output>& outputs)
    {
        // Check the values before taking the lock, as write() does; close() waits for the registered call.
        std::optional<StoreCall> call;
        std::vector<interfaces::Query> queries;
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (auto terminal = m_control.getTerminalOutcome())
            {
                return *terminal;
            }
            // A participant with an initialization activation publishes its first output with it, once it opens.
            if (endpoint.initialization && !endpoint.active && !endpoint.started)
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed,
                                 "Participant '" + endpoint.identity + "' waits for its initialization activation first");
            }
            // Other application participants have no initialization activation to publish output with.
            if (!endpoint.active && !endpoint.started)
            {
                return makeError(interfaces::StatusCode::eNotSupported,
                                 "A first step write without an initialization activation publishes no output");
            }
            if (!endpoint.active)
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
            }
            // Reported before the store validates the columns, as a remote endpoint does.
            if (!endpoint.getOutputTime())
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "This activation has no output slot");
            }
            if (!_enterStore(call))
            {
                return makeError(interfaces::StatusCode::ePreconditionFailed, "Writes require an active activation");
            }
            endpoint.stepColumns.resize(payload.size());
            queries.reserve(payload.size());
            for (size_t index = 0; index < payload.size(); ++index)
            {
                const auto& column = payload[index];
                auto& [attribute, query] = endpoint.stepColumns[index];
                if (const auto* kept = interfaces::details::QueryAccess::pathList(query);
                    attribute != column.attribute || !kept || *kept != column.paths)
                {
                    attribute = column.attribute;
                    query = interfaces::Query(column.paths);
                }
                queries.push_back(query);
            }
        }
        for (size_t index = 0; index < payload.size(); ++index)
        {
            const auto& column = payload[index];
            const auto& query = queries[index];
            auto checked = m_store->checkWrite(query, column.attribute, column.values);
            if (!checked)
            {
                return interfaces::Unexpected(std::move(checked.getError()));
            }
            outputs.push_back(makeOwnedOutput(query, column.paths, column.attribute, column.values));
        }
        return std::nullopt;
    }

    /**
     * @brief Check a step write before it completes the current activation, so a rejected one keeps it. Caller holds
     * m_mutex.
     */
    interfaces::Result<void> _checkStep(Endpoint& endpoint,
                                        std::optional<interfaces::Timestamp> next,
                                        std::optional<interfaces::Timestamp> deadline)
    {
        // Requested or admitted but not yet delivered: the activation belongs to the previous step write.
        if (endpoint.pending || endpoint.ready)
        {
            return makeError(
                interfaces::StatusCode::ePreconditionFailed, "The previous step write still waits for its activation");
        }
        // An initializing participant's first step write ends its initialization activation, so it waits for it.
        if (endpoint.initialization && !endpoint.started && !endpoint.active)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed,
                             "Participant '" + endpoint.identity + "' waits for its initialization activation first");
        }
        // The first step write has no previous activation for a deadline to follow.
        if (deadline && endpoint.started)
        {
            auto valid = endpoint.activations->validateDeadline(*deadline);
            if (!valid.hasValue())
            {
                return interfaces::Unexpected(std::move(valid.getError()));
            }
        }
        if (next)
        {
            if (endpoint.started ? *next <= endpoint.localTime.load() : *next != 0)
            {
                return makeError(
                    interfaces::StatusCode::eInvalidArgument, "Activation times must start at zero and then increase");
            }
            auto offset = endpoint.offset;
            if (endpoint.joining)
            {
                // A joining view starts local time zero in a later segment. Validate that prospective placement
                // without committing its timeline, so a rejected first request can be corrected and retried.
                auto coordinate = _placement().computeFutureCoordinate(endpoint, *m_mapping);
                if (!coordinate)
                {
                    return interfaces::Unexpected(coordinate.getError());
                }
                offset = coordinate.getValue().time;
            }
            if (*next > std::numeric_limits<interfaces::Timestamp>::max() - offset ||
                (m_mapping && !m_mapping->getOrdinal({ *next + offset, endpoint.position })))
            {
                return makeError(interfaces::StatusCode::eInvalidArgument, "Activation time cannot be scheduled");
            }
        }
        return {};
    }

    /** @brief Body of writeStep() and step(); deadline is the reactive deadline in simulation time. */
    interfaces::Result<bool> _writeStep(std::unique_lock<std::mutex>& lock,
                                        Endpoint& endpoint,
                                        std::optional<interfaces::Timestamp> next,
                                        std::optional<interfaces::Timestamp> deadline)
    {
        if (auto terminal = m_control.getTerminalOutcome())
        {
            return *terminal;
        }
        if (endpoint.removing && !endpoint.active && !endpoint.ready)
        {
            return false;
        }
        // Reject invalid requests before completing the current activation, so the caller keeps it.
        auto valid = _checkStep(endpoint, next, deadline);
        if (!valid)
        {
            return interfaces::Unexpected(std::move(valid.getError()));
        }
        // The first step write declares initial progress; there is no previous activation for a deadline to follow.
        if (!endpoint.started)
        {
            deadline.reset();
        }
        if (endpoint.retired)
        {
            return makeRemovedError();
        }
        if (endpoint.joining)
        {
            auto coordinate = _placement().computeFutureCoordinate(endpoint, *m_mapping);
            if (!coordinate)
            {
                return interfaces::Unexpected(coordinate.getError());
            }
            endpoint.offset = coordinate.getValue().time;
            endpoint.moves.emplace_back(0, endpoint.offset);
            endpoint.joining = false;
        }
        const auto completedOrdinal = endpoint.active ? std::optional<uint64_t>(endpoint.outputOrdinal) : std::nullopt;
        auto completed = _completeActivation(endpoint);
        if (!completed)
        {
            // The run control refuses once the run ended, also when that happens after the check above; the call
            // then reports the run's outcome as it does there: false after a stop, or the failure.
            if (auto terminal = m_control.getTerminalOutcome())
            {
                return *terminal;
            }
            return interfaces::Unexpected(completed.getError());
        }
        if (deadline)
        {
            auto pending = endpoint.activations->setDeadline(deadline);
            if (!pending)
            {
                return interfaces::Unexpected(pending.getError());
            }
        }
        endpoint.requested = next;
        if (endpoint.rebase)
        {
            auto rebased = rebaseTimeline(endpoint, m_mapping, m_floor);
            if (!rebased)
            {
                return interfaces::Unexpected(rebased.getError());
            }
        }
        endpoint.acknowledging = completedOrdinal.has_value() && endpoint.view;
        endpoint.pending = !endpoint.removing;
        _changed();
        endpoint.changed.notify_all();
        if (completedOrdinal && endpoint.view)
        {
            auto acknowledged = _awaitAcknowledgement(lock, endpoint, *completedOrdinal);
            if (!acknowledged)
            {
                return interfaces::Unexpected(acknowledged.getError());
            }
        }
        return true;
    }

    /**
     * @brief Complete the open activation or initialization, handing its staged writes over for publication, or
     * declare the initial progress of a participant's first step write. Caller holds m_mutex.
     * @param[in,out] endpoint Endpoint of the participant that sent the step write.
     * @return Success, or the failure of the run control.
     */
    interfaces::Result<void> _completeActivation(Endpoint& endpoint)
    {
        if (endpoint.active && endpoint.initialization && isInitializing(endpoint))
        {
            // An application participant's initialization ends with its first step write, which also declares its
            // initial progress; native participants end theirs on their worker.
            auto initialized = m_control.confirmInitialProgress(endpoint.identity);
            if (!initialized)
            {
                return initialized;
            }
            if (!endpoint.outputs.empty())
            {
                endpoint.publication = std::move(endpoint.outputs);
                endpoint.outputs.clear();
                endpoint.publicationOrdinal = endpoint.outputOrdinal;
            }
            endpoint.written.clear();
            endpoint.inputs.reset();
            endpoint.initializationWrites.reset();
            endpoint.active = false;
            endpoint.activationToken.reset();
            endpoint.initialized = true;
            endpoint.started = true;
            ++m_initializationTurn;
            _notifyProgress();
        }
        else if (endpoint.active)
        {
            if (!endpoint.outputs.empty())
            {
                endpoint.publication = std::move(endpoint.outputs);
                endpoint.outputs.clear();
                endpoint.publicationOrdinal = endpoint.outputOrdinal;
            }
            // Native output is already stored, sealed and routed.
            if (endpoint.native)
            {
                endpoint.previousOutputOrdinal = endpoint.outputOrdinal;
            }
            endpoint.written.clear();
            endpoint.inputs.reset();
            auto completed = m_control.activationCompleted(endpoint.identity);
            if (!completed)
            {
                return completed;
            }
            endpoint.active = false;
            endpoint.activationThread = {};
            endpoint.activationToken.reset();
            m_lastCompleted = std::max(m_lastCompleted, endpoint.time.load());
        }
        else if (!endpoint.started)
        {
            auto initialized = m_control.confirmInitialProgress(endpoint.identity);
            if (!initialized)
            {
                return initialized;
            }
            endpoint.started = true;
        }
        return {};
    }

    /**
     * @brief Wait until a view participant's completed output is sealed, then acknowledge its publication outside
     * the lock. Caller holds lock.
     * @param[in,out] lock Scheduler lock, released while the view acknowledges.
     * @param[in,out] endpoint Endpoint of the view participant.
     * @param[in] completedOrdinal Output ordinal of the completed activation.
     * @return Success, also once the run ended before the output was sealed, or the view's failure.
     */
    interfaces::Result<void> _awaitAcknowledgement(std::unique_lock<std::mutex>& lock,
                                                   Endpoint& endpoint,
                                                   uint64_t completedOrdinal)
    {
        endpoint.changed.wait(
            lock, [&] { return (m_floor && *m_floor >= completedOrdinal) || m_control.getTerminalOutcome(); });
        if (m_floor && *m_floor >= completedOrdinal)
        {
            lock.unlock();
            auto acknowledged = callGuarded(endpoint, [&] { return endpoint.view->onPublished(); });
            lock.lock();
            if (!acknowledged)
            {
                return acknowledged;
            }
        }
        endpoint.acknowledging = false;
        endpoint.changed.notify_all();
        _changed();
        return {};
    }

    /** @brief Body of waitForActivation() and step(). */
    interfaces::Result<interfaces::details::ActivationReply> _awaitActivation(std::unique_lock<std::mutex>& lock,
                                                                              Endpoint& endpoint,
                                                                              std::chrono::steady_clock::time_point until,
                                                                              const std::atomic<bool>* closed)
    {
        using interfaces::details::ActivationOutcome;
        using interfaces::details::ActivationReply;
        const auto stopped = [&]() -> interfaces::Result<ActivationReply>
        {
            auto terminal = *m_control.getTerminalOutcome();
            if (!terminal)
            {
                return interfaces::Unexpected(std::move(terminal.getError()));
            }
            return ActivationReply{ ActivationOutcome::eStopped, endpoint.localTime.load(),
                                    endpoint.activationEpoch.load() };
        };
        const auto removed = [&]() -> interfaces::Result<ActivationReply>
        {
            return endpoint.participant ?
                       interfaces::Result<ActivationReply>(ActivationReply{ ActivationOutcome::eStopped }) :
                       interfaces::Result<ActivationReply>(makeRemovedError());
        };
        if (m_control.getTerminalOutcome())
        {
            return stopped();
        }
        if (endpoint.retired || (endpoint.removing && !endpoint.ready && !endpoint.active))
        {
            return removed();
        }
        if (endpoint.active)
        {
            return ActivationReply{ ActivationOutcome::eActivation, endpoint.localTime.load(),
                                    endpoint.activationEpoch.load() };
        }
        // An initialization activation is not requested by a step write; the dispatcher opens it in turn.
        if (!endpoint.pending && !endpoint.ready && !(endpoint.initialization && !endpoint.started))
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "No step write waits for an activation");
        }
        // An activation admitted before a pause opens once the run runs again; a removal while paused withdraws it.
        const auto done = [&]
        {
            return (endpoint.ready && m_control.isAdmitting()) || (endpoint.removing && !endpoint.ready) ||
                   endpoint.retired || m_control.getTerminalOutcome().has_value() || (closed && closed->load());
        };
        if (until == std::chrono::steady_clock::time_point::max())
        {
            endpoint.changed.wait(lock, done);
        }
        else if (!endpoint.changed.wait_until(lock, until, done))
        {
            return ActivationReply{};
        }
        if (m_control.getTerminalOutcome())
        {
            return stopped();
        }
        if (endpoint.retired || (endpoint.removing && !endpoint.ready))
        {
            return removed();
        }
        if (closed && closed->load())
        {
            return makeClosedError(&endpoint);
        }
        endpoint.activationThread = std::this_thread::get_id();
        endpoint.ready = false;
        endpoint.active = true;
        return ActivationReply{ ActivationOutcome::eActivation, endpoint.localTime.load(),
                                endpoint.activationEpoch.load() };
    }

    /**
     * @brief Validate an attachment. Caller holds m_mutex.
     * @param[in] endpoint Endpoint to attach.
     * @return Whether the attachment is dynamic, made after the first start; or the attachment error that
     * attachParticipant() documents.
     */
    interfaces::Result<bool> _checkAttachable(const Endpoint& endpoint) const
    {
        const auto state = m_control.getState();
        if (state != interfaces::SimulationState::ePaused && state != interfaces::SimulationState::eRunning)
        {
            return makeError(interfaces::StatusCode::ePreconditionFailed, "Attach on a created nonterminal simulation");
        }
        if (m_prepared)
        {
            if (endpoint.reactive || endpoint.initialization ||
                (endpoint.participant && getNativeCapability(*endpoint.participant)))
            {
                return makeError(interfaces::StatusCode::eNotSupported,
                                 "Dynamic attachment supports fixed-rate application and view participants");
            }
            if (std::any_of(m_endpoints.begin(), m_endpoints.end(),
                            [](const auto& item) { return !item->dynamic && !item->started; }))
            {
                return makeError(
                    interfaces::StatusCode::ePreconditionFailed, "Existing participant startup is incomplete");
            }
        }
        if (endpoint.view && !m_viewFactory)
        {
            return makeError(interfaces::StatusCode::eNotSupported, "This host does not provide simulation views");
        }
        if (!endpoint.position || endpoint.position > std::numeric_limits<uint32_t>::max() - 2 ||
            (!endpoint.reactive && !endpoint.producers.empty()))
        {
            return makeError(
                interfaces::StatusCode::eInvalidArgument, "Invalid pipeline position or reactive producer selection");
        }
        if (m_usedIdentities.count(endpoint.identity))
        {
            return makeError(interfaces::StatusCode::eAlreadyExists, "Participant identity cannot be reused");
        }
        if (endpoint.participant && m_participantInstances.count(endpoint.participant.get()))
        {
            return makeError(
                interfaces::StatusCode::eAlreadyExists, "Participant instance is attached or awaiting cleanup");
        }
        if (std::any_of(m_endpoints.begin(), m_endpoints.end(),
                        [&](const auto& existing) { return existing->position == endpoint.position; }))
        {
            return makeError(interfaces::StatusCode::eAlreadyExists, "Pipeline position is already attached");
        }
        return m_prepared;
    }

    /**
     * @brief Attach a participant after checking it, planning the mapping growth and initialization a dynamic
     * attachment needs. Takes m_mutex.
     * @param[in] endpoint Endpoint to attach.
     * @param[in] outputRate Optional output grid for this endpoint.
     * @return Success, or the attachment errors that attach() documents.
     */
    interfaces::Result<void> _add(std::shared_ptr<Endpoint> endpoint, std::optional<interfaces::RationalRate> outputRate)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.attachParticipant");
        std::lock_guard<std::mutex> lock(m_mutex);
        auto period = interfaces::details::progression::normalizeOutputRate(outputRate);
        if (!period)
        {
            return interfaces::Unexpected(period.getError());
        }
        endpoint->outputRate = outputRate;
        endpoint->outputPeriod = period.getValue();
        auto attachable = _checkAttachable(*endpoint);
        if (!attachable)
        {
            return interfaces::Unexpected(attachable.getError());
        }
        endpoint->dynamic = attachable.getValue();
        endpoint->joining = endpoint->dynamic;
        std::optional<OrdinalMapping> candidate;
        if (endpoint->dynamic)
        {
            auto planned = _placement().planMapping(*m_mapping, endpoint->position);
            if (!planned)
            {
                return interfaces::Unexpected(planned.getError());
            }
            candidate = std::move(planned.getValue());
        }
        if (endpoint->dynamic && endpoint->participant)
        {
            auto reserved = _placement().reserveInitialization(*endpoint, *candidate);
            if (!reserved)
            {
                return reserved;
            }
        }
        auto registered = _register(std::move(endpoint), std::move(candidate));
        if (!registered)
        {
            return registered;
        }
        _changed();
        return {};
    }

    /**
     * @brief Register a checked attachment: reserve its roster entries, register it with the run control, start the
     * worker of a dynamic host participant, and commit a grown mapping. Caller holds m_mutex.
     * @details Every step that can fail comes before the worker starts, and a failure rolls back the earlier ones.
     * @param[in] endpoint Endpoint to attach.
     * @param[in] candidate Mapping planned for a dynamic attachment, or no value.
     * @return Success, the run control's refusal, or eInternalError if a reservation or the worker cannot be
     * created.
     */
    interfaces::Result<void> _register(std::shared_ptr<Endpoint> endpoint, std::optional<OrdinalMapping> candidate)
    {
        bool identityInserted = false;
        bool instanceInserted = false;
        bool controlAttached = false;
        const auto rollback = [&]
        {
            if (controlAttached)
            {
                (void)m_control.detach(endpoint->identity);
            }
            if (instanceInserted)
            {
                m_participantInstances.erase(endpoint->participant.get());
            }
            if (identityInserted)
            {
                m_usedIdentities.erase(endpoint->identity);
            }
        };
        try
        {
            // Allocate every roster entry before registering an obligation or starting a worker.
            m_endpoints.reserve(m_endpoints.size() + 1);
            if (endpoint->dynamic && endpoint->participant)
            {
                m_initializationOrder.reserve(m_initializationOrder.size() + 1);
                m_hostThreads.reserve(m_hostThreads.size() + 1);
            }
            identityInserted = m_usedIdentities.insert(endpoint->identity).second;
            if (endpoint->participant)
            {
                instanceInserted = m_participantInstances.insert(endpoint->participant.get()).second;
            }
            // Participants that initialize start their clocks only when their own initialization is admitted.
            auto result = endpoint->dynamic ?
                              m_control.attachDynamic(endpoint->identity, bool(endpoint->participant)) :
                              m_control.attach(endpoint->identity, endpoint->participant || endpoint->initialization);
            if (!result)
            {
                rollback();
                return result;
            }
            controlAttached = true;
            if (endpoint->dynamic && endpoint->participant)
            {
                endpoint->worker = std::thread([this, retained = endpoint]
                                               { ParticipantWorker<LocalExecution>(*this, *retained).run(); });
                m_initializationOrder.push_back(endpoint.get());
                m_hostThreads.push_back(endpoint->worker.get_id());
            }
            if (candidate)
            {
                // Every fallible operation finished. Readers and new workers share this commit under m_mutex.
                m_mapping = std::move(*candidate);
                m_store->recordTimeMapping(*m_mapping);
                for (const auto& existing : m_endpoints)
                {
                    if (existing->activations)
                    {
                        existing->activations->updateMapping(*m_mapping);
                    }
                }
            }
            m_endpoints.push_back(std::move(endpoint));
        }
        catch (const std::exception& exception)
        {
            // Reservation, registration and worker creation can throw; nothing after worker creation does, so no
            // started worker is left behind. Failed registration leaves no owner reservation, control obligation,
            // or mapping segment behind.
            rollback();
            return makeError(interfaces::StatusCode::eInternalError,
                             "Could not attach participant: " + std::string(exception.what()));
        }
        return {};
    }

    /**
     * @brief Validate the configuration and reserve ordinals at the first start. Caller holds m_mutex.
     * @details Ordinals continue from the store's write floor: one initialization ordinal per native participant and
     * per application participant with an initialization activation, in ascending position, then the ordinary
     * (time, position) ordinals. Once the configuration is valid, the stage population each native participant named
     * is applied, in ascending position, and the ordinals are planned again from the floor it leaves.
     */
    interfaces::Result<void> _prepare(std::optional<interfaces::Timestamp> target)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.prepare");
        auto count = _countRoles();
        if (!count)
        {
            return interfaces::Unexpected(count.getError());
        }
        auto order = _sortInitializationOrder();
        // Attachment checked the capabilities against the store, but the store decides again here.
        const auto stage = m_store->getNativeStage();
        for (const auto* endpoint : order)
        {
            if (endpoint->participant &&
                !isDrivable(endpoint->view, getNativeCapability(*endpoint->participant), stage.has_value()))
            {
                return makeError(interfaces::StatusCode::eNotSupported,
                                 "Participant " + endpoint->identity +
                                     " implements only IOrdinalParticipant, which needs an OVStage store");
            }
        }
        auto floor = m_store->getWriteFloor();
        if (!floor)
        {
            return interfaces::Unexpected(floor.getError());
        }
        auto planned = _planMapping(floor.getValue(), count.getValue(), order.size(), target);
        if (!planned)
        {
            return interfaces::Unexpected(planned.getError());
        }
        auto applied = _applyPopulations(order, stage.has_value());
        if (!applied)
        {
            return applied;
        }
        // Exclusive use comes last, so a rejected configuration leaves the store unchanged; a population applied above
        // remains if exclusive use is refused, which a later start then finds applied.
        auto exclusive = m_store->beginExclusiveUse();
        if (!exclusive)
        {
            return exclusive;
        }
        if (stage)
        {
            m_commandsStarted.store(true, std::memory_order_release);
        }
        auto sealed = m_store->getWriteFloor();
        if (!sealed)
        {
            return interfaces::Unexpected(sealed.getError());
        }
        if (sealed.getValue() != floor.getValue())
        {
            // The populations applied above, or another writer before exclusive use began, advanced the floor; plan
            // from the sealed floor.
            auto replanned = _planMapping(sealed.getValue(), count.getValue(), order.size(), target);
            if (!replanned)
            {
                return interfaces::Unexpected(replanned.getError());
            }
            m_mapping = replanned.getValue();
        }
        else
        {
            m_mapping = planned.getValue();
        }
        m_store->recordTimeMapping(*m_mapping);
        _commitPreparation(std::move(order), sealed.getValue(), stage);
        return {};
    }

    /**
     * @brief Count the pipeline positions of the configured roster and check its reactive trigger producers. Caller
     * holds m_mutex.
     * @return The number of positions per time step, max(position) + 2; or eNotFound if a reactive trigger names an
     * unknown producer.
     */
    interfaces::Result<uint32_t> _countRoles() const
    {
        uint32_t count = 1;
        for (const auto& endpoint : m_endpoints)
        {
            count = std::max(count, endpoint->position + 1);
            for (const auto& producer : endpoint->producers)
            {
                if (std::none_of(m_endpoints.begin(), m_endpoints.end(),
                                 [&](const auto& item) { return item->identity == producer; }))
                {
                    return makeError(interfaces::StatusCode::eNotFound, "Unknown reactive trigger producer");
                }
            }
        }
        // The last position is the control participant's, which no local participant takes: N = max(position) + 2.
        ++count;
        return count;
    }

    /**
     * @brief Get the participants that initialize, native participants and those with an initialization activation,
     * in ascending position. Caller holds m_mutex.
     * @return The participants, in initialization order.
     */
    std::vector<Endpoint*> _sortInitializationOrder() const
    {
        std::vector<Endpoint*> order;
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->participant || endpoint->initialization)
            {
                order.push_back(endpoint.get());
            }
        }
        std::sort(order.begin(), order.end(),
                  [](const Endpoint* left, const Endpoint* right) { return left->position < right->position; });
        return order;
    }

    /**
     * @brief Plan the ordinal mapping of the first start from a write floor. Caller holds m_mutex.
     * @details Ordinals continue from a floor; input staged before they existed, and the run target, must have one.
     * @param[in] from Write floor the ordinals continue from.
     * @param[in] count Number of pipeline positions per time step.
     * @param[in] initializations Number of reserved initialization ordinals.
     * @param[in] target Absolute target of a bounded run, or no value.
     * @return The mapping, or eInvalidArgument if the ordering, a staged input time or the target cannot be
     * represented.
     */
    interfaces::Result<OrdinalMapping> _planMapping(uint64_t from,
                                                    uint32_t count,
                                                    size_t initializations,
                                                    std::optional<interfaces::Timestamp> target) const
    {
        if (from > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()) - initializations - 2)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Pipeline ordering cannot be represented");
        }
        // The epoch floor F is the last ordinal used so far; the initial world is F + 1 and time zero F + 2.
        auto mapping = OrdinalMapping::create(count, static_cast<int64_t>(from + initializations) + 2);
        if (!mapping)
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Pipeline ordering cannot be represented");
        }
        if (const auto latestInput = m_inputs.getLatestTime();
            latestInput && !mapping.getValue().getOrdinal({ *latestInput, 0 }))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument,
                             "Input time " + std::to_string(*latestInput) + " cannot be scheduled");
        }
        if (target && !mapping.getValue().getCycleEnd(*target))
        {
            return makeError(interfaces::StatusCode::eInvalidArgument, "Step target cannot be scheduled");
        }
        return mapping.getValue();
    }

    /**
     * @brief Apply the stage population each native participant named, in initialization order. Caller holds
     * m_mutex.
     * @details Once the configuration is valid, native participants' stage populations land, sealed, below the floor
     * that initialization ordinals continue from, so they are input; the sealed floor replans past them.
     * @param[in] order Participants in initialization order.
     * @param[in] hasStage True if the store is an OVStage stage; otherwise no population is applied.
     * @return Success, or the first population failure, attributed to its participant.
     */
    interfaces::Result<void> _applyPopulations(const std::vector<Endpoint*>& order, bool hasStage)
    {
        for (const auto* endpoint : order)
        {
            if (!hasStage || endpoint->population.empty())
            {
                continue;
            }
            auto applied = callGuarded(*endpoint, [&] { return m_store->applyPopulation(endpoint->population); });
            if (!applied)
            {
                return applied;
            }
        }
        return {};
    }

    /**
     * @brief Record the sealed floor, reserve initialization ordinals in order and select native fast paths, once the
     * first start has taken exclusive use. Caller holds m_mutex and has set m_mapping.
     * @param[in] order Participants in initialization order.
     * @param[in] floor Sealed write floor the initialization ordinals follow.
     * @param[in] stage Native stage of the store, if it is an OVStage stage.
     */
    void _commitPreparation(std::vector<Endpoint*> order,
                            uint64_t floor,
                            const std::optional<::isaacsim::common::ovstage::NativeStage>& stage)
    {
        m_floor = floor;
        // No worker runs yet, so no election can race the reset.
        m_journalProducer.store(0);
        for (size_t index = 0; index < order.size(); ++index)
        {
            order[index]->initializationOrdinal = floor + 1 + index;
            if (stage && order[index]->participant)
            {
                order[index]->native = getNativeCapability(*order[index]->participant);
            }
        }
        m_nativeStage = stage;
        for (const auto& endpoint : m_endpoints)
        {
            if (endpoint->reactive)
            {
                endpoint->activations.emplace(*m_mapping, endpoint->position);
            }
        }
        m_initializationOrder = std::move(order);
    }

    /**
     * @brief Take the lease a participant call needs, outside m_mutex: a context's read holds an input lease while it
     * waits for m_mutex.
     * @details A native participant writes the store directly, so it needs exclusive use; any other participant
     * only reads it.
     * @return The lease, or an empty optional once the gate has closed.
     */
    std::optional<PublicationGate::Lease> _lease(const Endpoint& endpoint)
    {
        auto& gate = m_control.getPublicationGate();
        return endpoint.native ? gate.acquirePublication() : gate.acquireInput();
    }

    /** @brief Remove this exiting worker's id, which the system may reuse for an unrelated thread. */
    void _forgetHostThread()
    {
        const auto self = std::this_thread::get_id();
        std::lock_guard<std::mutex> lock(m_mutex);
        m_hostThreads.erase(std::remove(m_hostThreads.begin(), m_hostThreads.end(), self), m_hostThreads.end());
    }

    /**
     * @brief Record a floor already advanced in the store by a writer's seal. Caller holds m_mutex.
     * @details A writer seals its output in the store while it still holds the publication lease, so a context's
     * reads, which use the store's floor, never see the floor below retained output; the dispatcher catches up here.
     */
    interfaces::Result<void> _raiseFloor(uint64_t ordinal)
    {
        if (ordinal <= *m_floor)
        {
            return {};
        }
        m_floor = ordinal;
        _notifyProgress();
        // Confirm before waking control waits: their probes read confirmed time without m_mutex.
        auto confirmed = _confirmFloor();
        _changed();
        return confirmed;
    }

    /**
     * @brief The lowest ordinal a participant may still read at or write above, or no value. Caller holds m_mutex.
     * @details Staged output keeps the floor below its ordinal. Otherwise an uninitialized native participant
     * promises its initialization input, an active participant its current input, a participant before its first
     * step the input of time zero, and a pending participant the input of its next activation. An idle reactive
     * participant promises nothing: whatever triggers it is itself bounded. Nor does a suspended pending participant,
     * which is moved past sealed progress when it is resumed.
     */
    std::optional<uint64_t> _promise(const Endpoint& endpoint) const
    {
        if (endpoint.joining)
        {
            return std::nullopt;
        }
        std::optional<uint64_t> promise;
        const auto bound = [&](uint64_t value) { promise = promise ? std::min(*promise, value) : value; };
        if (!endpoint.publication.empty())
        {
            bound(endpoint.publicationOrdinal - 1);
        }
        if (isInitializing(endpoint))
        {
            bound(*endpoint.initializationOrdinal - 1);
        }
        else if (endpoint.active || endpoint.ready)
        {
            bound(endpoint.inputOrdinal);
        }
        else if (endpoint.removing)
        {
            return promise;
        }
        else if (!endpoint.started || !endpoint.pending)
        {
            bound(static_cast<uint64_t>(
                m_mapping
                    ->getPredecessor({ endpoint.started ? endpoint.time.load() : endpoint.offset, endpoint.position })
                    .getValue()));
        }
        else if (endpoint.reactive)
        {
            if (const auto next = endpoint.activations->getNextTime())
            {
                if (auto input = m_mapping->getPredecessor({ *next, endpoint.position }))
                {
                    bound(static_cast<uint64_t>(input.getValue()));
                }
            }
        }
        else if (endpoint.requested && !endpoint.suspended)
        {
            if (auto input = m_mapping->getPredecessor({ *endpoint.requested + endpoint.offset, endpoint.position }))
            {
                bound(static_cast<uint64_t>(input.getValue()));
            }
        }
        return promise;
    }

    /** @brief Confirm the simulation time fully covered by the write floor. Caller holds m_mutex. */
    interfaces::Result<void> _confirmFloor()
    {
        if (m_control.getState() != interfaces::SimulationState::eRunning)
        {
            return {};
        }
        auto point = m_mapping->getExecutionPoint(static_cast<int64_t>(*m_floor));
        if (!point)
        {
            return {};
        }
        auto time = point.getValue().time;
        // A time is complete only once its last pipeline position is sealed.
        const auto roles = m_mapping->getRoleCount(time);
        if (!roles)
        {
            return interfaces::Unexpected(roles.getError());
        }
        if (point.getValue().position + 1 != roles.getValue())
        {
            if (time == 0)
            {
                return {};
            }
            --time;
        }
        if (time <= m_control.getCurrentTime())
        {
            return {};
        }
        if (const auto target = m_control.getTarget(); target && time > *target)
        {
            time = *target;
        }
        auto confirmed = m_control.confirmProgress(time);
        // Before every participant has declared initial progress, time is not confirmed yet.
        if (!confirmed && !m_control.getTerminalOutcome() &&
            confirmed.getError().code == interfaces::StatusCode::ePreconditionFailed)
        {
            return {};
        }
        return confirmed;
    }

    /** @brief Store one participant output or single-column owner input at its assigned ordinal. */
    interfaces::Result<void> _storeOutput(const Output& output, uint64_t ordinal)
    {
        if (output.kind == Output::Kind::eClone)
        {
            return m_store->clone(output.source, output.paths, ordinal);
        }
        if (output.kind == Output::Kind::eRemove)
        {
            return m_store->removePrims(output.paths, ordinal);
        }
        return m_store->write(output.query, output.attribute, output.values, ordinal);
    }

    /**
     * @brief Publish the staged output with the lowest ordinal if the floor has reached the ordinal below it.
     * @details Takes the publication lease, which waits for every active participant's input lease, writes and
     * seals the output, and routes the publication to reactive consumers. Caller holds lock; it is released while
     * waiting and writing.
     * @return True if something was published.
     */
    interfaces::Result<bool> _publish(std::unique_lock<std::mutex>& lock)
    {
        Endpoint* owner = nullptr;
        const auto ordinal = _findNextPublication(owner);
        if (!ordinal || *ordinal != *m_floor + 1)
        {
            return false;
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.publish");
        std::vector<Output> batch;
        std::vector<ScheduledInput> inputs;
        if (owner)
        {
            batch.swap(owner->publication);
            owner->publishing = true;
        }
        else
        {
            inputs = m_inputs.takeEarliest(*ordinal);
        }
        lock.unlock();
        auto publication = m_control.getPublicationGate().acquirePublication();
        if (!publication)
        {
            lock.lock();
            if (!owner)
            {
                m_inputs.finishPublishing();
            }
            return false;
        }
        auto written = _writePublication(batch, inputs, *ordinal);
        if (!written)
        {
            auto failure = std::move(written.getError());
            if (owner)
            {
                failure.details.insert_or_assign("participant", owner->identity);
            }
            // Keep the failed ordinal unsealed. The dispatcher stops the run on publication errors.
            publication.reset();
            lock.lock();
            return interfaces::Unexpected(std::move(failure));
        }
        // Seal before releasing the lease, so a context's read never sees the floor below the retained output.
        auto sealed = m_store->sealStoreWrites(*ordinal);
        publication.reset();
        lock.lock();
        if (!owner)
        {
            m_inputs.finishPublishing();
        }
        if (!sealed)
        {
            return interfaces::Unexpected(sealed.getError());
        }
        auto raised = _raiseFloor(*ordinal);
        if (!raised)
        {
            return interfaces::Unexpected(raised.getError());
        }
        if (owner)
        {
            owner->publishing = false;
            owner->changed.notify_all();
            auto routed = _route(*owner, *ordinal);
            if (!routed)
            {
                return interfaces::Unexpected(routed.getError());
            }
        }
        return true;
    }

    /**
     * @brief Find the staged output or owner input with the lowest ordinal. Caller holds m_mutex.
     * @param[out] owner Set to the participant whose output it is, or null for owner input.
     * @return Its ordinal, or no value if nothing is staged.
     */
    std::optional<uint64_t> _findNextPublication(Endpoint*& owner) const
    {
        std::optional<uint64_t> ordinal;
        for (const auto& endpoint : m_endpoints)
        {
            if (!endpoint->publication.empty() && (!ordinal || endpoint->publicationOrdinal < *ordinal))
            {
                owner = endpoint.get();
                ordinal = endpoint->publicationOrdinal;
            }
        }
        if (!m_inputs.isEmpty())
        {
            const auto input = m_inputs.getEarliestOrdinal(*m_mapping);
            if (!ordinal || input < *ordinal)
            {
                owner = nullptr;
                ordinal = input;
            }
        }
        return ordinal;
    }

    /**
     * @brief Write one publication to the store at its ordinal, without sealing it. Caller holds the publication
     * lease and not m_mutex.
     * @param[in] batch Participant output, or empty for owner input.
     * @param[in] inputs Owner input requests, or empty for participant output.
     * @param[in] ordinal Ordinal of the publication.
     * @return Success, or the first store failure; later writes are skipped.
     */
    interfaces::Result<void> _writePublication(const std::vector<Output>& batch,
                                               const std::vector<ScheduledInput>& inputs,
                                               uint64_t ordinal)
    {
        interfaces::Result<void> written;
        for (const auto& output : batch)
        {
            written = _storeOutput(output, ordinal);
            if (!written)
            {
                return written;
            }
        }
        for (const auto& input : inputs)
        {
            if (const auto* single = std::get_if<Output>(&input))
            {
                written = _storeOutput(*single, ordinal);
            }
            else
            {
                written = m_store->writeBatch(std::get<std::vector<interfaces::AttributeWrite>>(input), ordinal);
            }
            if (!written)
            {
                return written;
            }
        }
        return written;
    }

    /**
     * @brief Trigger the reactive consumers of a producer that published at an ordinal. Caller holds m_mutex.
     * @details Initialization output precedes time zero, where every reactive participant activates anyway. Each
     * consumer also receives the timeline moves the producer knows of: a move it has not seen increases its epoch, so
     * the change lands on the activation this output triggers. Taking the larger count per source counts each move
     * once, in chains and cycles.
     */
    interfaces::Result<void> _route(const Endpoint& producer, uint64_t ordinal)
    {
        auto point = m_mapping->getExecutionPoint(static_cast<int64_t>(ordinal));
        if (!point)
        {
            return {};
        }
        for (const auto& consumer : m_endpoints)
        {
            if (triggers(producer, *consumer))
            {
                auto recorded = consumer->activations->recordWrite(point.getValue());
                if (!recorded)
                {
                    return recorded;
                }
                for (const auto& [source, moves] : producer.sourceMoves)
                {
                    const auto known = consumer->sourceMoves.find(source);
                    const uint64_t seen = known == consumer->sourceMoves.end() ? 0 : known->second;
                    if (moves > seen)
                    {
                        consumer->epoch += moves - seen;
                        consumer->sourceMoves[source] = moves;
                    }
                }
            }
        }
        return {};
    }

    /**
     * @brief Admit every pending activation whose input is sealed. Caller holds m_mutex.
     * @return True if an activation was admitted.
     */
    interfaces::Result<bool> _admit()
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.admit");
        // Ordinary activations wait until every participant has declared initial progress.
        if (!std::all_of(m_endpoints.begin(), m_endpoints.end(),
                         [](const auto& item) { return item->started || item->dynamic; }))
        {
            return false;
        }
        bool admitted = false;
        for (const auto& endpoint : m_endpoints)
        {
            if (!endpoint->pending || endpoint->acknowledging || endpoint->ready || !endpoint->publication.empty() ||
                endpoint->suspended || endpoint->removing || endpoint->joining)
            {
                continue;
            }
            std::optional<interfaces::Timestamp> time = endpoint->reactive  ? endpoint->activations->getNextTime() :
                                                        endpoint->requested ? *endpoint->requested + endpoint->offset :
                                                                              std::optional<interfaces::Timestamp>();
            if (!time)
            {
                continue;
            }
            auto input = m_mapping->getPredecessor({ *time, endpoint->position });
            if (!input)
            {
                return interfaces::Unexpected(input.getError());
            }
            if (static_cast<uint64_t>(input.getValue()) > *m_floor)
            {
                continue;
            }
            if (endpoint->reactive && endpoint->activations->admitThrough(input.getValue()) != time)
            {
                return makeError(interfaces::StatusCode::eInternalError, "Reactive activation input is incomplete");
            }
            // Taken under m_mutex, which a lease holder may need before it releases its lease, so it never waits for
            // a publication that waits for the leases held, as an outside lease does.
            endpoint->inputs = m_control.getPublicationGate().acquireInput();
            if (!endpoint->inputs)
            {
                return false;
            }
            auto ready = m_control.activationReady(endpoint->identity);
            if (!ready)
            {
                return interfaces::Unexpected(ready.getError());
            }
            endpoint->time.store(*time);
            endpoint->localTime.store(endpoint->reactive ? *time : *endpoint->requested);
            endpoint->assignOutputTime(endpoint->localTime.load());
            endpoint->activationEpoch.store(endpoint->epoch);
            endpoint->triggered = endpoint->reactive && endpoint->activations->wasTriggered();
            endpoint->inputOrdinal = static_cast<uint64_t>(input.getValue());
            endpoint->outputOrdinal = endpoint->inputOrdinal + 1;
            endpoint->pending = false;
            endpoint->ready = true;
            endpoint->changed.notify_all();
            admitted = true;
        }
        return admitted;
    }

    /**
     * @brief Open the initialization activation of the application participant whose turn it is, once the output of
     * those that initialize before it is sealed. Caller holds m_mutex, on the dispatcher, which alone takes input
     * leases under it.
     * @return True if an initialization activation was opened.
     */
    interfaces::Result<bool> _openInitialization()
    {
        if (m_initializationTurn >= m_initializationOrder.size())
        {
            return false;
        }
        auto& endpoint = *m_initializationOrder[m_initializationTurn];
        if (endpoint.dynamic || !endpoint.initialization || endpoint.active || endpoint.ready ||
            *m_floor + 1 < *endpoint.initializationOrdinal)
        {
            return false;
        }
        // Taken under m_mutex, so it never waits for a publication that waits for the leases held (see _admit()).
        endpoint.inputs = m_control.getPublicationGate().acquireInput();
        if (!endpoint.inputs)
        {
            return false;
        }
        auto begun = m_control.beginStartup(endpoint.identity);
        if (!begun)
        {
            endpoint.inputs.reset();
            return interfaces::Unexpected(begun.getError());
        }
        endpoint.initializationWrites.emplace();
        endpoint.inputOrdinal = *endpoint.initializationOrdinal - 1;
        endpoint.outputOrdinal = *endpoint.initializationOrdinal;
        endpoint.time.store(interfaces::details::progression::g_kInitializationTimeNs);
        endpoint.outputTime.store(interfaces::details::progression::g_kInitializationTimeNs);
        endpoint.localTime.store(interfaces::details::progression::g_kInitializationTimeNs);
        endpoint.ready = true;
        endpoint.changed.notify_all();
        return true;
    }

    /**
     * @brief Seal and publish already completed work needed by a paused removal, without admitting more work.
     * @param[in,out] lock Scheduler lock, released while publishing.
     * @return True if draining progressed, or a store or publication failure.
     */
    interfaces::Result<bool> _drainPausedRemoval(std::unique_lock<std::mutex>& lock)
    {
        uint64_t through = *m_floor;
        for (const auto& endpoint : m_endpoints)
        {
            if (!endpoint->removing)
            {
                continue;
            }
            if (!endpoint->publication.empty())
            {
                through = std::max(through, endpoint->publicationOrdinal);
            }
            if (endpoint->acknowledging)
            {
                through = std::max(through, endpoint->outputOrdinal);
            }
        }
        if (through <= *m_floor)
        {
            return false;
        }
        uint64_t horizon = through;
        for (const auto& endpoint : m_endpoints)
        {
            if (const auto promise = _promise(*endpoint))
            {
                horizon = std::min(horizon, *promise);
            }
        }
        if (!m_inputs.isEmpty())
        {
            horizon = std::min(horizon, m_inputs.getEarliestOrdinal(*m_mapping) - 1);
        }
        bool progressed = false;
        if (horizon > *m_floor)
        {
            auto advanced = m_store->sealStoreWrites(horizon);
            if (!advanced)
            {
                return interfaces::Unexpected(advanced.getError());
            }
            m_floor = horizon;
            _notifyProgress();
            progressed = true;
        }
        if (*m_floor < through)
        {
            auto published = _publish(lock);
            if (!published)
            {
                return interfaces::Unexpected(published.getError());
            }
            progressed = progressed || published.getValue();
        }
        return progressed;
    }

    /**
     * @brief Run the dispatcher until the run ends: advance the write floor, publish staged output in ordinal order,
     * and admit activations whose input is sealed. While the run is pausing it only settles the pause once no
     * activation is open.
     * @return Success once the run ends, or the failure that stopped the dispatcher.
     */
    interfaces::Result<void> _dispatch()
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        while (!m_control.getTerminalOutcome())
        {
            const auto observed = m_generation;
            if (!m_prepared || !m_control.isAdmitting())
            {
                _settlePauseLocked();
                auto idled = _idle(lock, observed);
                if (!idled)
                {
                    return idled;
                }
                continue;
            }
            auto floor = _computeNextFloor();
            if (!floor)
            {
                return interfaces::Unexpected(floor.getError());
            }
            bool progressed = false;
            if (floor.getValue() > *m_floor)
            {
                auto advanced = _advanceFloor(floor.getValue());
                if (!advanced)
                {
                    return advanced;
                }
                progressed = true;
                if (m_control.getState() != interfaces::SimulationState::eRunning)
                {
                    continue;
                }
            }
            auto published = _publish(lock);
            if (!published)
            {
                return interfaces::Unexpected(published.getError());
            }
            if (published.getValue())
            {
                _changed();
                continue;
            }
            auto activated = _openAndAdmit();
            if (!activated)
            {
                return interfaces::Unexpected(activated.getError());
            }
            if (progressed || activated.getValue())
            {
                continue;
            }
            m_changed.wait(lock, [&] { return m_generation != observed || m_control.getTerminalOutcome(); });
        }
        return {};
    }

    /**
     * @brief Wait for a scheduling change while the run is not running or is pausing, first draining a paused removal.
     * Caller holds lock.
     * @param[in,out] lock Scheduler lock, released while waiting or publishing.
     * @param[in] observed Scheduling generation the dispatcher last observed.
     * @return Success, or a store or publication failure of the drain.
     */
    interfaces::Result<void> _idle(std::unique_lock<std::mutex>& lock, uint64_t observed)
    {
        if (m_prepared && m_control.getState() == interfaces::SimulationState::ePaused)
        {
            auto drained = _drainPausedRemoval(lock);
            if (!drained)
            {
                return interfaces::Unexpected(drained.getError());
            }
            if (drained.getValue())
            {
                _changed();
                return {};
            }
        }
        m_changed.wait(lock, [&] { return m_generation != observed || m_control.getTerminalOutcome(); });
        return {};
    }

    /**
     * @brief Compute the floor the dispatcher can advance to: the lowest promise, bounded by the run target and staged
     * output. Caller holds m_mutex.
     * @return The floor, or the failure to map the run target.
     */
    interfaces::Result<uint64_t> _computeNextFloor() const
    {
        // Advance the floor to the lowest promise, bounded by the run target and staged output.
        const auto target = m_control.getTarget();
        uint64_t limit = std::numeric_limits<uint64_t>::max();
        if (target)
        {
            // start() validated the target.
            auto end = m_mapping->getCycleEnd(*target);
            if (!end)
            {
                return interfaces::Unexpected(end.getError());
            }
            limit = static_cast<uint64_t>(end.getValue());
        }
        std::optional<uint64_t> horizon;
        for (const auto& endpoint : m_endpoints)
        {
            if (const auto promise = _promise(*endpoint))
            {
                horizon = horizon ? std::min(*horizon, *promise) : *promise;
            }
        }
        if (!m_inputs.isEmpty())
        {
            const auto input = m_inputs.getEarliestOrdinal(*m_mapping) - 1;
            horizon = horizon ? std::min(*horizon, input) : input;
        }
        if (!horizon && !target)
        {
            // Nothing can write: seal through the last completed time.
            horizon = std::max(*m_floor, static_cast<uint64_t>(m_mapping->getCycleEnd(m_lastCompleted).getValue()));
        }
        return std::min(limit, horizon.value_or(limit));
    }

    /**
     * @brief Advance the store's write floor, record it, and confirm the simulation time it covers. Caller holds
     * m_mutex.
     * @param[in] floor New floor, above the recorded one.
     * @return Success, or the failure of the store or of confirming progress.
     */
    interfaces::Result<void> _advanceFloor(uint64_t floor)
    {
        // Writers seal under the publication lease, but only while they are active or initializing, which
        // bounds the horizon at m_floor; so this advance never runs concurrently with theirs.
        auto advanced = m_store->sealStoreWrites(floor);
        if (!advanced)
        {
            return advanced;
        }
        m_floor = floor;
        _notifyProgress();
        auto confirmed = _confirmFloor();
        if (!confirmed)
        {
            return confirmed;
        }
        _changed();
        return {};
    }

    /**
     * @brief Open the next initialization activation and admit every pending activation whose input is sealed.
     * Caller holds m_mutex, on the dispatcher.
     * @return True if an activation was opened or admitted, or the failure.
     */
    interfaces::Result<bool> _openAndAdmit()
    {
        auto opened = _openInitialization();
        if (!opened)
        {
            return interfaces::Unexpected(opened.getError());
        }
        auto admitted = _admit();
        if (!admitted)
        {
            return interfaces::Unexpected(admitted.getError());
        }
        if (opened.getValue() || admitted.getValue())
        {
            _changed();
            return true;
        }
        return false;
    }

    /** @brief Body of the dispatcher thread: a dispatcher failure, or an exception, fails the run. */
    void _run()
    {
        HostThreadExit exit{ *this };
        try
        {
            auto result = _dispatch();
            if (!result)
            {
                fail(result.getError());
            }
        }
        catch (const std::exception& exception)
        {
            fail(interfaces::Status{ interfaces::StatusCode::eInternalError, exception.what() });
        }
#if defined(__GLIBCXX__)
        // Thread cancellation and interpreter shutdown unwind with this type; it must be rethrown.
        catch (const abi::__forced_unwind&)
        {
            throw;
        }
#endif
        catch (...)
        {
            fail(interfaces::Status{ interfaces::StatusCode::eInternalError, "Dispatcher threw an unknown exception" });
        }
        std::lock_guard<std::mutex> lock(m_mutex);
        _changed();
    }

    /** @brief Ids of running dispatcher and participant workers, added at spawn and removed at exit. */
    std::vector<std::thread::id> m_hostThreads;
    /** @brief Thread currently inside close(), so a reentrant close is rejected instead of deadlocking. */
    std::atomic<std::thread::id> m_closingThread{};
    /** @brief Thread whose owner calls, once they end, close the host (closeAfterOwnerCalls()); none otherwise. */
    std::atomic<std::thread::id> m_deferredCloser{};
    /** @brief Set once a close() has begun, after its refusals, or closeAfterOwnerCalls() deferred one; never cleared
     * (servedRun()). */
    std::atomic<bool> m_closeBegun{ false };

    /** @brief World store that output is published to. */
    std::shared_ptr<IWorldStore> m_store;
    /// The run's command journal: the engine writes contexts file during the run, which physics applies before each
    /// step. Closed at the run's terminal transition; registered for the stage while the run holds it.
    std::shared_ptr<::isaacsim::usd::ovstage::details::RunCommands> m_commands;
    /** @brief Whether the run took the stage's exclusive use for its first start, from which runCommands() serves. */
    std::atomic<bool> m_commandsStarted{ false };
    /** @brief Scheduling lock that guards the roster, the endpoints' scheduling state and the members below. */
    mutable std::mutex m_mutex;
    /** @brief Wakes the dispatcher when the scheduling generation changes. */
    std::condition_variable m_changed;
    /** @brief Incremented on every scheduling change, so the dispatcher never misses a wakeup. */
    uint64_t m_generation = 0;
    /** @brief Serializes close() and participant removal, which join workers outside m_mutex. */
    std::mutex m_joinMutex;
    /** @brief Attached participants, in attachment order. */
    std::vector<std::shared_ptr<Endpoint>> m_endpoints;
    /** @brief Retired handles and cleanup failures, excluded from scheduler scans. */
    std::vector<std::shared_ptr<Endpoint>> m_retiredEndpoints;
    /** @brief Identities cannot be reused during this execution. */
    std::set<std::string> m_usedIdentities;
    /** @brief Participant instances held until cleanup succeeds, including retired cleanup failures. */
    std::set<const interfaces::IParticipant*> m_participantInstances;
    /** @brief Time-to-ordinal mapping of the run, set at the first start and grown by dynamic attachments. */
    std::optional<OrdinalMapping> m_mapping;
    /** @brief Native stage of the store, if it is an OVStage stage; fixed at the first start. */
    std::optional<::isaacsim::common::ovstage::NativeStage> m_nativeStage;
    /** @brief Number of view and owner calls inside the store; close() waits for none. Guarded by m_mutex. */
    size_t m_storeCalls = 0;
    /** @brief Signaled when the last store call leaves. */
    std::condition_variable m_storeIdle;
    /** @brief Store calls of each thread, so a call nested inside one may start after close() began. Guarded by
     * m_mutex. */
    std::unordered_map<std::thread::id, size_t> m_storeThreads;
    /** @brief Set by close(); afterwards no new store call starts. Guarded by m_mutex. */
    bool m_closed = false;
    /** @brief Owner leases taken while nothing ran and not yet released; starts wait for none. Guarded by m_mutex. */
    size_t m_idleOwners = 0;
    /** @brief Idle owner leases of each thread that took them. Guarded by m_mutex. */
    std::unordered_map<std::thread::id, size_t> m_idleLeaseThreads;
    /**
     * @brief Granted input leases of owner leases, of each thread that took them; that thread's later owner leases do
     * not wait for a publication that waits for them. Guarded by m_mutex.
     */
    std::unordered_map<std::thread::id, size_t> m_inputLeaseThreads;
    /** @brief Signaled when an idle owner lease is released. */
    std::condition_variable m_idleReleased;
    /** @brief Starts waiting for idle owner leases; new idle leases wait for none. Guarded by m_mutex. */
    size_t m_pendingStarts = 0;
    /** @brief Signaled when a pending start has run. */
    std::condition_variable m_startsSettled;
    /** @brief close() calls in progress. Guarded by m_mutex. */
    size_t m_closesInProgress = 0;
    /** @brief Signaled when a close() ends. */
    std::condition_variable m_closeSettled;
    /** @brief Set once close() released the stage. Guarded by m_mutex. */
    bool m_stageReleased = false;
    /**
     * @brief Write floor of the store as recorded by the dispatcher, read at the first start. Writers that seal
     * their own output raise it afterwards, so the store's floor may briefly be ahead of it.
     */
    std::optional<uint64_t> m_floor;
    /**
     * @brief Endpoint::serial of the run's journal producer, the first native participant whose output continued its
     * transform journal in this run; zero before one does.
     * @details Workers elect it while they hold the publication lease, without m_mutex.
     */
    std::atomic<uint64_t> m_journalProducer{ 0 };
    /** @brief Latest completed activation time, sealed when nothing else bounds the floor. */
    interfaces::Timestamp m_lastCompleted = 0;
    /** @brief Owner input staged per time, published at position zero. */
    InputQueue m_inputs;
    /** @brief Ledger of accepted write times per column. */
    WriteAdmission m_admission;
    /** @brief True once the first start reserved ordinals and started the participant workers. */
    bool m_prepared = false;
    /** @brief Dispatcher of stepToAsync() completions, created by the first such call. */
    std::unique_ptr<ActivationWaits> m_controlWaits;
    /** @brief Dispatcher thread, started by create(). */
    std::thread m_worker;
    /** @brief Startup initialization order followed by dynamic host participants, retained for owner cleanup. */
    std::vector<Endpoint*> m_initializationOrder;
    /** @brief Index in m_initializationOrder of the startup participant whose initialization is next. */
    size_t m_initializationTurn = 0;
    /** @brief Factory of the views passed to view participants. */
    ViewFactory m_viewFactory;
    // Destroy control first: its terminal callback still accesses the dispatcher and endpoint waiters.
    ExecutionControl m_control;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
