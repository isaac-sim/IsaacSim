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
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IParticipantWorker.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/details/NativeOutputAttribution.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/simulation/details/Endpoint.hpp>
#include <isaacsim/simulation/details/EndpointHandle.hpp>
#include <isaacsim/simulation/details/IWorldStore.hpp>
#include <isaacsim/usd/ovstage/ActivationScope.hpp>

#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>

namespace isaacsim
{
namespace simulation
{
namespace details
{

namespace interfaces = ::isaacsim::common::interfaces;

/**
 * @class ParticipantWorker
 * @brief Drives one host participant on its worker thread: initializes it at its reserved ordinal, then requests and
 * runs its activations until the run ends or the participant is removed.
 * @details Startup participants initialize in ascending position; a dynamic one initializes at its own reserved
 * coordinate. The worker shares its host's scheduling state and takes the host's scheduling mutex exactly where the
 * host's own operations do. Host is LocalExecution, which befriends this class; it is a template parameter only so
 * that this header does not include LocalExecution.hpp, which starts the workers.
 * @tparam Host Scheduler that owns the endpoint.
 */
template <class Host>
class ParticipantWorker
{
public:
    /**
     * @brief Create the worker of a participant.
     * @param[in] host Scheduler that owns the endpoint and joins the worker thread.
     * @param[in] endpoint Endpoint of a host-driven participant, kept alive by the host.
     */
    ParticipantWorker(Host& host, Endpoint& endpoint) noexcept : m_host(host), m_endpoint(endpoint)
    {
    }

    /**
     * @brief Run the participant on the calling worker thread, inside the participant's worker context if it
     * provides one, then tell a view participant that it stopped.
     * @details A failure fails the run. A view's stop failure is kept for the host's close() to report.
     */
    void run()
    {
        typename Host::HostThreadExit exit{ m_host };
        struct ParticipantExit
        {
            Host& host;
            Endpoint& endpoint;
            ~ParticipantExit()
            {
                std::lock_guard<std::mutex> lock(host.m_mutex);
                endpoint.workerExited = true;
                endpoint.changed.notify_all();
            }
        } participantExit{ m_host, m_endpoint };
        const auto run = [&]
        {
            auto result = callGuarded(m_endpoint, [&] { return _participate(); });
            if (!result)
            {
                m_host.fail(result.getError());
            }
            if (m_endpoint.view && m_endpoint.initialized)
            {
                auto stopped = callGuarded(m_endpoint, [&] { return m_endpoint.view->onStopped(); });
                if (!stopped)
                {
                    m_endpoint.stoppedFailure = stopped.getError(); // close() reads this after joining the worker.
                }
            }
        };
        auto result = callGuarded(
            m_endpoint,
            [&]() -> interfaces::Result<void>
            {
                if (auto* worker = dynamic_cast<interfaces::details::IParticipantWorker*>(m_endpoint.participant.get()))
                {
                    worker->runWorker(run);
                }
                else
                {
                    run();
                }
                return {};
            });
        if (!result)
        {
            m_host.fail(result.getError());
        }
    }

private:
    /**
     * @brief The outcome of a phase that ended the participant's work: success if it ended quietly, else its failure.
     * @param[in] phase Result of the phase: false, or a failure.
     * @return Success, or the phase's failure.
     */
    static interfaces::Result<void> _ended(const interfaces::Result<bool>& phase)
    {
        return phase ? interfaces::Result<void>{} : interfaces::Result<void>(interfaces::Unexpected(phase.getError()));
    }

    /**
     * @brief Initialize at the reserved ordinal in position order, then request and run activations.
     * @return Success once the run ends or the participant is removed, or the participant's failure.
     */
    interfaces::Result<void> _participate()
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "LocalExecution.participate");
        std::shared_ptr<Endpoint> retainedEndpoint;
        auto turn = _awaitInitializationTurn(retainedEndpoint);
        if (!turn || !turn.getValue())
        {
            return _ended(turn);
        }
        // The host holds the participant's view until the participant's work ends.
        std::shared_ptr<interfaces::ISimulationView> view;
        auto initialized = _initialize(retainedEndpoint, view);
        if (!initialized || !initialized.getValue())
        {
            return _ended(initialized);
        }
        std::optional<interfaces::Timestamp> previous;
        for (;;)
        {
            auto nextTime = _requestNextTime(previous);
            if (!nextTime)
            {
                return interfaces::Unexpected(nextTime.getError());
            }
            auto activated = m_host.step(m_endpoint, nextTime.getValue(), std::nullopt);
            if (!activated)
            {
                return interfaces::Unexpected(activated.getError());
            }
            if (!activated.getValue())
            {
                return {};
            }
            // Participants see their own timeline, which stays continuous across a suspension.
            const interfaces::Timestamp time = m_endpoint.localTime.load();
            const interfaces::Duration elapsed{ previous ? time - *previous : 0 };
            const uint64_t epoch = m_endpoint.activationEpoch.load();
            previous = time;
            if (!m_endpoint.native)
            {
                // The returned flag is informational; publication follows the writes actually staged.
                const interfaces::ParticipantActivation activation{ time, elapsed, epoch,
                                                                    m_endpoint.getOutputTime().has_value() };
                // The participant shares the stage with other activations while it executes.
                const ::isaacsim::usd::ovstage::ActivationScope scope(
                    m_host._activationStage(), &m_host, ::isaacsim::usd::ovstage::ActivationKind::eShared);
                auto produced = callGuarded(m_endpoint, [&] { return m_endpoint.view->execute(activation); });
                if (!produced)
                {
                    return interfaces::Unexpected(produced.getError());
                }
                continue;
            }
            auto executed = _executeNative(time, elapsed, epoch);
            if (!executed || !executed.getValue())
            {
                return _ended(executed);
            }
        }
    }

    /**
     * @brief Wait for the participant's initialization turn and open its initialization. Takes the host's mutex.
     * @details Startup participants initialize in order; dynamic ones use their own future ordering coordinate. Either
     * begins only while the run is running and not pausing.
     * @param[out] retainedEndpoint Set to the host's reference to the endpoint, for the participant's handle.
     * @return True once the initialization is open, false if the participant was removed or the run ended first, or
     * the failure of beginning its startup.
     */
    interfaces::Result<bool> _awaitInitializationTurn(std::shared_ptr<Endpoint>& retainedEndpoint)
    {
        std::unique_lock<std::mutex> lock(m_host.m_mutex);
        // Startup participants initialize in order; dynamic ones use their own future ordering coordinate.
        m_endpoint.changed.wait(
            lock,
            [&]
            {
                // A turn that comes while paused or pausing waits for the run to run again, as admission does.
                return m_endpoint.removing || m_host.m_control.getTerminalOutcome().has_value() ||
                       ((m_endpoint.dynamic || m_host.m_initializationOrder[m_host.m_initializationTurn] == &m_endpoint) &&
                        *m_host.m_floor + 1 >= *m_endpoint.initializationOrdinal && m_host.m_control.isAdmitting());
            });
        if (m_endpoint.removing || m_host.m_control.getTerminalOutcome())
        {
            return false;
        }
        auto begun = m_host.m_control.beginStartup(m_endpoint.identity);
        if (!begun)
        {
            return m_host.m_control.getTerminalOutcome() ?
                       interfaces::Result<bool>(false) :
                       interfaces::Result<bool>(interfaces::Unexpected(begun.getError()));
        }
        for (const auto& item : m_host.m_endpoints)
        {
            if (item.get() == &m_endpoint)
            {
                retainedEndpoint = item;
            }
        }
        m_endpoint.initializationWrites.emplace();
        m_endpoint.inputOrdinal = *m_endpoint.initializationOrdinal - 1;
        m_endpoint.outputTime.store(interfaces::details::progression::g_kInitializationTimeNs);
        m_endpoint.outputOrdinal = *m_endpoint.initializationOrdinal;
        m_endpoint.previousOutputOrdinal = m_endpoint.outputOrdinal;
        m_endpoint.active = true;
        return true;
    }

    /**
     * @brief Create the view of a view participant and initialize the participant under its lease.
     * @param[in] retainedEndpoint The host's reference to the endpoint, which the view's handle refers to weakly.
     * @param[out] view Set to the view of a view participant; the caller keeps it alive.
     * @return True once initialized, false if the publication gate closed first, or the failure of creating the
     * handle or of initialization.
     */
    interfaces::Result<bool> _initialize(const std::shared_ptr<Endpoint>& retainedEndpoint,
                                         std::shared_ptr<interfaces::ISimulationView>& view)
    {
        // Factory configuration is fixed. User factories must not run under the host mutex.
        auto prepared = callGuarded(m_endpoint,
                                    [&]() -> interfaces::Result<void>
                                    {
                                        if (m_endpoint.view)
                                        {
                                            view = m_host.m_viewFactory(std::make_shared<EndpointHandle>(
                                                m_host.weak_from_this(), retainedEndpoint));
                                        }
                                        return {};
                                    });
        if (!prepared)
        {
            return interfaces::Unexpected(prepared.getError());
        }
        auto lease = m_host._lease(m_endpoint);
        if (!lease)
        {
            return false;
        }
        // Atomic, so it is set without m_mutex while the lease is held; close() reads it after joining workers.
        m_endpoint.initializeCalled = true;
        interfaces::Result<void> initialized;
        if (m_endpoint.native)
        {
            // The call holds exclusive use, so the host refuses the participant's calls through the owner meanwhile.
            const ::isaacsim::usd::ovstage::ActivationScope scope(
                m_host._activationStage(), &m_host, ::isaacsim::usd::ovstage::ActivationKind::eExclusive);
            initialized = callGuarded(m_endpoint,
                                      [&]
                                      {
                                          return m_endpoint.native->initializeNative(
                                              { *m_host.m_nativeStage, m_endpoint.inputOrdinal, m_endpoint.outputOrdinal,
                                                m_endpoint.reactive, m_host.m_control.getActivationTimeout() });
                                      });
        }
        else
        {
            // The participant shares the stage with other activations while it initializes.
            const ::isaacsim::usd::ovstage::ActivationScope scope(
                m_host._activationStage(), &m_host, ::isaacsim::usd::ovstage::ActivationKind::eShared);
            initialized = callGuarded(m_endpoint, [&] { return m_endpoint.view->initialize(view); });
        }
        // Seal native output under exclusive use; m_mutex is not taken while holding a lease.
        if (m_endpoint.native)
        {
            // Whatever the outcome, the participant may have written its output, which counts as written without range
            // history at initialization and may define anything.
            m_host.m_store->recordNativeOutput(m_endpoint.outputOrdinal, m_attribution.attributeUnknownOutput());
        }
        if (initialized && m_endpoint.native)
        {
            initialized = m_host.m_store->sealStoreWrites(m_endpoint.outputOrdinal);
        }
        lease.reset();
        _finishInitialization(initialized);
        if (!initialized)
        {
            return interfaces::Unexpected(initialized.getError());
        }
        return true;
    }

    /**
     * @brief Close the participant's initialization and hand its output over for publication. Takes the host's
     * mutex.
     * @details A failure keeps the initialization turn, so no later participant initializes; the caller fails the
     * run.
     * @param[in,out] initialized Outcome of initialization; replaced by the failure of raising the floor past native
     * initialization output.
     */
    void _finishInitialization(interfaces::Result<void>& initialized)
    {
        std::lock_guard<std::mutex> lock(m_host.m_mutex);
        if (initialized && m_endpoint.native)
        {
            initialized = m_host._raiseFloor(m_endpoint.outputOrdinal);
        }
        m_endpoint.active = false;
        m_endpoint.initialized = initialized.hasValue();
        if (initialized && !m_endpoint.outputs.empty())
        {
            m_endpoint.publication = std::move(m_endpoint.outputs);
            m_endpoint.publicationOrdinal = m_endpoint.outputOrdinal;
        }
        m_endpoint.outputs.clear();
        m_endpoint.written.clear();
        m_endpoint.initializationWrites.reset();
        m_endpoint.changed.notify_all();
        // A failure keeps the turn, so no later participant initializes; the caller fails the run.
        if (initialized)
        {
            if (!m_endpoint.dynamic)
            {
                ++m_host.m_initializationTurn;
            }
            m_host._notifyProgress();
        }
        m_host._changed();
    }

    /**
     * @brief Ask a fixed-rate participant for the time of its next activation.
     * @param[in] previous Time of its previous activation on its timeline, or no value before the first.
     * @return The time, no value for a reactive participant, the participant's failure, or eInvalidArgument if the
     * time does not follow the previous one or the first is not zero.
     */
    interfaces::Result<std::optional<interfaces::Timestamp>> _requestNextTime(std::optional<interfaces::Timestamp> previous)
    {
        if (m_endpoint.reactive)
        {
            return std::optional<interfaces::Timestamp>{};
        }
        auto next = callGuarded(m_endpoint, [&] { return m_endpoint.participant->getNextActivationTime(); });
        if (!next)
        {
            return interfaces::Unexpected(next.getError());
        }
        if (previous ? next.getValue() <= *previous : next.getValue() != 0)
        {
            return makeParticipantError(m_endpoint, interfaces::StatusCode::eInvalidArgument,
                                        "Participant '" + m_endpoint.identity +
                                            (previous ? "' requested a time that does not follow its previous activation" :
                                                        "' must request time zero for its first activation"));
        }
        return std::optional<interfaces::Timestamp>{ next.getValue() };
    }

    /**
     * @brief Run one admitted activation of a native participant under exclusive use, then seal and route its output.
     * @param[in] time Activation time on the participant's timeline.
     * @param[in] elapsed Time since the participant's previous activation.
     * @param[in] epoch Timeline epoch of the activation.
     * @return True once the output is sealed, false if the publication gate closed first, or the failure of the
     * activation, of sealing, or of routing.
     */
    interfaces::Result<bool> _executeNative(interfaces::Timestamp time, interfaces::Duration elapsed, uint64_t epoch)
    {
        ::isaacsim::common::ovstage::NativeActivation activation;
        {
            // Swap the admitted input lease for exclusive use, taken outside m_mutex.
            std::lock_guard<std::mutex> lock(m_host.m_mutex);
            m_endpoint.inputs.reset();
            activation = { m_endpoint.previousOutputOrdinal + 1,
                           m_endpoint.inputOrdinal,
                           m_endpoint.outputOrdinal,
                           time,
                           elapsed,
                           epoch,
                           m_endpoint.triggered,
                           m_endpoint.getOutputTime().has_value() };
        }
        auto exclusive = m_host._lease(m_endpoint);
        if (!exclusive)
        {
            return false;
        }
        interfaces::Result<bool> produced = false;
        ::isaacsim::common::ovstage::details::NativeOutputFacts facts;
        {
            // The call holds exclusive use, so the host refuses the participant's calls through the owner meanwhile.
            const ::isaacsim::usd::ovstage::ActivationScope scope(
                m_host._activationStage(), &m_host, ::isaacsim::usd::ovstage::ActivationKind::eExclusive);
            produced = callGuarded(m_endpoint, [&] { return m_endpoint.native->executeNative(activation); });
            if (produced && produced.getValue() && !activation.publishesOutput)
            {
                // An output between scheduled slots would be neither routed nor attributed to the participant.
                produced = interfaces::Unexpected(interfaces::Status{
                    interfaces::StatusCode::eInternalError,
                    "Participant '" + m_endpoint.identity + "' reported output outside its output schedule",
                    {} });
            }
            if (produced)
            {
                facts = _attributeOutput(activation, produced.getValue());
            }
            else
            {
                // A failed activation may have written anything.
                facts = m_attribution.attributeUnknownOutput();
            }
        }
        // Whatever the outcome, an activation that fails or returns false may still have written at its output
        // ordinal, so the output is recorded before exclusive use ends. Then seal it, so no read sees the floor below
        // it.
        m_host.m_store->recordNativeOutput(activation.outputOrdinal, facts);
        auto sealed = produced ? m_host.m_store->sealStoreWrites(activation.outputOrdinal) : interfaces::Result<void>{};
        exclusive.reset();
        if (!produced)
        {
            return interfaces::Unexpected(produced.getError());
        }
        if (!sealed)
        {
            return interfaces::Unexpected(sealed.getError());
        }
        std::lock_guard<std::mutex> lock(m_host.m_mutex);
        // Route and raise the floor in one critical section, so no consumer is admitted past this output
        // without it.
        if (produced.getValue())
        {
            auto routed = m_host._route(m_endpoint, activation.outputOrdinal);
            if (!routed)
            {
                return interfaces::Unexpected(routed.getError());
            }
        }
        auto raised = m_host._raiseFloor(activation.outputOrdinal);
        if (!raised)
        {
            return interfaces::Unexpected(raised.getError());
        }
        return true;
    }

    /**
     * @brief Tell what a successful activation's output may have written, from the participant's report. Called on
     * the worker while it holds the publication lease; takes no m_mutex, which a lease holder must not take.
     * @details The run's journal producer is the first participant whose output continues its journal and returns
     * true; serials are never reused, so a participant attached later is never taken for an earlier one.
     * @param[in] activation The activation, which did not fail.
     * @param[in] returnedTrue Whether executeNative() returned true for it.
     * @return What the output may have written, as ::isaacsim::common::ovstage::details::NativeOutputAttribution
     * tells it.
     */
    ::isaacsim::common::ovstage::details::NativeOutputFacts _attributeOutput(
        const ::isaacsim::common::ovstage::NativeActivation& activation, bool returnedTrue)
    {
        return m_attribution.attributeOutput(
            activation, *m_endpoint.native, returnedTrue,
            [this]
            {
                uint64_t producer = 0;
                return m_host.m_journalProducer.compare_exchange_strong(producer, m_endpoint.serial) ||
                       producer == m_endpoint.serial;
            },
            [this](uint64_t ordinal) { return m_host.m_store->hasPresenceChangeSince(ordinal); });
    }

    /** @brief Scheduler that owns the endpoint. */
    Host& m_host;
    /** @brief Endpoint of the driven participant. */
    Endpoint& m_endpoint;
    /** @brief What the participant's outputs may have written, with its presence window. Only the worker uses it. */
    ::isaacsim::common::ovstage::details::NativeOutputAttribution m_attribution;
};

} // namespace details
} // namespace simulation
} // namespace isaacsim
