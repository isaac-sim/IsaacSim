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

#include "LocalRunAccess.hpp"
#include "PendingTeardowns.hpp"
#include "SimulationViewImpl.hpp"
#include "StageStore.hpp"

#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/ISimulationControl.hpp>
#include <isaacsim/common/interfaces/IWaitHandle.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/IExecution.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/simulation/Simulation.hpp>
#include <isaacsim/simulation/SimulationView.hpp>
#include <isaacsim/simulation/details/EndpointHandle.hpp>
#include <isaacsim/simulation/details/LocalExecution.hpp>
#include <isaacsim/usd/ovstage/BlockingWait.hpp>
#include <isaacsim/usd/ovstage/StageConvention.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace simulation
{
namespace interfaces = ::isaacsim::common::interfaces;
namespace scheduling = ::isaacsim::simulation::details;

namespace
{

const ::isaacsim::common::logging::Logger g_kLogger("isaacsim.simulation");

// Delete inline, or on a tracked background thread when released on a host worker
// or from a participant's close() while the host is still closing.
void releaseExecution(interfaces::details::IExecution* execution)
{
    if (!execution->isOnExecutionThread())
    {
        delete execution;
        return;
    }
    execution->stop();
    auto& pending = details::PendingTeardowns::instance();
    pending.begin();
    try
    {
        std::thread(
            [execution, &pending]
            {
                delete execution;
                pending.end();
            })
            .detach();
    }
    catch (const std::system_error& error)
    {
        // Without a thread to join from, leak the stopped execution rather than self-join.
        ISAACSIM_LOG_ERROR(g_kLogger, "Leaking a stopped simulation: cannot start its teardown thread: {}", error.what());
        pending.end();
    }
}

interfaces::Result<std::shared_ptr<interfaces::details::IExecution>> makeLocalExecution(
    int64_t stageId, interfaces::Duration startupTimeout, interfaces::Duration activationTimeout, bool recordStageInputs)
{
    if (startupTimeout <= interfaces::Duration::zero() || activationTimeout <= interfaces::Duration::zero())
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInvalidArgument,
            "Simulation timeouts must be positive, got startup " + std::to_string(startupTimeout.count()) +
                " ns and activation " + std::to_string(activationTimeout.count()) + " ns",
            {} });
    }
    auto state = ::isaacsim::usd::ovstage::WorldState::create(stageId);
    if (!state)
    {
        return interfaces::Unexpected(state.getError());
    }
    // A simulation runs only on a stage that follows the simulation stage convention, as a USD context requires of a
    // stage it creates or attaches.
    if (auto checked =
            ::isaacsim::usd::ovstage::checkSimulationStage(stageId, "OVStage stage " + std::to_string(stageId));
        !checked)
    {
        return interfaces::Unexpected(std::move(checked.getError()));
    }
    auto store = std::make_shared<details::StageStore>(std::move(state).getValue(), recordStageInputs);
    // Releasing the last reference on one of the host's own workers cannot join that worker;
    // stop the run and let a separate thread finish teardown instead. The pointer stays a LocalExecution until
    // the shared_ptr owns it, so that its weak_from_this() shares this owner and its deleter.
    const auto execution = std::shared_ptr<scheduling::LocalExecution>(
        new scheduling::LocalExecution(store, startupTimeout, activationTimeout), &releaseExecution);
    // A stage has one simulation, until close() releases it. While the run holds the stage, attribute writes through
    // the stage, such as a USD context's, are input to the run. The access holds the execution weakly, so the store
    // does not own its own execution.
    if (auto registered = store->registerRunAccess(std::make_shared<details::LocalRunAccess>(execution), execution.get());
        !registered)
    {
        return interfaces::Unexpected(std::move(registered.getError()));
    }
    return std::shared_ptr<interfaces::details::IExecution>(execution);
}

} // namespace

Simulation::Simulation(int64_t stageId, interfaces::Duration startupTimeout, interfaces::Duration activationTimeout)
    : Simulation(stageId, startupTimeout, activationTimeout, true)
{
}

Simulation::Simulation(int64_t stageId,
                       interfaces::Duration startupTimeout,
                       interfaces::Duration activationTimeout,
                       bool recordStageInputs)
    : Simulation(makeLocalExecution(stageId, startupTimeout, activationTimeout, recordStageInputs).getValue())
{
}

Simulation::Simulation(std::shared_ptr<interfaces::details::IExecution> execution) : m_execution(std::move(execution))
{
    if (!m_execution)
    {
        throw interfaces::StatusError(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The execution must not be null", {} });
    }
    auto configured = m_execution->setViewFactory(
        [](std::shared_ptr<interfaces::details::IExecutionEndpoint> endpoint)
        {
            auto impl = std::make_unique<SimulationView::Impl>();
            impl->endpoint = std::move(endpoint);
            impl->hostDriven = true;
            return std::shared_ptr<SimulationView>(new SimulationView(std::move(impl)));
        });
    if (!configured)
    {
        throw interfaces::StatusError(configured.getError());
    }
}

Simulation::~Simulation()
{
    // Destruction cannot report or retry a failed participant close; call close() for that.
    auto* local = dynamic_cast<details::LocalExecution*>(m_execution.get());
    if (m_execution->isOnExecutionThread())
    {
        m_execution->stop();
    }
    else if (local && local->holdsOwnerCall())
    {
        // close() would wait for the context call this thread is inside, so the run stops now and the execution closes
        // on this thread when that call returns.
        m_execution->stop();
        local->closeAfterOwnerCalls();
        ISAACSIM_LOG_WARNING(g_kLogger,
                             "A simulation was destroyed inside a context call on its stage; its run is stopped, and it "
                             "closes when that call returns");
    }
    else
    {
        (void)m_execution->close(false);
    }
}

interfaces::Result<void> Simulation::create()
{
    return m_execution->create();
}

interfaces::Result<void> Simulation::removeParticipant(const std::string& identity)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.removeParticipant");
    return m_execution->removeParticipant(identity);
}

interfaces::Result<interfaces::SimulationTiming> Simulation::inspectTiming() const
{
    return m_execution->inspectTiming();
}

interfaces::Result<void> Simulation::stepTo(interfaces::Timestamp target)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.stepTo");
    auto started = m_execution->startTo(target);
    if (!started)
    {
        return interfaces::Unexpected(started.getError());
    }
    return m_execution->waitForTarget(target);
}

interfaces::Result<std::unique_ptr<interfaces::IWaitHandle>> Simulation::stepToAsync(
    interfaces::Timestamp target, std::function<void(interfaces::Result<void>)> completion)
{
    return m_execution->stepToAsync(target, std::move(completion));
}

interfaces::Result<std::optional<interfaces::Timestamp>> Simulation::runUntil(std::optional<interfaces::Timestamp> target)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.runUntil");
    return m_execution->runUntil(target);
}

interfaces::Result<void> Simulation::pause()
{
    return m_execution->pause();
}

interfaces::Result<interfaces::SimulationTiming> Simulation::waitForRunChange(const interfaces::SimulationTiming& seen,
                                                                              interfaces::Duration timeout)
{
    return m_execution->waitForRunChange(seen, timeout);
}

interfaces::Result<bool> Simulation::waitUntilPaused(interfaces::Duration timeout)
{
    // A local application participant's thread in its own activation would hold up the pause it waits for, and so
    // would a thread inside a context call on the simulation, which holds off its publication or its start.
    const auto* local = dynamic_cast<const details::LocalExecution*>(m_execution.get());
    if (m_execution->isOnExecutionThread() || (local && (local->isInOwnActivation() || local->holdsOwnerCall())))
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::ePreconditionFailed,
            "Wait for a pause from an owner thread; a participant's callback, close(), open activation or context call "
            "may hold up the pause it waits for",
            {} });
    }
    const auto until = interfaces::details::saturatedDeadline(timeout);
    return ::isaacsim::usd::ovstage::blockingWait(
        [&]() -> interfaces::Result<bool>
        {
            auto first = inspectTiming();
            if (!first)
            {
                return interfaces::Unexpected(std::move(first.getError()));
            }
            // The observation is kept as a value: a Result of SimulationTiming cannot be assigned on MSVC.
            auto seen = std::move(first.getValue());
            for (;;)
            {
                if (seen.failure)
                {
                    return interfaces::Unexpected(*seen.failure);
                }
                if (seen.state == interfaces::SimulationState::ePaused)
                {
                    return true;
                }
                const auto now = std::chrono::steady_clock::now();
                if (seen.state == interfaces::SimulationState::eCompleted || now >= until)
                {
                    return false;
                }
                auto next = waitForRunChange(seen, std::chrono::duration_cast<interfaces::Duration>(until - now));
                if (!next)
                {
                    return interfaces::Unexpected(std::move(next.getError()));
                }
                seen = std::move(next.getValue());
            }
        });
}

interfaces::Result<void> Simulation::attachParticipant(std::string identity,
                                                       bool reactive,
                                                       uint32_t position,
                                                       std::vector<std::string> triggerProducers,
                                                       bool initialization,
                                                       std::optional<interfaces::RationalRate> outputRate)
{
    return m_execution->attach(
        std::move(identity), reactive, position, std::move(triggerProducers), initialization, outputRate);
}

interfaces::Result<void> Simulation::attachParticipant(std::string identity,
                                                       std::shared_ptr<interfaces::IParticipant> participant,
                                                       uint32_t position,
                                                       std::optional<interfaces::RationalRate> outputRate)
{
    return attachParticipant(std::move(identity), std::move(participant), position, false, {}, outputRate);
}

interfaces::Result<void> Simulation::attachParticipant(std::string identity,
                                                       std::shared_ptr<interfaces::IParticipant> participant,
                                                       uint32_t position,
                                                       bool reactive,
                                                       std::vector<std::string> triggerProducers,
                                                       std::optional<interfaces::RationalRate> outputRate)
{
    return m_execution->attach(
        std::move(identity), std::move(participant), position, reactive, std::move(triggerProducers), outputRate);
}

namespace
{

/** @brief The cadence of a view's context, after checking what a view supports: none without a rate. */
interfaces::Result<std::optional<::isaacsim::common::interfaces::Cadence>> viewCadence(
    const interfaces::SimulationViewContext& context)
{
    if (auto supported = rejectOutputLatency(context.latency); !supported)
    {
        return interfaces::Unexpected(supported.getError());
    }
    if (!context.rate)
    {
        return std::optional<::isaacsim::common::interfaces::Cadence>();
    }
    auto created = ::isaacsim::common::interfaces::Cadence::create(context);
    if (!created)
    {
        return interfaces::Unexpected(created.getError());
    }
    return std::optional<::isaacsim::common::interfaces::Cadence>(created.getValue());
}

} // namespace

interfaces::Result<std::shared_ptr<interfaces::details::IExecutionEndpoint>> Simulation::bindEndpoint(
    const interfaces::SimulationViewContext& context)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.bindEndpoint");
    // The remote view keeps the cadence; check the context here as a local view would.
    auto cadence = viewCadence(context);
    if (!cadence)
    {
        return interfaces::Unexpected(cadence.getError());
    }
    return m_execution->bind(context);
}

interfaces::Result<std::shared_ptr<SimulationView>> Simulation::bindView(const interfaces::SimulationViewContext& context)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.bindView");
    auto cadence = viewCadence(context);
    if (!cadence)
    {
        return interfaces::Unexpected(cadence.getError());
    }
    auto endpoint = m_execution->bind(context);
    if (!endpoint)
    {
        return interfaces::Unexpected(endpoint.getError());
    }
    // The view's thread is inside each activation it waits for, until the activation completes, so a context over the
    // stage counts its calls as the activation's own.
    if (auto* handle = dynamic_cast<details::EndpointHandle*>(endpoint.getValue().get()))
    {
        handle->marksActivations();
    }
    auto impl = std::make_unique<SimulationView::Impl>();
    impl->endpoint = endpoint.getValue();
    impl->retainedExecution = m_execution;
    impl->cadence = std::move(cadence.getValue());
    return std::shared_ptr<SimulationView>(new SimulationView(std::move(impl)));
}

interfaces::Result<void> Simulation::suspendParticipant(const std::string& identity)
{
    return m_execution->suspend(identity);
}

interfaces::Result<void> Simulation::resumeParticipant(const std::string& identity)
{
    return m_execution->resume(identity);
}

interfaces::Result<bool> Simulation::isParticipantSuspended(const std::string& identity) const
{
    return m_execution->isSuspended(identity);
}

interfaces::Result<void> Simulation::play()
{
    auto started = m_execution->start({});
    if (!started)
    {
        return interfaces::Unexpected(started.getError());
    }
    return {};
}

interfaces::Result<void> Simulation::step(interfaces::Duration duration)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.step");

    auto started = m_execution->start(duration);
    if (!started)
    {
        return interfaces::Unexpected(started.getError());
    }
    return m_execution->waitForTarget(*started.getValue());
}

void Simulation::stop()
{
    m_execution->stop();
}

interfaces::Result<void> Simulation::wait()
{
    return m_execution->waitForEnd();
}

void Simulation::fail(interfaces::Status error)
{
    m_execution->fail(std::move(error));
}

interfaces::Result<void> Simulation::close()
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.simulation");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "Simulation.close");
    return m_execution->close(true);
}

interfaces::SimulationState Simulation::getState() const
{
    return m_execution->getState();
}

interfaces::Timestamp Simulation::getCurrentTime() const
{
    return m_execution->getCurrentTime();
}

std::shared_ptr<const void> Simulation::servedRun() const
{
    const auto* local = dynamic_cast<const details::LocalExecution*>(m_execution.get());
    return local ? local->servedRun() : nullptr;
}

int64_t Simulation::servedStageId() const
{
    const auto* local = dynamic_cast<const details::LocalExecution*>(m_execution.get());
    return local ? local->servedStageId() : -1;
}

void waitForPendingTeardowns()
{
    details::PendingTeardowns::instance().wait();
}

interfaces::Result<std::shared_ptr<Simulation>> makeSimulation(int64_t stageId,
                                                               interfaces::Duration startupTimeout,
                                                               interfaces::Duration activationTimeout)
{
    return makeSimulation(stageId, startupTimeout, activationTimeout, true);
}

interfaces::Result<std::shared_ptr<Simulation>> makeSimulation(int64_t stageId,
                                                               interfaces::Duration startupTimeout,
                                                               interfaces::Duration activationTimeout,
                                                               bool recordStageInputs)
{
    auto execution = makeLocalExecution(stageId, startupTimeout, activationTimeout, recordStageInputs);
    if (!execution)
    {
        return interfaces::Unexpected(execution.getError());
    }
    // A new execution has no participants, so installing the view factory cannot fail and the constructor cannot throw.
    return std::make_shared<Simulation>(std::move(execution).getValue());
}

interfaces::Result<EndpointBinder> makeEndpointBinder(std::shared_ptr<Simulation> simulation,
                                                      std::optional<interfaces::RationalRate> rate)
{
    if (!simulation)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "makeEndpointBinder needs a simulation", {} });
    }
    return EndpointBinder(
        [simulation = std::move(simulation), rate](const std::string& identity) {
            return simulation->bindEndpoint(interfaces::SimulationViewContext{ identity, rate });
        });
}

} // namespace simulation
} // namespace isaacsim
