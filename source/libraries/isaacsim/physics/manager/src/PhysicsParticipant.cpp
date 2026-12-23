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


#include "SimulationSnapshot.hpp"

#include <isaacsim/common/interfaces/Cadence.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/manager/PhysicsEvent.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdint>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{

namespace interfaces = common::interfaces;

namespace
{

const common::logging::Logger g_kLogger("isaacsim.physics.manager");

std::string lowercase(std::string name)
{
    std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return std::tolower(c); });
    return name;
}

interfaces::Unexpected error(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

/** @brief The stage publishers (details::setStagePublisher()). */
struct StagePublishers
{
    std::mutex mutex;
    std::map<int64_t, std::weak_ptr<details::StagePublisher>> publishers;
};

StagePublishers& stagePublishers()
{
    // Leaked, so a participant destroyed during static destruction can still detach.
    static auto* s_publishers = new StagePublishers();
    return *s_publishers;
}

/** @brief The factory of the appliers of filed engine writes (details::setStageInputApplierFactory()). */
struct ApplierFactory
{
    std::mutex mutex;
    std::shared_ptr<const details::StageInputApplierFactory> factory;
};

ApplierFactory& applierFactory()
{
    // Leaked, so a library that unregisters during static destruction still finds it.
    static auto* s_factory = new ApplierFactory();
    return *s_factory;
}

/** @brief Generation of the latest engine attachment in the process; each attachment takes the next one. */
std::atomic<uint64_t> g_attachments{ 0 };

} // namespace

namespace details
{

std::shared_ptr<StagePublisher> getStagePublisher(int64_t stageId)
{
    auto& registry = stagePublishers();
    std::lock_guard lock(registry.mutex);
    const auto found = registry.publishers.find(stageId);
    return found == registry.publishers.end() ? nullptr : found->second.lock();
}

void setStageInputApplierFactory(StageInputApplierFactory factory)
{
    auto installed = factory ? std::make_shared<const StageInputApplierFactory>(std::move(factory)) : nullptr;
    auto& registry = applierFactory();
    std::lock_guard lock(registry.mutex);
    // The previous factory is released after the lock.
    installed.swap(registry.factory);
}

std::shared_ptr<StageInputApplier> makeStageInputApplier(int64_t stageId)
{
    std::shared_ptr<const StageInputApplierFactory> factory;
    {
        auto& registry = applierFactory();
        std::lock_guard lock(registry.mutex);
        factory = registry.factory;
    }
    return factory ? (*factory)(stageId) : nullptr;
}

void setStagePublisher(int64_t stageId, std::weak_ptr<StagePublisher> publisher)
{
    auto& registry = stagePublishers();
    std::lock_guard lock(registry.mutex);
    for (auto entry = registry.publishers.begin(); entry != registry.publishers.end();)
    {
        entry = entry->second.expired() ? registry.publishers.erase(entry) : std::next(entry);
    }
    if (publisher.expired())
    {
        registry.publishers.erase(stageId);
    }
    else
    {
        registry.publishers.insert_or_assign(stageId, std::move(publisher));
    }
}

} // namespace details

/** @brief Cadence, lifecycle, and the retained failure around one engine execution. */
class PhysicsParticipant::Impl
{
public:
    PhysicsConfig config;
    /**
     * @brief Name the engine registered its simulation under, which config.engine matches without regard to case;
     * empty for a configured execution, which does not report the registration it uses.
     */
    std::string registeredEngine;
    /** @brief The registered simulation the loaded engine's execution steps; invalid for a configured execution. */
    registration::SimulationId registeredSimulation = registration::g_kInvalidSimulationId;
    std::optional<common::interfaces::Cadence> cadence;
    std::shared_ptr<registration::EngineExecution> execution;
    bool attached = false;
    bool initializeAttempted = false;
    // Configured executions owe cleanup at creation; loaded engines owe it once initialization was attempted.
    bool closeRequired = false;
    bool closed = false;
    std::optional<interfaces::Status> failure;
    interfaces::Timestamp time = 0;
    bool activated = false;
    /**
     * @brief The stage the engine attached to, while it computes the physics output names there (setPhysicsOutputs()),
     * which the stage's publisher (details::StagePublisher) publishes after each step.
     */
    std::optional<int64_t> outputStage;
    // The engine's report as the host last collected it, kept so a caller can read it without calling the engine.
    std::atomic<common::ovstage::NativeOutputWrites> collectedOutputWrites{ common::ovstage::NativeOutputWrites::eNone };
    /** @brief The run's command journal this participant bound when its engine attached, or null. */
    std::shared_ptr<usd::ovstage::details::RunCommands> commands;
    /** @brief The stage of the bound journal. */
    int64_t commandStage = 0;
    /** @brief Applies the bound journal's commands before each step; null until a factory gives one. */
    std::shared_ptr<details::StageInputApplier> applier;

    /**
     * @brief Binds the run's command journal of the stage the engine attached to, with the simulation the engine
     * steps, so contexts file engine writes during the run for this participant to apply. Without a run over the stage
     * nothing is bound. A participant whose engine reports no simulation, or that finds another attachment bound,
     * leaves the journal unbound, and the run refuses engine writes.
     */
    void bindCommands(int64_t stageId)
    {
        auto journal = usd::ovstage::details::findRunCommands(stageId);
        if (!journal || !journal->binding().open)
        {
            return;
        }
        const auto simulation = registeredEngine.empty() ? execution->simulationId() : registeredSimulation;
        if (simulation == registration::g_kInvalidSimulationId)
        {
            journal->refuseBinding();
            ISAACSIM_LOG_WARN(g_kLogger,
                              "Physics engine '{}' reports no registered simulation, so engine writes during this run "
                              "are refused",
                              config.engine);
            return;
        }
        const auto engine = registeredEngine.empty() ? registration::getSimulationName(simulation) : registeredEngine;
        if (!journal->bind(this, ++g_attachments, simulation.id, engine))
        {
            ISAACSIM_LOG_WARN(g_kLogger,
                              "Physics engine '{}' attached to stage {}, whose run already bound another physics "
                              "attachment; it applies no engine writes filed during the run",
                              config.engine, stageId);
            return;
        }
        commands = std::move(journal);
        commandStage = stageId;
        applier = details::makeStageInputApplier(stageId);
    }

    /** @brief Retires the binding of the run's journal: its pending commands are dropped and counted. */
    void detachCommands()
    {
        if (!commands)
        {
            return;
        }
        // Destroyed here, outside the journal's lock.
        const auto dropped = commands->detach(this);
        commands.reset();
        applier.reset();
    }

    /** @brief Applies the commands filed since the last step, before the engine steps. */
    void applyCommands(const common::ovstage::NativeActivation& activation)
    {
        if (!commands)
        {
            return;
        }
        if (!applier)
        {
            applier = details::makeStageInputApplier(commandStage);
            if (!applier)
            {
                return;
            }
        }
        try
        {
            applier->beforeStep(this, *commands, activation);
        }
        catch (...)
        {
            // The applier counts and reports its own failures; nothing it throws fails the participant.
        }
    }

    /**
     * @brief Stop recording that the engine computes the physics output names of its stage, so the stage's run takes
     * them as input again, and detach from the stage's publisher.
     */
    void releaseOutputs()
    {
        if (outputStage)
        {
            if (const auto publisher = details::getStagePublisher(*outputStage))
            {
                publisher->detach(this);
            }
            usd::ovstage::details::setPhysicsOutputs(*outputStage, this, false);
            outputStage.reset();
        }
    }

    /** @brief The publisher of the stage whose physics output names the engine computes, or null. */
    std::shared_ptr<details::StagePublisher> publisher() const
    {
        return outputStage ? details::getStagePublisher(*outputStage) : nullptr;
    }

    /** @brief Keep the first failure, attributed to the engine, and return it. */
    interfaces::Unexpected fail(interfaces::Status status)
    {
        if (!failure)
        {
            status.details.insert_or_assign("engine", config.engine);
            failure = std::move(status);
        }
        return interfaces::Unexpected(*failure);
    }

    /**
     * @brief Call engine code, converting exceptions into failures attributed to the engine.
     * @param[in] operation Name of the operation, for diagnostics.
     * @param[in] retain True to keep the failure for every later call; close() failures can be retried instead.
     */
    template <class Call>
    auto guarded(const char* operation, bool retain, Call&& call) -> decltype(call())
    {
        const auto failed = [&](interfaces::Status status) -> decltype(call())
        {
            if (retain)
            {
                return fail(std::move(status));
            }
            status.details.insert_or_assign("engine", config.engine);
            return interfaces::Unexpected(std::move(status));
        };
        try
        {
            auto result = call();
            if (!result)
            {
                return failed(result.getError());
            }
            return result;
        }
        catch (const std::exception& exception)
        {
            return failed(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                              std::string("Physics ") + operation + " threw: " + exception.what(),
                                              {} });
        }
        catch (...)
        {
            return failed(interfaces::Status{
                interfaces::StatusCode::eInternalError, std::string("Physics ") + operation + " threw", {} });
        }
    }
};

PhysicsParticipant::PhysicsParticipant(std::unique_ptr<Impl> implementation) : m_impl(std::move(implementation))
{
}

PhysicsParticipant::~PhysicsParticipant()
{
    // An unattached configured participant still owns backend registration. Once initialization was attempted,
    // the host owns teardown and retains the participant and borrowed stage when close() fails.
    if (m_impl->closeRequired && !m_impl->initializeAttempted)
    {
        if (auto closed = close(); !closed)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "Failed to release configured physics backend: {}", closed.getError().message);
        }
    }
    // An attached participant destroyed without a successful close() no longer reports its engine's data time or
    // transform publication.
    if (m_impl->attached)
    {
        PhysicsManager::getInstance()._setParticipantTime(m_impl->config.engine, this, std::nullopt);
        PhysicsManager::getInstance()._setAttachedStage(this, std::nullopt);
    }
    m_impl->releaseOutputs();
    m_impl->detachCommands();
}

interfaces::RationalRate PhysicsParticipant::getRate() const
{
    return m_impl->config.rate;
}

interfaces::Result<interfaces::Timestamp> PhysicsParticipant::getNextActivationTime() const
{
    return m_impl->cadence->getNextTime();
}

interfaces::Result<void> PhysicsParticipant::close()
{
    if (!m_impl->closeRequired)
    {
        return {};
    }
    // The run takes output names as input from here on, also if the engine fails to close, and
    // nothing published before is the engine's state any more.
    details::bumpEngineGeneration();
    m_impl->releaseOutputs();
    // Writes filed for this engine are dropped, also if it fails to close: the run's later writes are not filed.
    m_impl->detachCommands();
    auto closed = m_impl->guarded("close", false, [&] { return m_impl->execution->close(); });
    if (!closed)
    {
        return closed;
    }
    m_impl->closeRequired = false;
    m_impl->closed = true;
    if (m_impl->attached)
    {
        PhysicsManager::getInstance()._setParticipantTime(m_impl->config.engine, this, std::nullopt);
        PhysicsManager::getInstance()._setAttachedStage(this, std::nullopt);
    }
    m_impl->attached = false;
    // Entity views created against the attached scene, such as those PhysicsContext caches, are now stale.
    if (m_impl->initializeAttempted)
    {
        PhysicsManager::getInstance()._triggerLifecycleEvent(PhysicsEvent::ePhysicsInvalidated);
    }
    return {};
}

interfaces::Result<void> PhysicsParticipant::initializeNative(const common::ovstage::NativeInitialization& initialization)
{
    if (!initialization.stage.stage || initialization.outputOrdinal <= initialization.inputOrdinal)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Invalid physics initialization coordinates");
    }
    if (m_impl->failure)
    {
        return interfaces::Unexpected(*m_impl->failure);
    }
    // A participant runs one simulation; its cadence and time continue from that run.
    if (m_impl->initializeAttempted || m_impl->closed)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Physics participant is closed or already initialized");
    }
    m_impl->initializeAttempted = true;
    m_impl->closeRequired = true;
    auto configured = m_impl->guarded(
        "hierarchy configuration", true,
        [&] { return m_impl->execution->setHierarchyComputationModel(m_impl->config.hierarchyComputationModel); });
    if (!configured)
    {
        return configured;
    }
    auto publication =
        m_impl->guarded("transform publication configuration", true,
                        [&] { return m_impl->execution->setPublishTransforms(m_impl->config.publishTransforms); });
    if (!publication)
    {
        return publication;
    }
    details::bumpEngineGeneration();
    auto initialized =
        m_impl->guarded("initialization", true, [&] { return m_impl->execution->initialize(initialization); });
    if (!initialized)
    {
        return initialized;
    }
    m_impl->attached = true;
    if (m_impl->execution->producesPhysicsOutputs())
    {
        // The run refuses the names this engine computes as input from here on.
        m_impl->outputStage = initialization.stage.stageId;
        usd::ovstage::details::setPhysicsOutputs(initialization.stage.stageId, m_impl.get(), true);
    }
    PhysicsManager::getInstance()._setAttachedStage(
        this, PhysicsManager::AttachedStage{ initialization.stage.stageId, m_impl->registeredEngine,
                                             m_impl->config.publishTransforms,
                                             m_impl->registeredEngine.empty() ? m_impl->config.engine : std::string() });
    m_impl->bindCommands(initialization.stage.stageId);
    // Entity views now resolve against the attached scene; drop any created before it.
    PhysicsManager::getInstance()._setParticipantTime(m_impl->config.engine, this, 0);
    PhysicsManager::getInstance()._triggerLifecycleEvent(PhysicsEvent::ePhysicsInitialized);
    if (const auto publisher = m_impl->publisher())
    {
        return m_impl->guarded(
            "publication", true, [&] { return publisher->afterInitialize(m_impl.get(), initialization); });
    }
    return {};
}

bool PhysicsParticipant::supportsOutputRate() const noexcept
{
    return m_impl->execution->supportsOutputRate();
}

std::optional<std::vector<std::string>> PhysicsParticipant::getNativeOutputs() const
{
    return m_impl->execution->getOutputs();
}

common::ovstage::NativeOutputWrites PhysicsParticipant::lastOutputWrites() const noexcept
{
    const auto writes = m_impl->execution->lastOutputWrites();
    m_impl->collectedOutputWrites.store(writes, std::memory_order_relaxed);
    return writes;
}

common::ovstage::NativeOutputWrites PhysicsParticipant::getCollectedOutputWrites() const noexcept
{
    return m_impl->collectedOutputWrites.load(std::memory_order_relaxed);
}

bool PhysicsParticipant::lastOutputWroteWithoutRangeHistory() const noexcept
{
    return m_impl->execution->lastOutputWroteWithoutRangeHistory();
}

interfaces::Result<bool> PhysicsParticipant::executeNative(const common::ovstage::NativeActivation& activation)
{
    if (m_impl->failure)
    {
        return interfaces::Unexpected(*m_impl->failure);
    }
    if (!m_impl->attached)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Physics participant is not initialized");
    }
    const auto elapsed = activation.elapsed.count();
    // The first step is at time zero; each later one follows the previous by exactly the elapsed time.
    const bool consistent =
        activation.outputOrdinal > activation.inputOrdinal && elapsed >= 0 &&
        (m_impl->activated ? activation.time > m_impl->time && activation.time - m_impl->time == elapsed :
                             activation.time == 0 && elapsed == 0);
    if (!consistent)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Invalid physics activation coordinates");
    }
    m_impl->applyCommands(activation);
    // The step changes engine state, also when it fails, so nothing published before it is fresh afterwards.
    details::bumpEngineGeneration();
    auto executed = m_impl->guarded("step", true, [&] { return m_impl->execution->execute(activation); });
    if (!executed)
    {
        return executed;
    }
    if (!activation.publishesOutput && executed.getValue())
    {
        return m_impl->fail(interfaces::Status{ interfaces::StatusCode::eInternalError,
                                                "Physics execution reported output outside its output schedule",
                                                {} });
    }
    bool published = false;
    if (const auto publisher = m_impl->publisher())
    {
        auto wrote = m_impl->guarded("publication", true, [&] { return publisher->afterStep(m_impl.get(), activation); });
        if (!wrote)
        {
            return wrote;
        }
        published = wrote.getValue();
    }
    m_impl->time = activation.time;
    PhysicsManager::getInstance()._setParticipantTime(m_impl->config.engine, this, activation.time);
    m_impl->activated = true;
    if (auto accepted = m_impl->cadence->accept(activation.time); !accepted)
    {
        return interfaces::Unexpected(accepted.getError());
    }
    // Without publication the engine writes nothing, but an in-process host still triggers reactive
    // consumers after each step with a scheduled output, which read its state through entity views.
    return activation.publishesOutput && (!m_impl->config.publishTransforms || executed.getValue() || published);
}

std::string PhysicsParticipant::getStagePopulation() const
{
    return m_impl->config.engine;
}

interfaces::Result<std::shared_ptr<PhysicsParticipant>> makePhysics(const PhysicsConfig& config)
{
    switch (config.hierarchyComputationModel)
    {
    case registration::HierarchyComputationModel::eAuto:
    case registration::HierarchyComputationModel::eCpu:
    case registration::HierarchyComputationModel::eGpu:
        break;
    default:
        return error(interfaces::StatusCode::eInvalidArgument, "Unknown hierarchy computation model");
    }
    if (config.engine.empty() || !config.rate.numerator || !config.rate.denominator)
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Physics needs an engine name and a positive rate");
    }
    auto cadence = common::interfaces::Cadence::create(config.rate);
    if (!cadence)
    {
        return interfaces::Unexpected(cadence.getError());
    }
    auto implementation = std::make_unique<PhysicsParticipant::Impl>();
    implementation->config = config;
    const auto divisor = std::gcd(config.rate.numerator, config.rate.denominator);
    implementation->config.rate.numerator /= divisor;
    implementation->config.rate.denominator /= divisor;
    implementation->cadence.emplace(std::move(cadence.getValue()));

    std::optional<registration::EngineExecutionFactory> factory;
    if (!config.engineConfig)
    {
        for (const auto& [id, record] : details::getSimulationSnapshots())
        {
            if (lowercase(record.simulationName) != lowercase(config.engine))
            {
                continue;
            }
            if (factory)
            {
                return error(
                    interfaces::StatusCode::eInvalidArgument, "Physics engine name is ambiguous: " + config.engine);
            }
            factory = record.simulation.executionFactory;
            implementation->registeredEngine = record.simulationName;
            implementation->registeredSimulation = id;
        }
        if (!factory)
        {
            return error(interfaces::StatusCode::eNotFound, "Physics engine is not loaded: " + config.engine);
        }
        if (!*factory)
        {
            return error(
                interfaces::StatusCode::eNotSupported, "Physics engine cannot run as a participant: " + config.engine);
        }
    }
    try
    {
        auto execution = config.engineConfig ? config.engineConfig->createExecution(config.engine) : (*factory)();
        if (!execution)
        {
            return interfaces::Unexpected(execution.getError());
        }
        if (!execution.getValue())
        {
            return error(interfaces::StatusCode::eInternalError, "Physics engine returned no execution");
        }
        implementation->execution = std::move(execution.getValue());
        implementation->closeRequired = bool(config.engineConfig);
        // The execution owns the configured backend, so the participant does not need the settings after creation.
        implementation->config.engineConfig.reset();
    }
    catch (const std::exception& exception)
    {
        return error(
            interfaces::StatusCode::eInternalError, std::string("Physics engine setup threw: ") + exception.what());
    }
    catch (...)
    {
        return error(interfaces::StatusCode::eInternalError, "Physics engine setup threw");
    }
    return std::shared_ptr<PhysicsParticipant>(new PhysicsParticipant(std::move(implementation)));
}

} // namespace manager
} // namespace physics
} // namespace isaacsim
