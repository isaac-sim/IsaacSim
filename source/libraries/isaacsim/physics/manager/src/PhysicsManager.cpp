// SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsEvent.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsSimulation.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{

namespace registration = isaacsim::physics::registration;

namespace
{

const isaacsim::common::logging::Logger g_kLogger("isaacsim.physics.manager");

std::string convertToLowercase(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

} // namespace

PhysicsManager& PhysicsManager::getInstance()
{
    static PhysicsManager s_instance;
    return s_instance;
}

bool PhysicsManager::isInitialized() const
{
    return m_initialized;
}

void PhysicsManager::setup(float deltaTime)
{
    m_deltaTime = deltaTime;
    m_simulatedTime = 0.0f;
    m_simulatedPhysicsStepCount = 0;
    m_standaloneTimestamp = 0;
}

bool PhysicsManager::initialize(void* ovstage, int64_t usdStageId)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsManager.initialize");

    // Check if there are any active simulations
    const std::vector<registration::SimulationId> simulationIds = registration::getSimulationIds();
    const bool anyActiveSimulation =
        std::any_of(simulationIds.begin(), simulationIds.end(),
                    [](const registration::SimulationId& id) { return registration::isSimulationActive(id); });
    if (!anyActiveSimulation)
    {
        return false;
    }

    const std::string usdIdentifier = std::to_string(usdStageId);
    const InitializeResult result = isaacsim::physics::manager::initialize(ovstage, usdIdentifier.c_str());
    if (result == InitializeResult::eOk)
    {
        m_initialized = true;
        m_simulatedTime = 0.0f;
        m_simulatedPhysicsStepCount = 0;
        m_standaloneTimestamp = 0;
        _triggerLifecycleEvent(PhysicsEvent::ePhysicsInitialized);
        return true;
    }
    return false;
}

bool PhysicsManager::invalidate()
{
    if (!isaacsim::physics::manager::close())
    {
        return false;
    }
    m_initialized = false;
    m_simulatedTime = 0.0f;
    m_simulatedPhysicsStepCount = 0;
    m_standaloneTimestamp = 0;
    _triggerLifecycleEvent(PhysicsEvent::ePhysicsInvalidated);
    return true;
}

int PhysicsManager::step(int stepCount, std::function<bool(int, int)> callback)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "PhysicsManager.step");

    if (!m_initialized)
    {
        throw std::runtime_error("PhysicsManager::step called before initialize()");
    }
    // Step the physics simulation
    int currentStep = 0;
    for (; currentStep < stepCount; ++currentStep)
    {
        isaacsim::physics::manager::simulate(m_deltaTime, m_simulatedTime);
        ++m_simulatedPhysicsStepCount;
        // The step count times the step size does not accumulate rounding error, as a float sum of the steps does.
        const double simulatedTime = static_cast<double>(m_simulatedPhysicsStepCount) * static_cast<double>(m_deltaTime);
        m_simulatedTime = static_cast<float>(simulatedTime);
        m_standaloneTimestamp = std::llround(simulatedTime * 1e9);

        if (callback && !callback(currentStep + 1, stepCount))
        {
            return currentStep + 1;
        }
    }
    return currentStep;
}

bool PhysicsManager::publishTransformsToStage()
{
    if (!m_initialized)
    {
        throw std::runtime_error("PhysicsManager::publishTransformsToStage called before initialize()");
    }
    return isaacsim::physics::manager::publishTransformsToStage();
}

int64_t PhysicsManager::getDataTimestamp(const std::string& engine) const
{
    {
        std::lock_guard lock(m_participantTimesMutex);
        if (const auto it = m_participantTimes.find(convertToLowercase(engine)); it != m_participantTimes.end())
        {
            return it->second.time;
        }
    }
    return m_standaloneTimestamp.load();
}

void PhysicsManager::_setParticipantTime(const std::string& engine, const void* owner, std::optional<int64_t> time)
{
    std::lock_guard lock(m_participantTimesMutex);
    const std::string key = convertToLowercase(engine);
    if (time)
    {
        m_participantTimes.insert_or_assign(key, ParticipantTime{ owner, *time });
    }
    else if (const auto it = m_participantTimes.find(key); it != m_participantTimes.end() && it->second.owner == owner)
    {
        m_participantTimes.erase(it);
    }
}

void PhysicsManager::_setAttachedStage(const void* owner, std::optional<AttachedStage> stage)
{
    std::lock_guard lock(m_participantTimesMutex);
    if (stage)
    {
        m_attachedStages.insert_or_assign(owner, std::move(*stage));
    }
    else
    {
        m_attachedStages.erase(owner);
    }
}

namespace details
{

bool publishesTransforms(int64_t stageId)
{
    const auto& manager = PhysicsManager::getInstance();
    std::lock_guard lock(manager.m_participantTimesMutex);
    return std::none_of(manager.m_attachedStages.begin(), manager.m_attachedStages.end(),
                        [stageId](const auto& entry)
                        { return entry.second.stageId == stageId && !entry.second.publishesTransforms; });
}

std::vector<std::string> participantEngines(int64_t stageId)
{
    const auto& manager = PhysicsManager::getInstance();
    std::set<std::string> engines;
    {
        std::lock_guard lock(manager.m_participantTimesMutex);
        for (const auto& [owner, stage] : manager.m_attachedStages)
        {
            if (stage.stageId == stageId && !stage.engine.empty())
            {
                engines.insert(stage.engine);
            }
        }
    }
    return std::vector<std::string>(engines.begin(), engines.end());
}

namespace
{

std::atomic<uint64_t>& generation() noexcept
{
    // Leaked, so a participant or view destroyed during static destruction can still raise it.
    static auto* s_generation = new std::atomic<uint64_t>(0);
    return *s_generation;
}

} // namespace

uint64_t engineGeneration() noexcept
{
    return generation().load();
}

void bumpEngineGeneration() noexcept
{
    generation().fetch_add(1);
}

bool simulatesInProcess(int64_t stageId)
{
    const auto& manager = PhysicsManager::getInstance();
    std::set<std::string> named;
    std::set<std::string> configured;
    bool elsewhere = false;
    {
        std::lock_guard lock(manager.m_participantTimesMutex);
        for (const auto& [owner, stage] : manager.m_attachedStages)
        {
            if (stage.stageId != stageId)
            {
                elsewhere = true;
            }
            else if (!stage.engine.empty())
            {
                named.insert(convertToLowercase(stage.engine));
            }
            else if (!stage.configuredEngine.empty())
            {
                configured.insert(convertToLowercase(stage.configuredEngine));
            }
        }
    }
    // The registry is read after the records' lock is released, which a registry call must not be made under.
    std::optional<std::string> active;
    for (const auto& [engine, isActive] : manager.getRegisteredPhysicsEngines())
    {
        if (!isActive)
        {
            continue;
        }
        if (active)
        {
            return false;
        }
        active = engine;
    }
    if (!active)
    {
        return false;
    }
    return named.count(*active) > 0 || (configured.count(*active) > 0 && !elsewhere);
}

} // namespace details

float PhysicsManager::getSimulatedTime() const
{
    return m_simulatedTime;
}

int PhysicsManager::getSimulatedPhysicsStepCount() const
{
    return m_simulatedPhysicsStepCount;
}

size_t PhysicsManager::registerCallback(SimulationEventFunction callback, PhysicsEvent event, int order)
{
    switch (event)
    {
    case PhysicsEvent::ePhysicsPreStep:
    case PhysicsEvent::ePhysicsPostStep:
    {
        size_t callbackId = 0;
        {
            std::lock_guard lock(m_callbacksMutex);
            callbackId = ++m_nextCallbackId;
        }
        auto onStep = [callback = std::move(callback)](float elapsedTime, const registration::PhysicsStepContext& context)
        {
            SimulationEventPayload payload;
            payload.emplace("elapsed_time", elapsedTime);
            payload.emplace("scene_path", static_cast<size_t>(context.scenePath.path));
            payload.emplace("simulation_id", context.simulationId.id);
            callback(std::move(payload));
        };
        // Subscribed outside the lock: the registry takes its own locks and may call into Python.
        registration::SubscriptionId subscriptionId = isaacsim::physics::manager::subscribePhysicsOnStepEvents(
            event == PhysicsEvent::ePhysicsPreStep, order, std::move(onStep));
        if (subscriptionId != registration::g_kInvalidSubscriptionId)
        {
            std::lock_guard lock(m_callbacksMutex);
            m_callbacks.emplace(callbackId, subscriptionId);
            return callbackId;
        }
        break;
    }
    case PhysicsEvent::ePhysicsInitialized:
    case PhysicsEvent::ePhysicsInvalidated:
    {
        // Copied into the map, so the callback outlives the lock if the insertion throws.
        const auto shared = std::make_shared<const SimulationEventFunction>(std::move(callback));
        std::lock_guard lock(m_callbacksMutex);
        const size_t callbackId = ++m_nextCallbackId;
        m_lifecycleCallbacks.emplace(callbackId, LifecycleCallback{ event, order, shared });
        return callbackId;
    }
    default:
        break;
    }

    return 0;
}

bool PhysicsManager::deregisterCallback(size_t callbackId) noexcept
{
    // Extracted under the lock and released after it, as releasing a callback or unsubscribing may take the
    // interpreter lock.
    decltype(m_lifecycleCallbacks)::node_type lifecycleCallback;
    registration::SubscriptionId subscriptionId = registration::g_kInvalidSubscriptionId;
    {
        std::lock_guard lock(m_callbacksMutex);
        lifecycleCallback = m_lifecycleCallbacks.extract(callbackId);
        if (lifecycleCallback.empty())
        {
            auto stepCallback = m_callbacks.extract(callbackId);
            if (stepCallback.empty())
            {
                return false;
            }
            subscriptionId = stepCallback.mapped();
        }
    }
    if (!lifecycleCallback.empty())
    {
        return true;
    }
    try
    {
        isaacsim::physics::manager::unsubscribePhysicsOnStepEvents(subscriptionId);
    }
    catch (...)
    {
        // Backend threw during unsubscription; the entry is already removed so this callbackId is not retried, but
        // report failure to the caller.
        return false;
    }
    return true;
}

void PhysicsManager::deregisterAllCallbacks() noexcept
{
    decltype(m_callbacks) callbacks;
    decltype(m_lifecycleCallbacks) lifecycleCallbacks;
    {
        std::lock_guard lock(m_callbacksMutex);
        callbacks.swap(m_callbacks);
        lifecycleCallbacks.swap(m_lifecycleCallbacks);
    }
    for (const auto& [callbackId, subscriptionId] : callbacks)
    {
        try
        {
            isaacsim::physics::manager::unsubscribePhysicsOnStepEvents(subscriptionId);
        }
        catch (...)
        {
            // As deregisterCallback(): the callback is removed either way.
        }
    }
}

void PhysicsManager::_triggerLifecycleEvent(PhysicsEvent event)
{
    // Take the matching callbacks first and invoke them without the lock, so a callback may register or deregister
    // callbacks, and other threads may meanwhile.
    std::vector<std::pair<int, std::shared_ptr<const SimulationEventFunction>>> callbacks;
    {
        std::lock_guard lock(m_callbacksMutex);
        for (const auto& [callbackId, entry] : m_lifecycleCallbacks)
        {
            if (entry.event == event)
            {
                callbacks.emplace_back(entry.order, entry.callback);
            }
        }
    }
    // The map iterates by identifier, so a stable sort keeps registration order within the same order.
    std::stable_sort(callbacks.begin(), callbacks.end(),
                     [](const auto& first, const auto& second) { return first.first < second.first; });
    for (const auto& [order, callback] : callbacks)
    {
        // The transition has already happened, so a failing subscriber must not hide it from the others.
        try
        {
            // Each dispatch invokes its own copy, made outside the lock, so concurrent dispatches share no state.
            const SimulationEventFunction invoke = *callback;
            invoke(SimulationEventPayload{});
        }
        catch (const std::exception& error)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "lifecycle callback (order {}) threw: {}", order, error.what());
        }
        catch (...)
        {
            ISAACSIM_LOG_ERROR(g_kLogger, "lifecycle callback (order {}) threw an unknown exception", order);
        }
    }
}

std::vector<std::pair<std::string, bool>> PhysicsManager::getRegisteredPhysicsEngines() const
{
    // One consistent view, so a simulation that another thread unregisters meanwhile is neither half read nor logged as
    // missing; without the function tables, whose last release may take the interpreter lock while a caller holds a
    // lock of its own.
    const std::vector<registration::SimulationInfo> entries = registration::getSimulationInfos();
    std::vector<std::pair<std::string, bool>> engines;
    engines.reserve(entries.size());
    for (const registration::SimulationInfo& entry : entries)
    {
        if (entry.simulationName.empty())
        {
            continue;
        }
        engines.emplace_back(convertToLowercase(entry.simulationName), entry.isActive);
    }
    return engines;
}

bool PhysicsManager::switchPhysicsEngine(const std::string& engine)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsManager.switchPhysicsEngine");

    const std::vector<registration::SimulationId> simulationIds = registration::getSimulationIds();

    const std::string targetEngine = convertToLowercase(engine);
    registration::SimulationId targetSimulationId = registration::g_kInvalidSimulationId;
    for (const registration::SimulationId simulationId : simulationIds)
    {
        std::string simulationName = registration::getSimulationName(simulationId);
        if (simulationName.empty())
        {
            continue;
        }
        if (convertToLowercase(simulationName) == targetEngine)
        {
            targetSimulationId = simulationId;
            break;
        }
    }

    if (targetSimulationId == registration::g_kInvalidSimulationId)
    {
        return false;
    }

    // deactivate all other engines for mutual exclusivity
    for (const registration::SimulationId simulationId : simulationIds)
    {
        if (simulationId == targetSimulationId)
        {
            continue;
        }
        if (registration::isSimulationActive(simulationId))
        {
            registration::deactivateSimulation(simulationId);
        }
    }

    // activate the target engine
    const bool isActive = registration::isSimulationActive(targetSimulationId);
    if (!isActive)
    {
        registration::activateSimulation(targetSimulationId);
    }
    return true;
}

std::shared_ptr<EntityView> PhysicsManager::createEntity(
    const std::string& simulationName,
    const std::string& entityType,
    const std::variant<std::string, std::vector<std::string>>& primPathPatterns,
    const std::optional<isaacsim::physics::registration::EntityOptions>& options) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsManager.createEntity");

    const std::vector<std::string> primPaths = std::holds_alternative<std::string>(primPathPatterns) ?
                                                   std::vector<std::string>{ std::get<std::string>(primPathPatterns) } :
                                                   std::get<std::vector<std::string>>(primPathPatterns);
    const std::shared_ptr<isaacsim::physics::registration::IEntityView> view =
        isaacsim::physics::registration::TensorRegistry::getInstance().createEntity(
            simulationName, entityType, primPaths, options);
    if (!view)
    {
        return nullptr;
    }
    std::shared_ptr<EntityView> entityView = std::dynamic_pointer_cast<EntityView>(view);
    if (!entityView)
    {
        throw std::runtime_error("createEntity: the '" + entityType + "' factory of '" + simulationName +
                                 "' returned a view that is not an EntityView");
    }
    return entityView;
}

std::vector<std::string> PhysicsManager::resolveEntityTypes(
    const std::string& simulationName, const std::variant<std::string, std::vector<std::string>>& primPathPatterns) const
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsManager.resolveEntityTypes");

    const std::vector<std::string> primPaths = std::holds_alternative<std::string>(primPathPatterns) ?
                                                   std::vector<std::string>{ std::get<std::string>(primPathPatterns) } :
                                                   std::get<std::vector<std::string>>(primPathPatterns);
    return isaacsim::physics::registration::TensorRegistry::getInstance().resolveEntityTypes(simulationName, primPaths);
}

} // namespace manager
} // namespace physics
} // namespace isaacsim
