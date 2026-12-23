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

#pragma once

#include "isaacsim/physics/manager/Export.h"
#include "isaacsim/physics/manager/PhysicsEvent.hpp"

#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace manager
{

class EntityView;
class PhysicsParticipant;

namespace details
{

/**
 * @brief Tells whether the physics participants attached to a stage write body transforms to it.
 * @details Only participants attached in this process are known: one that joined a simulation from another process
 * attaches to that process's stage, so this process reads its stage as published.
 * @param[in] stageId Stage the participants attached to.
 * @return False while a participant attached to @p stageId has PhysicsConfig::publishTransforms off; true otherwise,
 * including when no participant is attached to it.
 */
ISAACSIM_PHYSICS_MANAGER_API bool publishesTransforms(int64_t stageId);

/**
 * @brief Gets the engines whose physics participants are attached to a stage in this process.
 * @details Only participants attached in this process are known: one that joined a simulation from another process
 * attaches to that process's stage. The active engine, which PhysicsManager::switchPhysicsEngine() selects for the
 * whole process, may differ from them.
 * @param[in] stageId Stage the participants attached to.
 * @return The names the engines registered their simulations under, which a participant's PhysicsConfig::engine
 * matches without regard to case, sorted and without repeats; none when no participant is attached to the stage. A
 * participant made with an engine configuration (PhysicsConfig::engineConfig) names no engine, as its execution does
 * not report the registration it uses.
 */
ISAACSIM_PHYSICS_MANAGER_API std::vector<std::string> participantEngines(int64_t stageId);

/**
 * @brief Tells whether the engine that data calls use, the single active engine, is that of a physics participant
 * attached to a stage in this process.
 * @details The active engine must match an attached participant's engine without regard to case: the name it
 * registered its simulation under, or, for a participant made with an engine configuration
 * (PhysicsConfig::engineConfig), its configured PhysicsConfig::engine, as such a configuration registers its simulation
 * under that name. A match through a configured participant alone also requires that no participant in this process is
 * attached to another stage, as the records cannot tell which stage that engine simulates. The selected engine is
 * assumed to be the one the participant's run schedules; switching engines during a run is not supported, as data
 * calls, and the engine state a run publishes into its stage after each output, would then come from another engine.
 * @param[in] stageId Stage the participants attached to.
 * @return True when the active engine simulates @p stageId as above; false without an attached participant, with no
 * active engine or several, or when the active engine is not that of a participant attached to @p stageId.
 */
ISAACSIM_PHYSICS_MANAGER_API bool simulatesInProcess(int64_t stageId);

/**
 * @brief Gets the engine generation of this process, which changes whenever engine state may have changed.
 * @details bumpEngineGeneration() raises it on entry to and on exit from every EntityView::setData() and
 * EntityView::setDataMulti(), so every engine write through a view, by any caller, and before every physics step, at
 * engine initialization and at close(), which PhysicsParticipant does. A value published from the engine after
 * sampling the generation is still the engine's state while the generation is unchanged. Engine state that changes
 * outside entity views and participants, such as through the engine's own API, is not counted.
 * @return The generation.
 */
ISAACSIM_PHYSICS_MANAGER_API uint64_t engineGeneration() noexcept;

/** @brief Raises the engine generation (engineGeneration()). Safe to call from any thread. */
ISAACSIM_PHYSICS_MANAGER_API void bumpEngineGeneration() noexcept;

} // namespace details

/**
 * @brief Variant value type used to deliver simulation event payload entries.
 */
using SimulationEventPayload = std::unordered_map<std::string, std::variant<float, size_t>>;

/**
 * @brief Callback signature receiving a dictionary of named event payload values.
 */
using SimulationEventFunction = std::function<void(SimulationEventPayload)>;

/**
 * @class PhysicsManager
 * @brief Singleton that manages physics simulations.
 */
class ISAACSIM_PHYSICS_MANAGER_API PhysicsManager
{
public:
    /** @brief Copying the singleton is not allowed. */
    PhysicsManager(const PhysicsManager&) = delete;

    /** @brief Copy-assigning the singleton is not allowed. */
    PhysicsManager& operator=(const PhysicsManager&) = delete;

    /**
     * @brief Gets the singleton instance.
     *
     * @return Singleton instance.
     */
    static PhysicsManager& getInstance();

    /**
     * @brief Reports whether the physics manager is initialized.
     *
     * @return True if the physics manager is initialized, false otherwise.
     */
    bool isInitialized() const;

    /**
     * @brief Sets the physics time step and resets the simulated time and physics-step count to zero.
     *
     * @param[in] deltaTime Physics time step in seconds (default 1/60 s).
     */
    void setup(float deltaTime = 1.0f / 60.0f);

    /**
     * @brief Attaches a USD stage to all active physics simulations.
     * @details
     * Broadcasts the stage to every active backend. If any backend fails, previously
     * succeeded backends are closed before returning. That cleanup can fail, so a false result does not prove
     * that every backend detached the stage; keep the stage alive until invalidate() returns true.
     *
     * On success, marks the manager initialized, resets the simulated time and physics-step count to zero, and
     * triggers the ::PhysicsEvent::ePhysicsInitialized callbacks.
     *
     * @param[in] ovstage Pointer to the caller-owned ovstage instance, or @c nullptr.
     * @param[in] usdStageId USD stage-cache identifier of the stage to attach.
     * @return True if every active backend attached the stage successfully; false if no simulation is registered,
     * no simulation is active, or a backend failed.
     */
    bool initialize(void* ovstage, int64_t usdStageId);

    /**
     * @brief Closes all attached stages and marks the manager as uninitialized.
     *
     * Delegates to the underlying engine close call and propagates its result. If the engine close call returns
     * @c false, one or more engines failed to detach and the manager remains in the initialized state so the caller
     * can retry. The caller must keep any stage pointer alive until this method returns @c true.
     *
     * On success, also resets the simulated time and physics-step count to zero and triggers the
     * ::PhysicsEvent::ePhysicsInvalidated callbacks. Exceptions thrown by a backend close callback propagate.
     *
     * @return @c true if every engine closed successfully; @c false if an engine reported a close failure.
     */
    bool invalidate();

    /**
     * @brief Steps the physics simulation one or more times.
     * @details
     * Each iteration runs one synchronous simulate() step on every active backend, advances the simulated time by
     * the configured time step, then invokes the optional callback. If the callback returns false the loop exits
     * early.
     *
     * @param[in] stepCount Number of physics steps to perform (default 1). Zero or a negative value performs no step.
     * @param[in] callback Callback called after each step as callback(completedSteps, stepCount), where
     * completedSteps counts the steps simulated so far in this call, starting at 1. Return false to stop stepping
     * early.
     *
     * @return Number of steps actually simulated.
     * @throws std::runtime_error if the manager has not been initialized via initialize().
     * @note Exceptions thrown by a backend simulation callback or by @p callback propagate; steps completed before
     * the exception remain counted in the simulated time and physics-step count.
     */
    int step(int stepCount = 1, std::function<bool(int, int)> callback = nullptr);

    /**
     * @brief Publishes the latest simulated transforms to the stages attached to active physics backends.
     *
     * @return `true` if at least one active backend participated and every active backend published successfully;
     *         `false` if no backend participated, a backend does not support publication, or a backend reported
     *         failure.
     * @throws std::runtime_error if the manager has not been initialized via initialize().
     * @note Exceptions thrown by a backend publication callback propagate.
     */
    bool publishTransformsToStage();

    /**
     * @brief Gets the simulation time: the physics-step count times the step size.
     *
     * @return Simulation time in seconds since the last setup(), successful initialize(), or successful
     * invalidate() call, rounded to float.
     */
    float getSimulatedTime() const;

    /**
     * @brief Gets the time represented by an engine's current entity views.
     * @param[in] engine Registered engine name.
     * @return The attached participant's last completed activation time, or else the standalone simulation time
     * (the physics-step count times the configured step size), in nanoseconds.
     */
    int64_t getDataTimestamp(const std::string& engine) const;

    /**
     * @brief Gets the physics-step count since the last setup(), successful initialize(), or successful
     * invalidate() call.
     *
     * @return Physics-step count.
     */
    int getSimulatedPhysicsStepCount() const;

    // --------------------------------------------------------------------------------
    // Callback (subscription to simulation events) management
    // --------------------------------------------------------------------------------

    /**
     * @brief Registers a callback to be triggered when a specific simulation event occurs.
     * @details
     * The callback is invoked with a dictionary populated with the event payload.
     *
     * For ::PhysicsEvent::ePhysicsPreStep and ::PhysicsEvent::ePhysicsPostStep events:
     *   - "elapsed_time" (float): elapsed time since the previous physics step.
     *   - "scene_path" (size_t): USD scene path encoded as size_t.
     *   - "simulation_id" (size_t): identifier of the simulation that produced the event.
     *
     * Step callbacks are subscribed on every registered simulation that supports step events, active or not.
     *
     * ::PhysicsEvent::ePhysicsInitialized and ::PhysicsEvent::ePhysicsInvalidated events are triggered with an empty
     * payload after initialize() and invalidate() succeed, on the calling thread. A PhysicsParticipant triggers them
     * too, on the simulation's worker, after it attaches an engine to its stage and after it releases it. Lifecycle
     * callbacks may be registered and deregistered from any thread, also from inside a lifecycle callback, while
     * another thread triggers lifecycle events. Step callbacks follow the step-subscription rules of
     * subscribePhysicsOnStepEvents(): they must not be registered or deregistered from inside a step callback.
     *
     * @param[in] callback Callback invoked with the event payload dictionary.
     * @param[in] event Event to subscribe to.
     * @param[in] order Subscription order. Lower values run earlier. Callbacks with the same order run in registration
     * order; for step events this holds for the shipped OvPhysX and Newton backends, and a custom backend decides the
     * order of equal values.
     *
     * @return Unique callback identifier on success, or 0 if the event is unsupported,
     * the physics simulation is unavailable, or the subscription failed.
     *
     * @note For step events, exceptions raised by a backend subscription callback propagate to the caller. If an
     * exception occurs after another backend accepted the subscription, that earlier backend subscription may remain
     * active without a callback identifier being returned.
     */
    size_t registerCallback(SimulationEventFunction callback, PhysicsEvent event, int order = 0);

    /**
     * @brief Deregisters a callback.
     * @details A lifecycle callback may be deregistered from any thread, also from inside a lifecycle callback; a step
     * callback as registerCallback() describes. A lifecycle dispatch that took its callbacks before this call, on this
     * thread or another, may still invoke the callback after this returns, so the callback must keep alive what it
     * uses.
     * @param[in] callbackId Callback identifier.
     * @return True if the callback was deregistered; false if the identifier is invalid, or if a backend threw while
     * unsubscribing a step callback, which is removed either way.
     */
    bool deregisterCallback(size_t callbackId) noexcept;

    /**
     * @brief Deregisters every callback previously registered via registerCallback().
     * @details
     * Unsubscribes each tracked physics subscription and clears the internal callback map. Lifecycle callbacks may be
     * deregistered this way from any thread, also from inside a lifecycle callback; step callbacks as
     * registerCallback() describes. Callbacks that other threads register meanwhile may remain registered, and a
     * lifecycle dispatch that took its callbacks before this call may still invoke them after this returns. Identifiers
     * issued in the future continue to be strictly increasing; previously issued identifiers are not reused.
     */
    void deregisterAllCallbacks() noexcept;

    // --------------------------------------------------------------------------------
    // Physics engine management
    // --------------------------------------------------------------------------------

    /**
     * @brief Gets all registered physics engines and their active state.
     *
     * @return Vector of (engine, isActive).
     */
    std::vector<std::pair<std::string, bool>> getRegisteredPhysicsEngines() const;

    /**
     * @brief Switches to a specific physics engine.
     * @details
     * The requested engine name is matched case-insensitively. The other engines that are active when the switch reads
     * the registry are deactivated before the target engine is activated. The switch is not atomic: another thread, or
     * a registry callback, may change the registry meanwhile, such as by activating another engine.
     *
     * @param[in] engine Target engine name.
     * @return True if the target engine exists and switch logic ran; false otherwise.
     */
    bool switchPhysicsEngine(const std::string& engine);

    // --------------------------------------------------------------------------------
    // Physics tensor management
    // --------------------------------------------------------------------------------

    /**
     * @brief Creates a physics tensor entity.
     *
     * @param[in] simulationName Simulation name the entity factory is registered under, matched exactly
     *                           (case-sensitively).
     * @param[in] entityType Type of the entity to create.
     * @param[in] primPathPatterns Prim-path patterns or explicit prim paths to include.
     * @param[in] options Engine-defined construction arguments, such as a contact view's filters, or
     *                    `std::nullopt` to use the engine's defaults. Each engine documents the option
     *                    names it reads and ignores the rest.
     * @return Shared pointer to the entity view, or an empty pointer if the factory returns none.
     * @throws std::out_of_range if no factory is registered for @p simulationName and @p entityType.
     * @throws std::runtime_error if the factory returns a view that is not an EntityView.
     * @note Exceptions thrown by the entity factory propagate.
     */
    std::shared_ptr<EntityView> createEntity(
        const std::string& simulationName,
        const std::string& entityType,
        const std::variant<std::string, std::vector<std::string>>& primPathPatterns,
        const std::optional<isaacsim::physics::registration::EntityOptions>& options = std::nullopt) const;

    /**
     * @brief Reports the entity types able to wrap a set of prim paths.
     *
     * @param[in] simulationName Simulation name the entity-type resolver is registered under, matched exactly
     *                           (case-sensitively).
     * @param[in] primPathPatterns Prim-path patterns or explicit prim paths to classify, as one selection.
     * @return Entity types, such as `"articulation"` or `"rigid-body"`, whose view can wrap all of
     *         @p primPathPatterns; an empty vector if none can.
     * @throws std::out_of_range if no entity-type resolver is registered for @p simulationName.
     * @note Exceptions thrown by the resolver propagate.
     */
    std::vector<std::string> resolveEntityTypes(
        const std::string& simulationName,
        const std::variant<std::string, std::vector<std::string>>& primPathPatterns) const;

private:
    // A PhysicsParticipant attaches and releases engines without this manager, and reports those transitions.
    friend class PhysicsParticipant;
    friend ISAACSIM_PHYSICS_MANAGER_API bool details::publishesTransforms(int64_t stageId);
    friend ISAACSIM_PHYSICS_MANAGER_API std::vector<std::string> details::participantEngines(int64_t stageId);
    friend ISAACSIM_PHYSICS_MANAGER_API bool details::simulatesInProcess(int64_t stageId);

    /**
     * @brief Records or clears the time of an engine's participant activations.
     * @param[in] engine Engine name.
     * @param[in] owner Participant reporting the time. A clear removes only the time this owner recorded, so a
     *            participant released after another took over the engine leaves that one's time in place.
     * @param[in] time Last completed activation time in nanoseconds, or std::nullopt when @p owner releases the
     *            engine.
     */
    void _setParticipantTime(const std::string& engine, const void* owner, std::optional<int64_t> time);

    /** @brief The stage an attached participant attached its engine to. */
    struct AttachedStage
    {
        /** @brief The stage. */
        int64_t stageId;

        /** @brief Name the participant's engine registered its simulation under; empty if it is not known. */
        std::string engine;

        /** @brief Whether the engine writes body transforms to the stage. */
        bool publishesTransforms;

        /** @brief PhysicsConfig::engine of a participant made with an engine configuration; empty otherwise. */
        std::string configuredEngine;
    };

    /**
     * @brief Records or clears the stage of an attached participant.
     * @param[in] owner The participant.
     * @param[in] stage Stage the participant attached its engine to, or std::nullopt when it releases the engine.
     */
    void _setAttachedStage(const void* owner, std::optional<AttachedStage> stage);

    /** @brief Time of an attached participant and the participant that reported it. */
    struct ParticipantTime
    {
        /** @brief Reporting participant. */
        const void* owner;

        /** @brief Last completed activation time in nanoseconds. */
        int64_t time;
    };

    /** @brief Guards m_participantTimes and m_attachedStages. */
    mutable std::mutex m_participantTimesMutex;

    /** @brief Attached participant times, keyed by lowercase engine name. */
    std::unordered_map<std::string, ParticipantTime> m_participantTimes;

    /**
     * @brief Stages of the attached participants, keyed by participant, so that participants of one engine name on
     * several stages keep their own.
     */
    std::unordered_map<const void*, AttachedStage> m_attachedStages;

    /** @brief Construct the singleton physics manager. */
    PhysicsManager() = default;

    /** @brief Whether the physics manager is initialized. */
    bool m_initialized = false;

    /** @brief Physics time step in seconds. */
    float m_deltaTime = 1.0f / 60.0f;

    /** @brief The step count times the step size, in seconds, rounded to float. */
    float m_simulatedTime = 0.0f;

    /** @brief Physics-step count since the last setup(), successful initialize(), or successful invalidate(). */
    int m_simulatedPhysicsStepCount = 0;

    /**
     * @brief The step count times the step size, in nanoseconds; one atomic, so that getDataTimestamp() reads a
     * consistent value on other threads.
     */
    std::atomic<int64_t> m_standaloneTimestamp{ 0 };

    /**
     * @brief Guards m_callbacks, m_lifecycleCallbacks and m_nextCallbackId. Nothing is called under it: not the
     * registry, not a callback, and no callback is copied or destroyed under it, as a Python callback takes the
     * interpreter lock to do so, which the bindings hold when they take this mutex.
     */
    mutable std::mutex m_callbacksMutex;

    /** @brief Callback registration map. */
    std::unordered_map<size_t, isaacsim::physics::registration::SubscriptionId> m_callbacks;

    /** @brief Callback subscribed to a lifecycle event, triggered by the manager itself. */
    struct LifecycleCallback
    {
        /** @brief Subscribed event. */
        PhysicsEvent event;

        /** @brief Subscription order. */
        int order;

        /** @brief Callback to invoke, shared so that a dispatch takes it without copying the function. */
        std::shared_ptr<const SimulationEventFunction> callback;
    };

    /** @brief Lifecycle callback registration map. */
    std::map<size_t, LifecycleCallback> m_lifecycleCallbacks;

    /**
     * @brief Triggers the callbacks subscribed to a lifecycle event, by order and then registration order.
     * @param[in] event Lifecycle event that occurred.
     */
    void _triggerLifecycleEvent(PhysicsEvent event);

    /** @brief Last unique identifier assigned to a registered callback. */
    size_t m_nextCallbackId = 0;
};

} // namespace manager
} // namespace physics
} // namespace isaacsim
