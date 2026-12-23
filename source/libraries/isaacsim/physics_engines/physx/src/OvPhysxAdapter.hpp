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

#include "OvPhysxStageQueries.hpp"

#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/ovstage/TransformJournalWriter.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

// Only the types header is needed in the interface; the full C API (ovphysx.h)
// is included only in .cpp files to minimize compile-time dependencies.
#include <ovphysx/ovphysx_types.h>

// ovstage instance type for the attached-Stage member; the transform journal
// writer brings the ovstage C API, and the population API is included only in the .cpp.
#include <ovstage/ovstage_api/ovstage_api_types.h>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

namespace physx
{
class PxRigidDynamic;
}

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/**
 * @class OvPhysxAdapter
 * @brief Owns one ovphysx instance and exposes it to the physics manager as a registered simulation.
 * @details
 * Lifecycle:
 * 1. @ref create initializes the process-wide ovphysx state on first use and creates the instance.
 * 2. @ref registerWithManager fills the simulation function tables and registers them with the physics registry.
 * 3. The manager calls the registered functions, for example initialize to attach a caller-owned ovstage Stage and
 *    simulate to step the instance.
 * 4. @ref unregisterFromManager removes the registration. The destructor also unregisters, detaches any attached
 *    Stage without destroying it, and destroys the instance.
 */
class OvPhysxAdapter : public std::enable_shared_from_this<OvPhysxAdapter>
{
public:
    /**
     * @brief Creates an adapter that owns a new ovphysx instance.
     * @return The new adapter.
     * @throws std::runtime_error If ovstage initialization fails (checked on Windows only) or ovphysx cannot create
     *         the instance.
     * @note A failed process-wide ovphysx initialization is not reported; it is treated as another consumer already
     *       owning the ovphysx lifecycle.
     */
    static std::shared_ptr<OvPhysxAdapter> create();

    /**
     * @brief Unregisters the adapter, detaches any attached Stage without destroying it, and destroys the instance.
     */
    ~OvPhysxAdapter();

    /** @brief Not copyable. */
    OvPhysxAdapter(const OvPhysxAdapter&) = delete;
    OvPhysxAdapter& operator=(const OvPhysxAdapter&) = delete;

    /**
     * @brief Registers this adapter with the physics registry.
     * @param[in] name Simulation name to register under.
     * @return The assigned simulation id.
     * @throws std::runtime_error If the registry returns the invalid simulation id.
     */
    size_t registerWithManager(const std::string& name = "physx");

    /** @brief Removes this adapter from the physics registry. Has no effect when it is not registered. */
    void unregisterFromManager();

    /**
     * @brief Gets the ovphysx instance handle that entity views use to create tensor bindings.
     * @return The instance handle.
     */
    ovphysx_instance_handle_t getHandle() const noexcept
    {
        return m_handle;
    }

    /**
     * @brief Gets the simulation id assigned by the physics registry.
     * @return The simulation id, or the invalid simulation id when the adapter is not registered.
     */
    size_t getSimulationId() const noexcept
    {
        return m_simulationId;
    }

    /**
     * @brief Gets the attached caller-owned Stage.
     * @return The attached Stage, or @c nullptr when none is attached. The caller owns the Stage, which must outlive
     *         the attachment.
     */
    ovstage_instance_t* getAttachedStage() const noexcept
    {
        return m_ovstage;
    }

private:
    class Execution;
    OvPhysxAdapter();

    void _buildSimulationBackend(isaacsim::physics::registration::SimulationBackend& simulation);

    /**
     * @brief Detaches the attached caller-owned Stage without destroying it.
     * @return `true` if the Stage was detached or none was attached; `false`, with the Stage still attached, if
     * ovphysx fails to detach it.
     */
    bool _detachOvstage();

    // SimulationFunctions implementations.
    bool _doInitialize(void* callerOvstage, const char* usdIdentifier, ovstage_ordinal_t inputOrdinal = 1);
    bool _doClose();
    int64_t _doGetAttachedStage();
    /**
     * @brief Reports whether ovphysx still borrows a caller-owned Stage.
     * @return `true` while a Stage is attached, independent of the recorded stage id, which can be 0 for an attached
     * Stage.
     */
    bool _doHasAttachedStage() const
    {
        return m_ovstage != nullptr;
    }
    void _doSimulateAsynchronously(float elapsed, float current);
    /** @brief Steps synchronously; @p notify false skips the step and contact subscribers. */
    void _doSimulate(float elapsed, float current, bool notify = true);
    void _doFetchResults();
    bool _doCheckResults();
    bool _doPublishTransformsToStage();
    /** @brief Refreshes legacy kinematic paths when invalidated, or on every call if observation is unavailable. */
    void _refreshLegacyKinematicPaths();
    /**
     * @brief Publishes the world transforms of rigid bodies and articulation links at an assigned ordinal without
     * sealing it.
     * @details Waits for any pending step to finish before publishing.
     * @param[in] readOrdinal Stage ordinal to read the current state from.
     * @param[in] writeOrdinal Stage ordinal to write the transforms at; must be greater than @p readOrdinal.
     * @param[in] requireJournal True to fail when the optional transform journal cannot be written; false to log a
     * warning and continue.
     * @param[in] hierarchyModel World-transform evaluation selected for this execution; automatic for legacy calls.
     * @param[in] kinematicActors Cached native actors. Enabled kinematic poses are published relative to their
     * parent; disabled actors retain their scene transforms. Null leaves all kinematic locals authored for legacy
     * calls.
     * @param[out] outputWrites Receives what the publication wrote when it succeeds; untouched on failure. Null to
     * skip the report.
     * @return `eOutput` if transforms were written, `eNoOutput` if there was nothing to write, or `eFailed` if the
     * adapter is not initialized, no Stage is attached, @p writeOrdinal is not greater than @p readOrdinal, a transform
     * read, conversion, or write failed, a required journal write failed, or an explicitly requested hierarchy model is
     * unavailable or fails to compute.
     */
    isaacsim::physics::registration::PublicationResult _doPublishTransformsAt(
        ovstage_ordinal_t readOrdinal,
        ovstage_ordinal_t writeOrdinal,
        bool requireJournal = true,
        isaacsim::physics::registration::HierarchyComputationModel hierarchyModel =
            isaacsim::physics::registration::HierarchyComputationModel::eAuto,
        const std::map<ovx_primpath_t, ::physx::PxRigidDynamic*>* kinematicActors = nullptr,
        isaacsim::common::ovstage::NativeOutputWrites* outputWrites = nullptr);
    /** @brief Runs the minimal warmup step a participant needs before publishing its initial state. */
    bool _doWarmUp();
    void _doFlushChanges();
    void _doPauseChangeTracking(bool pause);
    bool _doIsChangeTrackingPaused();
    isaacsim::physics::registration::SubscriptionId _doSubscribeContactReport(
        isaacsim::physics::registration::OnContactReportEventFunction callback);
    void _doUnsubscribeContactReport(isaacsim::physics::registration::SubscriptionId subscriptionId);
    uint32_t _doGetTimeStepsPerSecond(int64_t stageId, isaacsim::physics::registration::PathToken scenePath);
    uint64_t _doGetTimestamp();
    uint64_t _doGetStepCount();
    isaacsim::physics::registration::SubscriptionId _doSubscribeStepEvents(
        bool preStep, int order, isaacsim::physics::registration::OnPhysicsStepEventFunction callback);
    void _doUnsubscribeStepEvents(isaacsim::physics::registration::SubscriptionId subscriptionId);
    bool _doIsCapableOfSimulating(const char** schemaNames, size_t count, bool* isCapable);

    /** @brief Fills @p sceneQueryFunctions with this adapter's scene-query implementations. */
    void _fillSceneQueryFunctions(isaacsim::physics::registration::SceneQueryFunctions& sceneQueryFunctions);

    void _fireStepSubscribers(bool preStep, float elapsed);

    /**
     * @brief Reads the completed step's contact report from ovphysx and delivers a copy to the contact subscribers.
     */
    void _fireContactReportSubscribers();

    /**
     * @brief Reference-counted guard for the process-wide ovphysx initialization and shutdown.
     * @details Declared before the other members so it is released last, including when the constructor body throws.
     */
    struct GlobalLifecycleGuard
    {
        GlobalLifecycleGuard();
        ~GlobalLifecycleGuard();
        GlobalLifecycleGuard(const GlobalLifecycleGuard&) = delete;
        GlobalLifecycleGuard& operator=(const GlobalLifecycleGuard&) = delete;
    };
    GlobalLifecycleGuard m_lifecycle;

    ovphysx_instance_handle_t m_handle{ OVPHYSX_INVALID_HANDLE };
    /**
     * @brief Attached caller-owned Stage, which must outlive the attachment; nullptr when none is attached.
     * @details Atomic, like m_attachedStageId, since other threads read both while a run attaches or closes.
     */
    std::atomic<ovstage_instance_t*> m_ovstage{ nullptr };
    // Keeps the borrowed stage and SDK buffers valid until scene-query results have been copied.
    std::mutex m_sceneQueryMutex;
    std::atomic<int64_t> m_attachedStageId{ 0 };
    bool m_initialized{ false };
    bool m_changeTrackingPaused{ false };
    /** @brief Journal chain of this attachment's transform publications. */
    isaacsim::common::ovstage::TransformJournalWriter m_transformJournal;
    /** @brief Prims the latest publication's journal listed, or none when it published no journal. */
    std::optional<std::vector<uint64_t>> m_journalPaths;
    /**
     * @brief Bodies whose rows the latest publication that wrote any row wrote, or none before this attachment's first
     * such publication or when that publication could not name them.
     */
    std::optional<std::vector<uint64_t>> m_writtenPaths;
    // Bodies whose omni:resetXformStack input this attachment has published.
    std::unordered_set<ovx_primpath_t> m_resetBodies;
    /**
     * @brief Rigid-body and articulation-link pose queries that publication keeps open across steps.
     * @details Zero for a query that is not open. Released before the Stage is detached and before the instance is
     * destroyed.
     */
    std::array<ovphysx_query_handle_t, 2> m_poseOutputQueries{};
    /**
     * @brief Stage queries, attribute tokens and buffers that publication and kinematic input reuse across steps.
     * @details Cleared before the Stage is detached.
     */
    details::PublicationCache m_publicationCache;
    // Whether GPU incremental evaluation is available and has not failed for this attachment.
    bool m_gpuHierarchy{ false };
    /** @brief Atomic, since shutdown() unregisters while a step that a held adapter runs may read it. */
    std::atomic<size_t> m_simulationId{ isaacsim::physics::registration::g_kInvalidSimulationId.id };

    std::atomic<uint64_t> m_timestamp{ 0 };
    std::atomic<uint64_t> m_stepCount{ 0 };
    bool m_warmedUp = false;
    std::set<ovx_primpath_t> m_kinematicPaths;
    // Callback state belongs to the adapter so it outlives an execution that cannot unsubscribe.
    std::atomic<bool> m_kinematicActorsStale{ true };
    /** @brief Object-change subscription that keeps the legacy publication's kinematic path cache fresh. */
    ovphysx_subscription_id_t m_legacyObjectChanges{ OVPHYSX_INVALID_SUBSCRIPTION_ID };
    /** @brief Whether the legacy kinematic path cache requires discovery. */
    std::atomic<bool> m_legacyKinematicPathsStale{ true };
    /** @brief Whether legacy publication attempted to subscribe during this attachment. */
    bool m_legacyObservationAttempted{ false };
    /** @brief Set while a Physics participant owns the engine; the manager entry points then refuse to act. */
    std::atomic<bool> m_participantOwned{ false };

    /**
     * @brief Pending asynchronous step task, written by _doSimulateAsynchronously and consumed by _doCheckResults or
     * _doFetchResults.
     * @warning Not synchronized: callers must not run those functions concurrently.
     */
    ovphysx_enqueue_result_t m_pendingStepTask{};
    /**
     * @brief A single-use task receipt is outstanding; cleared by whichever of _doCheckResults or _doFetchResults
     * consumes it.
     */
    bool m_hasPendingStep{ false };
    /** @brief A dispatched asynchronous step still owes its single post-step notification. */
    bool m_postStepPending{ false };
    float m_lastStepElapsed{ 0.0f }; ///< Elapsed time passed to post-step subscribers by _doFetchResults.

    /** @brief Registered step subscriber. */
    struct StepSubscriber
    {
        bool preStep;
        int order;
        /** @brief Shared so that a dispatch takes it without copying the function. */
        std::shared_ptr<const isaacsim::physics::registration::OnPhysicsStepEventFunction> callback;
    };
    /**
     * @brief Guards the subscriber maps and m_nextSubscriptionId. No subscriber is copied, called or destroyed under
     * it: a Python subscriber takes the interpreter lock to do so, which a Python caller holds when it subscribes.
     */
    std::mutex m_subscriberMutex;
    size_t m_nextSubscriptionId{ 1 };
    std::map<size_t, StepSubscriber> m_stepSubscribers;

    /** @brief Contact report subscribers keyed by subscription id. */
    std::map<size_t, std::shared_ptr<const isaacsim::physics::registration::OnContactReportEventFunction>> m_contactSubscribers;
};

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
