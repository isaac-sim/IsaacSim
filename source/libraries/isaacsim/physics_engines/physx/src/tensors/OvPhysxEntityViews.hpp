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

#include <dlpack/dlpack.h>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <ovphysx/ovphysx_legacy_types.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/** @brief Return every operation and metadata name the specified PhysX entity factory can expose. */
std::unordered_set<std::string> getPossibleAttributeNames(const std::string& entity);

/**
 * @brief Resolves the device that an ovphysx view's tensors reside on.
 * @details Returns the CUDA device assigned to @p view, if any; otherwise returns the device declared with
 * setTensorDeviceOrdinal, read on each call.
 * @param[in] view View to resolve.
 * @return The resolved device.
 */
isaacsim::common::array::Device resolveOvPhysxDevice(const isaacsim::physics::manager::EntityView& view);

/** @brief Base class for ovphysx tensor entity views that map implementation names to ovphysx tensor bindings. */
class OvPhysxEntityViewBase : public isaacsim::physics::manager::EntityView
{
public:
    OvPhysxEntityViewBase(ovphysx_instance_handle_t handle, const std::vector<std::string>& paths);
    ~OvPhysxEntityViewBase() override;

    ovphysx_instance_handle_t getHandle() const noexcept
    {
        return m_handle;
    }

protected:
    /**
     * @brief Creates the tensor bindings and registers their implementations; called from subclass constructors.
     * @param[in] implementationMap Implementation names and the ovphysx tensor type bound for each.
     * @param[in] pattern Pattern to bind when @p resolvedPaths has no value.
     * @param[in] resolvedPaths Explicit prim paths to bind instead of @p pattern; an empty list yields a view with no
     * entities.
     */
    void _initializeBindings(const std::vector<std::pair<std::string, ovphysx_tensor_type_t>>& implementationMap,
                             const std::string& pattern,
                             const std::optional<std::vector<std::string>>& resolvedPaths = std::nullopt);

    /**
     * @brief Gets the prim paths in the session row order.
     * @return The resolved prim paths, or an empty list when none matched.
     */
    std::vector<std::string> getResolvedPrimPaths() const override;

    /** @brief Gets the device of this view's tensors; see resolveOvPhysxDevice. */
    isaacsim::common::array::Device getDevice() const noexcept override;

    ovphysx_instance_handle_t m_handle;
    // Natural-sorted prim order shared by every tensor on this view.
    std::vector<std::string> m_sessionRowPaths;
};

/** @brief Articulation entity view: DOF positions and velocities, root transforms, and link poses. */
class OvPhysxArticulationEntityView : public OvPhysxEntityViewBase
{
public:
    OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle, const std::string& pattern);
    /**
     * @brief Creates the view from a list of patterns, each a glob or an explicit prim path.
     * @details Matches are concatenated in list order; a path matched by several patterns keeps its first position.
     */
    OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle, const std::vector<std::string>& patterns);

private:
    OvPhysxArticulationEntityView(ovphysx_instance_handle_t handle,
                                  std::vector<std::string> constructionPaths,
                                  std::string pattern,
                                  std::optional<std::vector<std::string>> resolvedPaths);
    std::string m_pattern;
    std::optional<std::vector<std::string>> m_resolvedPaths; // nullopt for single-pattern views
};

/** @brief Rigid body entity view: transforms, velocities, masses, and forces. */
class OvPhysxRigidBodyEntityView : public OvPhysxEntityViewBase
{
public:
    OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle, const std::string& pattern);
    /**
     * @brief Creates the view from a list of patterns, each a glob or an explicit prim path.
     * @details Matches are concatenated in list order; a path matched by several patterns keeps its first position.
     */
    OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle, const std::vector<std::string>& patterns);

private:
    OvPhysxRigidBodyEntityView(ovphysx_instance_handle_t handle,
                               std::vector<std::string> constructionPaths,
                               std::string pattern,
                               std::optional<std::vector<std::string>> resolvedPaths);
    std::string m_pattern;
    std::optional<std::vector<std::string>> m_resolvedPaths; // nullopt for single-pattern views
};

/**
 * @brief Rigid contact entity view: net forces, the force matrix, and detailed contact and friction data.
 * @details Reads ovphysx_query_contacts and packs the groups into the published tensors.
 */
class OvPhysxRigidContactEntityView : public isaacsim::physics::manager::EntityView
{
public:
    OvPhysxRigidContactEntityView(ovphysx_instance_handle_t handle,
                                  const std::vector<std::string>& sensorPatterns,
                                  const std::vector<std::string>& filterPatterns,
                                  int maximumContactDataCount);
    ~OvPhysxRigidContactEntityView() override;

    ovphysx_instance_handle_t getHandle() const noexcept
    {
        return m_handle;
    }

    /** @brief Gets the device of this view's tensors; see resolveOvPhysxDevice. */
    isaacsim::common::array::Device getDevice() const noexcept override;

private:
    /** @brief Host buffers that multi-get reads use when the caller supplies no output buffer. */
    struct ContactBuffers
    {
        std::vector<float> contactForce, contactPoint, contactNormal, contactSeparation;
        std::vector<int32_t> contactCount, contactStartIndex;
        std::vector<float> frictionForce, frictionPoint;
        std::vector<int32_t> frictionCount, frictionStartIndex;
        std::vector<float> rawForce, rawPoint, rawNormal, rawSeparation;
        std::vector<int32_t> rawCount, rawStartIndex;
        std::vector<int64_t> rawActorIdentifier;
    };

    /**
     * @brief Changes the contact-record capacity of the view.
     * @details Recreates the contact binding, resizes the host buffers, and updates the declared output shapes of every
     * read implementation. Has no effect when the capacity already matches.
     * @param[in] requestedCapacity Contact records to retain.
     */
    void _ensureContactCapacity(int32_t requestedCapacity);

    ovphysx_instance_handle_t m_handle;
    int32_t m_sensorCount{ 0 };
    int32_t m_filterCount{ 0 };
    int32_t m_maximumContactDataCount{ 0 };
    /** @brief Sensor patterns used to recreate the binding at a different capacity. */
    std::vector<std::string> m_sensorStrings;
    std::vector<std::string> m_filterStrings;
    // Resolved sensor prims in the order contact rows are published.
    std::vector<std::string> m_sensorPaths;
    uint32_t m_filtersPerSensor{ 0 };
    std::shared_ptr<ContactBuffers> m_buffers;
};

/**
 * @brief Volume deformable body entity view: simulation node positions and velocities, kinematic targets, rest
 * positions, and simulation and collision element indices.
 */
class OvPhysxVolumeDeformableBodyEntityView : public OvPhysxEntityViewBase
{
public:
    OvPhysxVolumeDeformableBodyEntityView(ovphysx_instance_handle_t handle, const std::string& pattern);
    OvPhysxVolumeDeformableBodyEntityView(ovphysx_instance_handle_t handle, const std::vector<std::string>& patterns);

private:
    OvPhysxVolumeDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                          std::vector<std::string> constructionPaths,
                                          std::string pattern,
                                          std::optional<std::vector<std::string>> resolvedPaths);
};

/**
 * @brief Surface deformable body entity view: simulation node positions and velocities, kinematic targets, rest
 * positions, and simulation element indices.
 */
class OvPhysxSurfaceDeformableBodyEntityView : public OvPhysxEntityViewBase
{
public:
    OvPhysxSurfaceDeformableBodyEntityView(ovphysx_instance_handle_t handle, const std::string& pattern);
    OvPhysxSurfaceDeformableBodyEntityView(ovphysx_instance_handle_t handle, const std::vector<std::string>& patterns);

private:
    OvPhysxSurfaceDeformableBodyEntityView(ovphysx_instance_handle_t handle,
                                           std::vector<std::string> constructionPaths,
                                           std::string pattern,
                                           std::optional<std::vector<std::string>> resolvedPaths);
};

/**
 * @brief Deformable material entity view: Young's modulus, Poisson's ratio, and dynamic friction.
 * @details Material tensors reside on the CPU, and prim path metadata is not available.
 */
class OvPhysxDeformableMaterialEntityView : public OvPhysxEntityViewBase
{
public:
    OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle, const std::string& pattern);
    OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle, const std::vector<std::string>& patterns);

private:
    OvPhysxDeformableMaterialEntityView(ovphysx_instance_handle_t handle,
                                        std::vector<std::string> constructionPaths,
                                        std::string pattern,
                                        std::optional<std::vector<std::string>> resolvedPaths);
};

/**
 * @brief SDF shape entity view: evaluates the signed-distance function of the shapes matching a pattern.
 * @details Uses an SDF shape query and ovphysx_evaluate_sdf_shapes. The `"distances-and-gradients"` get
 * implementation takes query points `[N, Q, 3]` through the indices argument and returns `[N, Q, 4]`
 * (gradient x, gradient y, gradient z, distance).
 */
class OvPhysxSdfShapeEntityView : public isaacsim::physics::manager::EntityView
{
public:
    OvPhysxSdfShapeEntityView(ovphysx_instance_handle_t handle, const std::string& pattern, int maximumQueryPointCount);
    ~OvPhysxSdfShapeEntityView() override;

    ovphysx_instance_handle_t getHandle() const noexcept
    {
        return m_handle;
    }

    /**
     * @brief Gets the number of SDF shapes.
     * @details Shapes appear after collision cooking, so the count recorded at construction can still be zero.
     * The scenario reads this after those steps.
     */
    int64_t getEntityCount() const noexcept override;

    /** @brief Gets the device of this view's tensors; see resolveOvPhysxDevice. */
    isaacsim::common::array::Device getDevice() const noexcept override;

private:
    /**
     * @brief Changes the maximum query-point count by recreating the SDF view.
     * @details Has no effect when the count already matches.
     * @param[in] requestedQueryPointCount Query points per shape that the caller submits.
     */
    void _ensureQueryPointCapacity(int32_t requestedQueryPointCount);
    void _refreshShapeCount();

    ovphysx_instance_handle_t m_handle;
    ovphysx_sdf_view_handle_t m_sdfHandle{ 0 };
    int32_t m_shapeCount{ 0 };
    // Scene epoch of the last shape count query; the count is queried again only after the scene changed.
    mutable std::atomic<uint64_t> m_shapeCountEpoch{ 0 };
    int32_t m_maximumQueryPointCount{ 0 };
    /** @brief Pattern used to recreate the SDF view at a different query-point count. */
    std::string m_pattern;
};

/**
 * @brief Creates a view whose only implementation, `"<category>-data"`, is a get implementation that reports no
 * support.
 * @param[in] pattern Pattern recorded as the view's path.
 * @param[in] category Entity type used to name the implementation.
 * @return The unsupported view, with no entities and no resolved prim paths.
 */
std::shared_ptr<isaacsim::physics::manager::EntityView> makeUnsupportedView(const std::string& pattern,
                                                                            const std::string& category);

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
