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

#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <ovphysx/ovphysx_types.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

class OvPhysxAdapter;

/**
 * @name Entity options
 * @brief EntityOptions keys read by the entity factories.
 * @details Options that an entity type does not use are ignored, so passing a contact option to a rigid-body view is
 * not an error.
 * @{
 */
/**
 * @brief `"filter-patterns"` (rigid-contact): string or vector of strings naming the contact counterparts to report
 * against.
 */
extern const char* const g_kFilterPatternsOption;
/** @brief `"max-contact-data-count"` (rigid-contact): int64 contact records retained per view; default 1000. */
extern const char* const g_kMaxContactDataCountOption;
/** @brief `"num-points"` (sdf-shape): int64 query points allocated per selected shape; default 1. */
extern const char* const g_kPointCountOption;
/** @} */

/**
 * @brief Stores an adapter so the entity factories can read its ovphysx handle; called by @ref activate.
 * @param[in] simulationId Simulation id the adapter was registered under. An existing entry is replaced.
 * @param[in] adapter Adapter to store; the map keeps a strong reference until @ref removeAdapterHandle.
 */
void storeAdapter(int64_t simulationId, std::shared_ptr<OvPhysxAdapter> adapter);

/**
 * @brief Removes the adapter stored for a simulation id. Has no effect when none is stored.
 * @param[in] simulationId Simulation id passed to @ref storeAdapter.
 */
void removeAdapterHandle(int64_t simulationId);

/**
 * @brief Creates the view for an entity type on an ovphysx instance.
 * @param[in] entityType Entity type, for example `"articulation"` or `"rigid-contact"`.
 * @param[in] handle ovphysx instance handle.
 * @param[in] paths Prim path patterns to bind.
 * @param[in] options Optional construction options; see the entity option keys above.
 * @return The view. An unsupported view is returned when @p handle is invalid or the view binds no get or set
 * operations.
 * @throws std::invalid_argument If @p handle is valid and an option has the wrong type, an integer option is outside
 * `[0, INT_MAX]`, or a type other than the path-list types (`"articulation"`, `"rigid-body"`, the deformable types)
 * receives more than one path. This includes an unknown @p entityType with more than one path.
 * @throws std::out_of_range If @p handle is valid, @p entityType is not an ovphysx entity type, and @p paths holds at
 * most one path.
 * @throws std::logic_error If a tensor type the view registers has no session mapping.
 */
std::shared_ptr<isaacsim::physics::manager::EntityView> makeOvPhysxEntityView(
    const std::string& entityType,
    ovphysx_instance_handle_t handle,
    const std::vector<std::string>& paths,
    const std::optional<isaacsim::physics::registration::EntityOptions>& options = std::nullopt);

/**
 * @brief Declares the `"physx"` engine and registers the ovphysx entity factories and entity-type resolver under a
 *        simulation name.
 * @details Each factory resolves the instance handle of the active simulation registered under @p simulationName
 * when it is called, so distinct names let several simulations coexist. The resolver classifies paths on the Stage
 * attached to that simulation (see resolveOvPhysxEntityTypes()); like the contact reports, it borrows the Stage, so
 * it must not run concurrently with detaching or destroying it.
 * @param[in] simulationName Simulation name that callers pass to createEntity.
 */
void registerOvPhysxEntityFactories(const std::string& simulationName = "physx");

/**
 * @brief Unregisters the ovphysx entity factories and entity-type resolver registered under a simulation name.
 * @param[in] simulationName Simulation name passed to @ref registerOvPhysxEntityFactories.
 */
void unregisterOvPhysxEntityFactories(const std::string& simulationName = "physx");

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
