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

#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <ovstage/ovstage_api/ovstage_api_types.h>

#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace physx
{

/**
 * @brief Reports the ovphysx entity types whose view can wrap all the prims that a set of paths selects.
 *
 * The paths are resolved with isaacsim::physics_engines::runtime::resolvePaths(), and an entity type is reported when
 * every resolved prim meets its rule:
 * - @c "articulation": the prim, together with its descendants, holds exactly one prim with
 *   @c PhysicsArticulationRootAPI. A prim with @c IsaacRobotAPI is an articulation. A prim without it is reported too,
 *   with a warning, since it may be an articulation asset without the robot schema or a parent of one.
 *
 * Every other entity type requires the API schemas listed on each prim:
 * - @c "rigid-body": @c PhysicsRigidBodyAPI.
 * - @c "rigid-contact": @c PhysxContactReportAPI, which ovphysx requires on every sensor prim.
 * - @c "volume-deformable-body": @c OmniPhysicsDeformableBodyAPI and @c OmniPhysicsVolumeDeformableSimAPI.
 * - @c "surface-deformable-body": @c OmniPhysicsDeformableBodyAPI and @c OmniPhysicsSurfaceDeformableSimAPI.
 * - @c "deformable-material": @c OmniPhysicsDeformableMaterialAPI.
 * - @c "sdf-shape": @c PhysicsCollisionAPI and @c PhysxSDFMeshCollisionAPI, the collision shapes ovphysx samples.
 *
 * The @c "sdf-shape" view takes a single pattern, so it is reported only for one path. A @c "rigid-contact" view covers
 * every path it is given.
 *
 * @param[in] stage Stage that the simulation is attached to, or @c nullptr when none is attached.
 * @param[in] paths Prim paths or path patterns, as one selection.
 * @return The entity types, in the order listed above; an empty vector if @p stage is @c nullptr, the paths select no
 *         prim, or no type can wrap them.
 * @throws std::invalid_argument If a path segment is not a valid regular expression.
 * @throws std::runtime_error If the stage cannot be queried.
 */
std::vector<std::string> resolveOvPhysxEntityTypes(ovstage_instance_t* stage, const std::vector<std::string>& paths);

/**
 * @brief Gets the API schemas that make a prim, by itself, each ovphysx entity type, for
 * isaacsim::physics::registration::TensorRegistry::entityTypesOfSchemas().
 * @details The rules of resolveOvPhysxEntityTypes(), in its order, except that an articulation is only the prim with
 * @c PhysicsArticulationRootAPI, not a parent of one.
 * @return One rule per entity type.
 */
std::vector<isaacsim::physics::registration::EntitySchemaRule> getOvPhysxEntitySchemaRules();

/**
 * @brief Classify explicit paths individually using bulk stage schema queries.
 * @param[in] stage Attached stage, or null when no stage is attached.
 * @param[in] paths Distinct absolute prim paths in result order.
 * @return One ordered list of entity types per prim path.
 */
std::vector<std::vector<std::string>> resolveOvPhysxEntityTypesByPath(ovstage_instance_t* stage,
                                                                      const std::vector<std::string>& paths);

} // namespace physx
} // namespace physics_engines
} // namespace isaacsim
