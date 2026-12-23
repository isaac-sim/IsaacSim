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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/physics_engines/runtime/Export.h>

#include <string>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{

/**
 * @brief Reports, for each listed prim, whether it has all the given API schemas applied.
 *
 * Each entry of @p paths gets its own result, so a prim listed several times is reported each time. A path that
 * names no prim on the stage is reported as @c false. With no schemas, a prim is reported as @c true when it exists.
 * Schemas are matched by their applied name, such as @c "PhysicsRigidBodyAPI", against the stage's @c usd-schemas
 * attribute.
 *
 * Paths are matched exactly, so they must be canonical prim paths, such as the existing paths that resolvePaths()
 * returns; another spelling of a prim's path, such as one with a trailing @c "/", names no prim.
 *
 * When there is at least one schema and every path is a valid prim path, the call reads the applied schemas of the
 * listed prims alone, so its cost follows the number of paths rather than the number of prims on the stage. A valid
 * prim path that names no prim then stays in the stage's path dictionary for the stage's lifetime, as any path a query
 * lists does. Otherwise, or when a listed prim has a write that is not yet sealed, it counts matching prims with stage
 * filters: one query when all or none of the prims match, with mixed selections split in halves.
 *
 * The stage is borrowed for the duration of the call; it must not be destroyed concurrently.
 *
 * @param[in] stage Opaque @c ovstage_instance_t pointer of the stage to query.
 * @param[in] paths Canonical prim paths of the prims to check.
 * @param[in] schemas API schema names that each prim must have applied.
 * @return A 1-D CPU array of dtype @c bool with @c paths.size() elements, true where the prim has every schema
 *         applied.
 * @throws std::invalid_argument If @p stage is @c nullptr or a schema name is empty.
 * @throws std::runtime_error If the stage cannot be queried.
 */
ISAACSIM_PHYSICS_ENGINES_RUNTIME_API common::array::Array haveAppliedSchemas(void* stage,
                                                                             const std::vector<std::string>& paths,
                                                                             const std::vector<std::string>& schemas);

/**
 * @brief Counts, for each listed prim, the prims in its prim range that have all the given API schemas applied.
 *
 * A prim range, as with @c UsdPrimRange, is the prim itself and all its descendants, so @c "/" counts every matching
 * prim on the stage. Each entry of @p paths gets its own count, so prims shared by nested ranges are counted once per
 * entry. A path that names no prim is counted as @c 0. With no schemas, every prim of the range is counted. Schemas
 * are matched as in haveAppliedSchemas().
 *
 * Paths are matched exactly, so they must be canonical prim paths, such as the existing paths that resolvePaths()
 * returns; another spelling of a prim's path, such as one with a trailing @c "/", counts @c 0.
 *
 * The call takes one stage query and reads the paths of every matching prim on the stage, whatever the number of
 * paths, so it is cheapest for schemas that few prims have applied.
 *
 * The stage is borrowed for the duration of the call; it must not be destroyed concurrently.
 *
 * @param[in] stage Opaque @c ovstage_instance_t pointer of the stage to query.
 * @param[in] paths Canonical prim paths of the prims whose ranges are counted.
 * @param[in] schemas API schema names that each counted prim must have applied.
 * @return A 1-D CPU array of dtype @c int64 with @c paths.size() elements, the number of matching prims in each
 *         prim range.
 * @throws std::invalid_argument If @p stage is @c nullptr or a schema name is empty.
 * @throws std::runtime_error If the stage cannot be queried.
 */
ISAACSIM_PHYSICS_ENGINES_RUNTIME_API common::array::Array countAppliedSchemasInPrimRange(
    void* stage, const std::vector<std::string>& paths, const std::vector<std::string>& schemas);

} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
