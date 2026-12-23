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

#include <isaacsim/physics_engines/runtime/Export.h>

#include <string>
#include <tuple>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{

/**
 * @brief Resolves prim paths and path patterns to the prims they select on an OVStage stage.
 *
 * Each input is resolved on its own, as follows:
 * - @c "/" selects the pseudo-root.
 * - A valid prim path (see below) selects the prim at that path if it exists, and is otherwise a non-existing path.
 * - Any other input is a pattern. Its leading and trailing @c "/" are trimmed and the rest is split on @c "/". Each
 *   segment is an ECMAScript regular expression that must match a whole prim name, level by level from the
 *   pseudo-root. An empty inner segment, as in @c "/World//Robot", matches no prim. The matches of one pattern are
 *   sorted by path. A pattern that matches no prim is an invalid path.
 *
 * A valid prim path is absolute, does not end with @c "/", and consists of one or more names made of letters, digits
 * and underscores that do not start with a digit.
 *
 * A regular expression in the first segment is matched against every root-level prim, including any that the stage
 * keeps for itself, such as @c "/__Fabric_StageInfo".
 *
 * When every input is @c "/" or a valid prim path, only those prims are looked up, so the cost follows the number of
 * inputs rather than the number of prims on the stage. Any pattern among the inputs reads every prim path of the stage.
 * A valid prim path that names no prim stays in the stage's path dictionary for the stage's lifetime, as any path a
 * query lists does.
 *
 * When @p raiseOnMixedPaths is @c true, the inputs must either all select existing prims or all be non-existing
 * paths; otherwise, including when there are no inputs, the call throws @c std::runtime_error.
 *
 * The stage is borrowed for the duration of the call; it must not be destroyed concurrently.
 *
 * @param[in] stage Opaque @c ovstage_instance_t pointer of the stage to search.
 * @param[in] paths A prim path or path pattern, or a list of them.
 * @param[in] raiseOnMixedPaths Whether to throw unless every input selects existing prims or every input is a
 *                              non-existing path.
 * @return A tuple of (existing paths, non-existing paths). The existing paths list the matches of each input, in input
 *         order, so a prim that several inputs select is listed once per input. The non-existing paths list, in input
 *         order, the valid prim paths that name no prim. Invalid paths appear in neither list.
 * @throws std::invalid_argument If @p stage is @c nullptr or a segment is not a valid regular expression.
 * @throws std::runtime_error If @p raiseOnMixedPaths is @c true and the inputs neither all select existing prims nor
 *         all are non-existing paths, or if the stage cannot be queried.
 */
ISAACSIM_PHYSICS_ENGINES_RUNTIME_API std::tuple<std::vector<std::string>, std::vector<std::string>> resolvePaths(
    void* stage, const std::variant<std::string, std::vector<std::string>>& paths, bool raiseOnMixedPaths = true);

} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
