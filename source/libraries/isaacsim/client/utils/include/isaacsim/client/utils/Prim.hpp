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

#include <isaacsim/client/utils/Export.h>
#include <isaacsim/common/interfaces/IContext.hpp>

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace utils
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Checks whether a string is an absolute prim path whose names are USD identifiers.
 *
 * @param[in] path String to check, such as @c "/World/Cube".
 *
 * @return @c true for an absolute path of one or more identifiers (letters, digits and underscores, not starting
 *         with a digit), @c false otherwise, including for the pseudo-root @c "/" and regular expressions.
 */
ISAACSIM_CLIENT_UTILS_API bool isValidPrimPath(const std::string& path);

/**
 * @brief Returns all prim paths in the context that match the given path expression.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path Literal USD path or regex pattern to match against prims in the context.
 * @param[in] traverse For a literal path: when @c true, also returns all descendants of the matched
 *            prim; when @c false, returns only that prim. A literal path that does not exist is, when @c true,
 *            searched as a pattern instead (see below). For a pattern: when @c false, each
 *            @c '/'-separated segment is matched as a regex level by level; when @c true, the whole
 *            pattern is tested as a single regex against every prim path on the stage. That test is anchored
 *            at the start of the path only, so it is a prefix match: @c "/World/Cub." also returns
 *            @c "/World/Cube_01" and every descendant of @c "/World/Cube".
 *
 * @return Matching prim paths in stage traversal order (depth-first pre-order). A literal path that does not
 *         exist without @p traverse, or a pattern that is not a valid regex, returns an empty list. A literal path
 *         that does not exist with @p traverse falls through to the prefix match, so @c "/World/Cube" returns
 *         @c "/World/Cube_01" and its descendants when @c "/World/Cube" itself is absent.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If a context read fails for a reason other than a missing prim.
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::string> findMatchingPrimPaths(
    const std::shared_ptr<interfaces::IContext>& context, const std::string& path, bool traverse = false);

/**
 * @brief Returns all prims in the subtree rooted at @p path for which @p predicate returns @c true.
 * @details
 * Performs a breadth-first traversal of the context starting at @p path. Each visited prim
 * is tested against @p predicate; those that pass are collected into the result.
 *
 * When @p includeSelf is @c false the root prim itself is skipped and traversal begins with its
 * direct children (depth 1). When @p includeSelf is @c true the root is enqueued at depth 0.
 *
 * When @p maxDepth is set, no prim deeper than @p maxDepth is visited.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the subtree root in the context.
 * @param[in] predicate Callable invoked with the string path of each visited prim; return
 *            @c true to include the prim in the result.
 * @param[in] includeSelf Whether to test and potentially include @p path itself.
 * @param[in] maxDepth Maximum traversal depth relative to @p path, where @p path itself is at
 *            depth 0 and its direct children at depth 1. @c std::nullopt means unlimited depth.
 *            Note that depth is always counted from @p path regardless of @p includeSelf, so
 *            @c maxDepth=0 combined with @c includeSelf=false visits no prim at all: the direct
 *            children the traversal starts from are already at depth 1. Use @c maxDepth=1 to
 *            visit the direct children.
 *
 * @return All prim paths in BFS order for which @p predicate returned @c true.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If reading the children of a visited prim fails, for example when @p path does
 *         not refer to an existing prim and its children are read (always when @p includeSelf is @c false). With
 *         @p includeSelf @c true, a nonexistent @p path is passed to @p predicate unchecked, and no error is raised
 *         when no children are read (@p maxDepth is 0).
 *
 * @see getFirstMatchingChildPrim()
 */
ISAACSIM_CLIENT_UTILS_API std::vector<std::string> getAllMatchingChildPrims(
    const std::shared_ptr<interfaces::IContext>& context,
    const std::string& path,
    const std::function<bool(const std::string&)>& predicate,
    bool includeSelf = false,
    std::optional<std::size_t> maxDepth = std::nullopt);

/**
 * @brief Returns the first prim in the subtree rooted at @p path for which @p predicate returns @c true.
 * @details
 * Performs a breadth-first traversal of the context. Prims are visited in BFS order; the
 * first one for which @p predicate returns @c true is returned immediately and traversal stops.
 *
 * When @p includeSelf is @c false the root prim is skipped and traversal begins with its direct
 * children. When @p includeSelf is @c true the root is the first candidate tested.
 *
 * When @p maxDepth is set, no prim deeper than @p maxDepth is visited.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the subtree root in the context.
 * @param[in] predicate Callable invoked with the string path of each visited prim; return
 *            @c true to select that prim.
 * @param[in] includeSelf Whether to test @p path itself before its descendants.
 * @param[in] maxDepth Maximum traversal depth relative to @p path, where @p path itself is at
 *            depth 0 and its direct children at depth 1. @c std::nullopt means unlimited depth.
 *            Note that depth is always counted from @p path regardless of @p includeSelf, so
 *            @c maxDepth=0 combined with @c includeSelf=false visits no prim at all: the direct
 *            children the traversal starts from are already at depth 1. Use @c maxDepth=1 to
 *            visit the direct children.
 *
 * @return The path of the first matching prim, or @c std::nullopt if no match is found.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If reading the children of a visited prim fails, for example when @p path does
 *         not refer to an existing prim and its children are read (always when @p includeSelf is @c false). With
 *         @p includeSelf @c true, a nonexistent @p path is passed to @p predicate unchecked, and no error is raised
 *         when no children are read (@p maxDepth is 0, or @p predicate accepts @p path).
 *
 * @see getAllMatchingChildPrims()
 */
ISAACSIM_CLIENT_UTILS_API std::optional<std::string> getFirstMatchingChildPrim(
    const std::shared_ptr<interfaces::IContext>& context,
    const std::string& path,
    const std::function<bool(const std::string&)>& predicate,
    bool includeSelf = false,
    std::optional<std::size_t> maxDepth = std::nullopt);

/**
 * @brief Returns the first ancestor of @p path for which @p predicate returns @c true.
 * @details
 * Walks up the parent chain in the context, testing each prim against @p predicate,
 * and returns the first match. Traversal stops before reaching the stage pseudoroot (@c "/");
 * the pseudoroot is never tested or returned.
 *
 * When @p includeSelf is @c false the walk starts from the direct parent of @p path. When
 * @p includeSelf is @c true the walk starts from @p path itself.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path whose ancestors are searched in the context.
 * @param[in] predicate Callable invoked with the string path of each ancestor; return
 *            @c true to select that ancestor.
 * @param[in] includeSelf Whether to test @p path itself before walking up to its parents.
 *
 * @return The path of the first matching ancestor, or @c std::nullopt if no match is found
 *         before reaching the pseudoroot.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If @p path does not refer to an existing prim.
 *
 * @see getFirstMatchingChildPrim()
 */
ISAACSIM_CLIENT_UTILS_API std::optional<std::string> getFirstMatchingParentPrim(
    const std::shared_ptr<interfaces::IContext>& context,
    const std::string& path,
    const std::function<bool(const std::string&)>& predicate,
    bool includeSelf = false);

} // namespace utils
} // namespace client
} // namespace isaacsim
