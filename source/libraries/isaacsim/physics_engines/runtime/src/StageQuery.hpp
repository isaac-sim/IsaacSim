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

#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovx/string_types.h>

#include <cstddef>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{
namespace details
{

/** @brief Stage attribute that holds each prim's path. */
constexpr std::string_view g_kPathAttribute = "usd-path";

/** @brief Stage attribute that holds each prim's applied API schema names. */
constexpr std::string_view g_kSchemasAttribute = "usd-schemas";

/** @brief Path of the stage pseudo-root. */
constexpr std::string_view g_kPseudoRoot = "/";

/**
 * @brief Views a string as an OVX string, without copying it.
 */
ovx_string_t toOvxString(std::string_view text);

/**
 * @brief Makes a filter predicate on a stage attribute.
 * @details The predicate points at @p values, which must outlive it.
 */
ovstage_predicate_t makePredicate(std::string_view attribute,
                                  ovstage_filter_op_t operation,
                                  const ovx_string_t* values,
                                  size_t valueCount);

/**
 * @brief Counts the distinct prims that match all predicates.
 * @throws std::runtime_error If the stage cannot be queried.
 */
size_t countPrims(ovstage_instance_t* stage, const std::vector<ovstage_predicate_t>& predicates);

/**
 * @brief Reads the paths of the prims that match all predicates.
 * @throws std::runtime_error If the stage cannot be queried or read.
 */
std::set<std::string> readPrimPaths(ovstage_instance_t* stage, const std::vector<ovstage_predicate_t>& predicates);

/**
 * @brief Reads which of the given canonical prim paths name a prim of the stage.
 * @details The paths are selected as an explicit list, so the cost follows their number rather than the stage's.
 * @param[in] stage Stage to search.
 * @param[in] paths Canonical absolute prim paths, other than the pseudo-root; repeats are allowed.
 * @return The paths that name a prim.
 * @throws std::runtime_error If the paths cannot be listed or the stage cannot be queried or read.
 */
std::set<std::string> readExistingPrimPaths(ovstage_instance_t* stage, const std::vector<std::string>& paths);

/**
 * @brief Reads which of the given canonical prim paths name a prim that has every given schema applied.
 * @details The paths are selected as an explicit list, so the cost follows their number rather than the stage's.
 * @param[in] stage Stage to search.
 * @param[in] paths Canonical absolute prim paths, other than the pseudo-root; repeats are allowed.
 * @param[in] schemas Schema names that the prims' `usd-schemas` must all hold.
 * @return The paths whose prims have every schema applied, or no value if a listed prim has a change above the write
 *         floor, which a read of the latest values refuses.
 * @throws std::runtime_error If the paths cannot be listed, or the stage cannot be queried or read otherwise.
 */
std::optional<std::set<std::string>> readPrimPathsWithSchemas(ovstage_instance_t* stage,
                                                              const std::vector<std::string>& paths,
                                                              const std::vector<std::string>& schemas);

/**
 * @brief Whether a string is a canonical prim path: absolute, without a trailing "/", and made of one or more names of
 * letters, digits and underscores that do not start with a digit. The pseudo-root is not one.
 */
bool isValidPrimPath(const std::string& primPath);

} // namespace details
} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
