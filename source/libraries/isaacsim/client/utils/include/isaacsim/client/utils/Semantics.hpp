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

#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>


namespace isaacsim
{
namespace client
{
namespace utils
{

namespace interfaces = isaacsim::common::interfaces;

/**
 * @brief Adds semantic labels to a prim under the given taxonomy.
 * @details
 * Applies the @c SemanticsLabelsAPI schema to the prim at @p path (if not already applied),
 * then merges @p labels into the @c semantics:labels:taxonomy attribute. Labels already
 * present on the prim are not duplicated; only new, unique entries are appended.
 *
 * Only the prim at @p path is modified; descendants are not affected.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the target prim in the context.
 * @param[in] labels A single label string or a list of label strings to add.
 * @param[in] taxonomy Name of the semantic taxonomy under which labels are stored (e.g.
 *            @c "class", @c "type"). Defaults to @c "class".
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If the context does not implement IPrim (NOT_SUPPORTED), or if applying the
 *         schema or reading or writing the labels fails, for example when @p path does not refer to an existing prim.
 *
 * @see getLabels(), removeLabels()
 */
ISAACSIM_CLIENT_UTILS_API void addLabels(const std::shared_ptr<interfaces::IContext>& context,
                                         const std::string& path,
                                         const std::variant<std::string, std::vector<std::string>>& labels,
                                         const std::string& taxonomy = "class");

/**
 * @brief Returns all semantic labels on a prim, grouped by taxonomy.
 * @details
 * Inspects the applied schemas of the prim at @p path (and, when @p includeDescendants is @c true,
 * all prims in its subtree) for @c SemanticsLabelsAPI instances. For each found taxonomy the
 * corresponding label values are read and collected.
 *
 * When @p includeDescendants is @c true, labels from the prim and all its descendants are merged
 * into the same result map: for each taxonomy the returned vector is the concatenation of labels
 * from all visited prims in traversal order, which may contain duplicates across prims.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the target prim in the context.
 * @param[in] includeDescendants When @c true, the subtree rooted at @p path is traversed and
 *            labels from all prims are aggregated.
 *
 * @return Map from taxonomy name to the list of label strings for that taxonomy.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If a context read fails, for example when @p path does not refer to an existing
 *         prim, or if a labels attribute does not hold string lists (INVALID_ARGUMENT).
 *
 * @see addLabels(), removeLabels()
 */
ISAACSIM_CLIENT_UTILS_API std::unordered_map<std::string, std::vector<std::string>> getLabels(
    const std::shared_ptr<interfaces::IContext>& context, const std::string& path, bool includeDescendants = false);

/**
 * @brief Removes specific semantic labels from a prim.
 * @details
 * For each taxonomy that has @c SemanticsLabelsAPI applied, any label in @p labels is removed
 * from the corresponding @c semantics:labels:taxonomy attribute. When @p taxonomy is set only
 * that taxonomy is affected; otherwise all taxonomies on the prim are examined. Only the labels of prims that lose a
 * label are written.
 *
 * The @c SemanticsLabelsAPI schema itself is not removed from the prim, even if the label list
 * becomes empty after the operation. Use removeAllLabels() with @p removeTaxonomies set to remove
 * the schema as well.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the target prim in the context.
 * @param[in] labels A single label string or a list of label strings to remove.
 * @param[in] taxonomy When set, restricts removal to the named taxonomy. When @c std::nullopt,
 *            the labels are removed from every taxonomy found on the prim.
 * @param[in] includeDescendants When @c true, the same removal is applied to all prims in the
 *            subtree rooted at @p path.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If a context read or write fails, for example when @p path does not refer to an
 *         existing prim.
 *
 * @see addLabels(), removeAllLabels()
 */
ISAACSIM_CLIENT_UTILS_API void removeLabels(const std::shared_ptr<interfaces::IContext>& context,
                                            const std::string& path,
                                            const std::variant<std::string, std::vector<std::string>>& labels,
                                            const std::optional<std::string>& taxonomy = std::nullopt,
                                            bool includeDescendants = false);

/**
 * @brief Removes all semantic labels from a prim.
 * @details
 * Iterates over every @c SemanticsLabelsAPI instance applied to the prim at @p path and either
 * clears the label list or removes the schema entirely, depending on @p removeTaxonomies.
 *
 * When @p removeTaxonomies is @c false the @c semantics:labels:taxonomy attribute is set to an
 * empty list but the @c SemanticsLabelsAPI schema remains applied. When @p removeTaxonomies is
 * @c true the schema itself is removed from the prim.
 *
 * @param[in] context Simulation context of the prims.
 * @param[in] path USD path of the target prim in the context.
 * @param[in] removeTaxonomies When @c true, also removes the @c SemanticsLabelsAPI schema for
 *            each taxonomy. When @c false, only clears the label values.
 * @param[in] includeDescendants When @c true, the operation is applied to all prims in the
 *            subtree rooted at @p path.
 *
 * @throws std::invalid_argument If @p context is null.
 * @throws interfaces::StatusError If a context read or write fails, for example when @p path does not refer to an
 *         existing prim, or if @p removeTaxonomies is @c true, a visited prim has labels, and the context does
 *         not implement IPrim (NOT_SUPPORTED).
 *
 * @see addLabels(), removeLabels()
 */
ISAACSIM_CLIENT_UTILS_API void removeAllLabels(const std::shared_ptr<interfaces::IContext>& context,
                                               const std::string& path,
                                               bool removeTaxonomies = false,
                                               bool includeDescendants = false);

} // namespace utils
} // namespace client
} // namespace isaacsim
