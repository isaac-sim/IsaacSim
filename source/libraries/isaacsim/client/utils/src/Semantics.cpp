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

#include <isaacsim/client/utils/Context.hpp>
#include <isaacsim/client/utils/Prim.hpp>
#include <isaacsim/client/utils/Semantics.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace utils
{

namespace
{

constexpr std::string_view g_kLabelsApiPrefix = "SemanticsLabelsAPI:";

using Context = std::shared_ptr<interfaces::IContext>;

std::vector<std::string> toVectorString(const std::variant<std::string, std::vector<std::string>>& labels)
{
    return std::holds_alternative<std::string>(labels) ? std::vector<std::string>{ std::get<std::string>(labels) } :
                                                         std::get<std::vector<std::string>>(labels);
}

std::string getLabelsAttribute(const std::string& taxonomy)
{
    return "semantics:labels:" + taxonomy;
}

/**
 * @brief Reads the labels of one taxonomy, one list per prim, in one call.
 */
std::vector<std::vector<std::string>> readLabels(const Context& context,
                                                 const std::vector<std::string>& paths,
                                                 const std::string& taxonomy)
{
    return readStringLists(context, paths, getLabelsAttribute(taxonomy));
}

/**
 * @brief Writes the labels of one taxonomy, one list per prim, in one call.
 */
void writeLabels(const Context& context,
                 const std::vector<std::string>& paths,
                 const std::string& taxonomy,
                 std::vector<std::vector<std::string>> labels)
{
    take(getDataInterface(context).write(
        interfaces::PrimPaths(paths), getLabelsAttribute(taxonomy), interfaces::Values(std::move(labels))));
}

/**
 * @brief Groups the selected prims by the taxonomies of their applied labels schemas.
 * @details The applied schemas of every selected prim are read in one call. Within a taxonomy, the prims keep their
 * traversal order.
 *
 * @return The selected prims that have labels, per taxonomy.
 */
std::unordered_map<std::string, std::vector<std::string>> groupByTaxonomy(const Context& context,
                                                                          const std::string& path,
                                                                          bool includeDescendants)
{
    const std::vector<std::string> paths =
        includeDescendants ? getAllMatchingChildPrims(
                                 context, path, [](const std::string&) { return true; }, /*includeSelf=*/true) :
                             std::vector<std::string>{ path };
    const auto schemaLists = readStringLists(context, paths, "usd-schemas");
    std::unordered_map<std::string, std::vector<std::string>> pathsByTaxonomy;
    for (std::size_t index = 0; index < paths.size(); ++index)
    {
        for (const auto& schema : schemaLists[index])
        {
            if (!schema.rfind(g_kLabelsApiPrefix, 0))
            {
                pathsByTaxonomy[schema.substr(g_kLabelsApiPrefix.size())].push_back(paths[index]);
            }
        }
    }
    return pathsByTaxonomy;
}

} // namespace

void addLabels(const std::shared_ptr<interfaces::IContext>& context,
               const std::string& path,
               const std::variant<std::string, std::vector<std::string>>& labels,
               const std::string& taxonomy)
{
    take(getPrimInterface(context).applyApi(path, "SemanticsLabelsAPI", taxonomy));
    auto existingLabels = readLabels(context, { path }, taxonomy).front();
    for (const auto& label : toVectorString(labels))
    {
        if (std::find(existingLabels.begin(), existingLabels.end(), label) == existingLabels.end())
        {
            existingLabels.push_back(label);
        }
    }
    std::vector<std::vector<std::string>> rows;
    rows.push_back(std::move(existingLabels));
    writeLabels(context, { path }, taxonomy, std::move(rows));
}

std::unordered_map<std::string, std::vector<std::string>> getLabels(const std::shared_ptr<interfaces::IContext>& context,
                                                                    const std::string& path,
                                                                    bool includeDescendants)
{
    std::unordered_map<std::string, std::vector<std::string>> result;
    for (const auto& [taxonomy, paths] : groupByTaxonomy(requireContext(context), path, includeDescendants))
    {
        auto& destination = result[taxonomy];
        for (auto& labels : readLabels(context, paths, taxonomy))
        {
            destination.insert(
                destination.end(), std::make_move_iterator(labels.begin()), std::make_move_iterator(labels.end()));
        }
    }
    return result;
}

void removeLabels(const std::shared_ptr<interfaces::IContext>& context,
                  const std::string& path,
                  const std::variant<std::string, std::vector<std::string>>& labels,
                  const std::optional<std::string>& taxonomy,
                  bool includeDescendants)
{
    const auto labelList = toVectorString(labels);
    const std::unordered_set<std::string> labelsToRemove(labelList.begin(), labelList.end());
    const auto isRemoved = [&](const std::string& label) { return labelsToRemove.count(label) > 0; };
    for (const auto& [currentTaxonomy, paths] : groupByTaxonomy(requireContext(context), path, includeDescendants))
    {
        if (taxonomy.has_value() && currentTaxonomy != *taxonomy)
        {
            continue;
        }
        // Write back only the prims that lose a label, so that unchanged prims gain no authored opinion.
        auto currentLabels = readLabels(context, paths, currentTaxonomy);
        std::vector<std::string> changedPaths;
        std::vector<std::vector<std::string>> changedLabels;
        for (std::size_t index = 0; index < paths.size(); ++index)
        {
            auto& primLabels = currentLabels[index];
            const auto removed = std::remove_if(primLabels.begin(), primLabels.end(), isRemoved);
            if (removed != primLabels.end())
            {
                primLabels.erase(removed, primLabels.end());
                changedPaths.push_back(paths[index]);
                changedLabels.push_back(std::move(primLabels));
            }
        }
        if (!changedPaths.empty())
        {
            writeLabels(context, changedPaths, currentTaxonomy, std::move(changedLabels));
        }
    }
}

void removeAllLabels(const std::shared_ptr<interfaces::IContext>& context,
                     const std::string& path,
                     bool removeTaxonomies,
                     bool includeDescendants)
{
    for (const auto& [taxonomy, paths] : groupByTaxonomy(requireContext(context), path, includeDescendants))
    {
        if (removeTaxonomies)
        {
            take(getPrimInterface(context).removeApi(interfaces::PrimPaths(paths), "SemanticsLabelsAPI", taxonomy));
        }
        else
        {
            writeLabels(context, paths, taxonomy, std::vector<std::vector<std::string>>(paths.size()));
        }
    }
}

} // namespace utils
} // namespace client
} // namespace isaacsim
