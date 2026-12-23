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
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>

#include <cctype>
#include <cstddef>
#include <functional>
#include <iterator>
#include <memory>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace client
{
namespace utils
{

namespace
{

using Context = std::shared_ptr<interfaces::IContext>;

constexpr char g_kPseudoRoot[] = "/";

std::string getName(const std::string& path)
{
    return path.substr(path.find_last_of('/') + 1);
}

/**
 * @brief Gets the parent of a prim path; the parent of a root prim is the pseudo-root.
 * @details A path without a separator also maps to the pseudo-root, which ends an ancestor walk.
 */
std::string getParent(const std::string& path)
{
    const auto separator = path.find_last_of('/');
    return separator == 0 || separator == std::string::npos ? std::string(g_kPseudoRoot) : path.substr(0, separator);
}

/**
 * @brief Checks whether a prim exists; a read of a missing prim fails as absent.
 */
bool primExists(const Context& context, const std::string& path)
{
    auto result = getDataInterface(context).read(path, "usd-prim-type");
    if (result.hasValue())
    {
        return true;
    }
    if (interfaces::details::isAbsent(result.getError()))
    {
        return false;
    }
    throw interfaces::StatusError(std::move(result.getError()));
}

std::vector<std::string> flatten(std::vector<std::vector<std::string>> lists)
{
    std::vector<std::string> flat;
    for (auto& list : lists)
    {
        flat.insert(flat.end(), std::make_move_iterator(list.begin()), std::make_move_iterator(list.end()));
    }
    return flat;
}

/**
 * @brief Lists a prim and its descendants in depth-first pre-order, as USD traverses a stage.
 * @details The children are read one depth level per call, then ordered in memory.
 */
std::vector<std::string> listSubtree(const Context& context, const std::string& root)
{
    std::unordered_map<std::string, std::vector<std::string>> childrenOf;
    std::vector<std::string> level{ root };
    while (!level.empty())
    {
        auto levelChildren = readChildren(context, level);
        std::vector<std::string> next;
        for (std::size_t index = 0; index < level.size(); ++index)
        {
            next.insert(next.end(), levelChildren[index].begin(), levelChildren[index].end());
            childrenOf.emplace(level[index], std::move(levelChildren[index]));
        }
        level = std::move(next);
    }
    std::vector<std::string> ordered;
    std::vector<std::string> pending{ root };
    while (!pending.empty())
    {
        std::string path = std::move(pending.back());
        pending.pop_back();
        const auto& children = childrenOf[path];
        pending.insert(pending.end(), children.rbegin(), children.rend());
        ordered.push_back(std::move(path));
    }
    return ordered;
}

/**
 * @brief Matches each path segment against the names of the prims one level deeper, starting at the pseudo-root.
 */
std::vector<std::string> matchSegments(const Context& context, const std::string& path)
{
    const auto start = path.find_first_not_of('/');
    const auto end = path.find_last_not_of('/');
    const std::string trimmed = start == std::string::npos ? "" : path.substr(start, end - start + 1);

    std::vector<std::regex> patterns;
    std::istringstream stream(trimmed);
    std::string token;
    try
    {
        while (std::getline(stream, token, '/'))
        {
            patterns.emplace_back("^" + token + "$");
        }
    }
    catch (const std::regex_error&)
    {
        return {};
    }

    std::vector<std::string> matches;
    std::vector<std::string> roots{ g_kPseudoRoot };
    for (const auto& pattern : patterns)
    {
        matches.clear();
        for (const auto& child : flatten(readChildren(context, roots)))
        {
            if (std::regex_match(getName(child), pattern))
            {
                matches.push_back(child);
            }
        }
        if (matches.empty())
        {
            break;
        }
        roots = matches;
    }
    return matches;
}

/**
 * @brief Visits the subtree of a prim breadth-first until the visitor returns false.
 * @details The children are read one depth level per call.
 */
template <class Visit>
void visitDescendants(const Context& context,
                      const std::string& path,
                      bool includeSelf,
                      std::optional<std::size_t> maxDepth,
                      Visit&& visit)
{
    std::size_t depth = includeSelf ? 0 : 1;
    std::vector<std::string> level =
        includeSelf ? std::vector<std::string>{ path } : flatten(readChildren(context, { path }));
    while (!level.empty() && (!maxDepth.has_value() || depth <= maxDepth.value()))
    {
        for (const auto& currentPath : level)
        {
            if (!visit(currentPath))
            {
                return;
            }
        }
        if (maxDepth.has_value() && depth == maxDepth.value())
        {
            return;
        }
        level = flatten(readChildren(context, level));
        ++depth;
    }
}

} // namespace

bool isValidPrimPath(const std::string& path)
{
    if (path.size() < 2 || path.front() != '/' || path.back() == '/')
    {
        return false;
    }
    std::istringstream stream(path.substr(1));
    std::string name;
    while (std::getline(stream, name, '/'))
    {
        if (name.empty() || std::isdigit(static_cast<unsigned char>(name.front())))
        {
            return false;
        }
        for (const char character : name)
        {
            if (!std::isalnum(static_cast<unsigned char>(character)) && character != '_')
            {
                return false;
            }
        }
    }
    return true;
}

std::vector<std::string> findMatchingPrimPaths(const std::shared_ptr<interfaces::IContext>& context,
                                               const std::string& path,
                                               bool traverse)
{
    requireContext(context);
    if (path == g_kPseudoRoot)
    {
        return traverse ? listSubtree(context, g_kPseudoRoot) : std::vector<std::string>{ g_kPseudoRoot };
    }
    // A literal path is looked up directly, and selects its subtree when traversing.
    if (isValidPrimPath(path))
    {
        if (primExists(context, path))
        {
            return traverse ? listSubtree(context, path) : std::vector<std::string>{ path };
        }
        if (!traverse)
        {
            return {};
        }
    }
    if (!traverse)
    {
        return matchSegments(context, path);
    }
    std::vector<std::string> result;
    std::regex pattern;
    try
    {
        pattern = std::regex(path);
    }
    catch (const std::regex_error&)
    {
        return result;
    }
    for (const auto& prim : listSubtree(context, g_kPseudoRoot))
    {
        if (prim != g_kPseudoRoot && std::regex_search(prim, pattern, std::regex_constants::match_continuous))
        {
            result.push_back(prim);
        }
    }
    return result;
}

std::vector<std::string> getAllMatchingChildPrims(const std::shared_ptr<interfaces::IContext>& context,
                                                  const std::string& path,
                                                  const std::function<bool(const std::string&)>& predicate,
                                                  bool includeSelf,
                                                  std::optional<std::size_t> maxDepth)
{
    std::vector<std::string> result;
    visitDescendants(requireContext(context), path, includeSelf, maxDepth,
                     [&](const std::string& currentPath)
                     {
                         if (predicate(currentPath))
                         {
                             result.push_back(currentPath);
                         }
                         return true;
                     });
    return result;
}

std::optional<std::string> getFirstMatchingChildPrim(const std::shared_ptr<interfaces::IContext>& context,
                                                     const std::string& path,
                                                     const std::function<bool(const std::string&)>& predicate,
                                                     bool includeSelf,
                                                     std::optional<std::size_t> maxDepth)
{
    std::optional<std::string> result;
    visitDescendants(requireContext(context), path, includeSelf, maxDepth,
                     [&](const std::string& currentPath)
                     {
                         if (predicate(currentPath))
                         {
                             result = currentPath;
                             return false;
                         }
                         return true;
                     });
    return result;
}

std::optional<std::string> getFirstMatchingParentPrim(const std::shared_ptr<interfaces::IContext>& context,
                                                      const std::string& path,
                                                      const std::function<bool(const std::string&)>& predicate,
                                                      bool includeSelf)
{
    // Reading the parent checks that the prim exists; the ancestors of an existing prim exist.
    const std::string parent = readStrings(requireContext(context), { path }, "usd-parent").front();
    std::string currentPath = includeSelf ? path : parent;
    while (!currentPath.empty() && currentPath != g_kPseudoRoot)
    {
        if (predicate(currentPath))
        {
            return currentPath;
        }
        currentPath = getParent(currentPath);
    }
    return std::nullopt;
}

} // namespace utils
} // namespace client
} // namespace isaacsim
