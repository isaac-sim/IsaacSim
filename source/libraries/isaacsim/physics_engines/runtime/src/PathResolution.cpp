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

#include "StageQuery.hpp"

#include <isaacsim/common/string/String.hpp>
#include <isaacsim/physics_engines/runtime/PathResolution.hpp>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <cstddef>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{
namespace
{

using details::g_kPseudoRoot;
using details::isValidPrimPath;

/**
 * @brief Gets the prims whose names match the "/"-separated segments of a pattern, one segment per depth.
 */
std::vector<std::string> matchPattern(const std::set<std::string>& primPaths, const std::string& pattern)
{
    const size_t patternStart = pattern.find_first_not_of('/');
    if (patternStart == std::string::npos)
    {
        return {};
    }
    std::vector<std::regex> segmentExpressions;
    for (const std::string& segment :
         common::string::split(pattern.substr(patternStart, pattern.find_last_not_of('/') - patternStart + 1), "/"))
    {
        try
        {
            segmentExpressions.emplace_back("^" + segment + "$");
        }
        catch (const std::regex_error& regexError)
        {
            throw std::invalid_argument("Invalid regular expression '" + segment + "' in path pattern '" + pattern +
                                        "': " + regexError.what());
        }
    }
    // The ancestors of a prim exist, so matching each name of its path is matching level by level from the root.
    std::vector<std::string> matchedPaths;
    for (const std::string& primPath : primPaths)
    {
        if (primPath == g_kPseudoRoot ||
            static_cast<size_t>(std::count(primPath.begin(), primPath.end(), '/')) != segmentExpressions.size())
        {
            continue;
        }
        const std::vector<std::string> primNames = common::string::split(primPath.substr(1), "/");
        if (std::equal(primNames.begin(), primNames.end(), segmentExpressions.begin(),
                       [](const std::string& primName, const std::regex& segmentExpression)
                       { return std::regex_match(primName, segmentExpression); }))
        {
            matchedPaths.push_back(primPath);
        }
    }
    return matchedPaths;
}

std::string quote(const std::vector<std::string>& quotedPaths)
{
    return quotedPaths.empty() ? "" : "'" + common::string::join(quotedPaths, "', '") + "'";
}

} // namespace

std::tuple<std::vector<std::string>, std::vector<std::string>> resolvePaths(
    void* stage, const std::variant<std::string, std::vector<std::string>>& paths, bool raiseOnMixedPaths)
{
    if (!stage)
    {
        throw std::invalid_argument("resolvePaths: the stage must not be null");
    }
    const std::vector<std::string> inputPaths = std::holds_alternative<std::string>(paths) ?
                                                    std::vector<std::string>{ std::get<std::string>(paths) } :
                                                    std::get<std::vector<std::string>>(paths);
    // Only a pattern needs every prim of the stage. Literal paths are looked up alone, so resolving a few of them costs
    // the same on a large stage as on a small one.
    std::vector<bool> validPaths(inputPaths.size());
    std::vector<std::string> literalPaths;
    bool hasPattern = false;
    for (size_t index = 0; index < inputPaths.size(); ++index)
    {
        const std::string& inputPath = inputPaths[index];
        validPaths[index] = isValidPrimPath(inputPath);
        if (validPaths[index])
        {
            literalPaths.push_back(inputPath);
        }
        else if (inputPath != g_kPseudoRoot)
        {
            hasPattern = true;
        }
    }
    std::set<std::string> primPaths;
    if (hasPattern)
    {
        // Every prim path starts with the pseudo-root, so this prefix selects every prim, including the pseudo-root.
        const ovx_string_t rootPrefix = details::toOvxString(g_kPseudoRoot);
        primPaths = details::readPrimPaths(
            static_cast<ovstage_instance_t*>(stage),
            { details::makePredicate(details::g_kPathAttribute, OVSTAGE_FILTER_OP_PREFIX, &rootPrefix, 1) });
    }
    else
    {
        primPaths = details::readExistingPrimPaths(static_cast<ovstage_instance_t*>(stage), literalPaths);
    }

    std::vector<std::string> existingPaths;
    std::vector<std::string> nonexistentPaths;
    std::vector<std::string> invalidPaths;
    size_t matchedInputCount = 0;
    for (size_t index = 0; index < inputPaths.size(); ++index)
    {
        const std::string& inputPath = inputPaths[index];
        const bool isValid = validPaths[index];
        std::vector<std::string> matchedPaths;
        if (inputPath == g_kPseudoRoot || (isValid && primPaths.count(inputPath)))
        {
            matchedPaths = { inputPath };
        }
        else if (!isValid)
        {
            matchedPaths = matchPattern(primPaths, inputPath);
        }
        if (!matchedPaths.empty())
        {
            ++matchedInputCount;
            existingPaths.insert(existingPaths.end(), matchedPaths.begin(), matchedPaths.end());
        }
        else
        {
            (isValid ? nonexistentPaths : invalidPaths).push_back(inputPath);
        }
    }

    if (raiseOnMixedPaths)
    {
        if (matchedInputCount && !nonexistentPaths.empty())
        {
            throw std::runtime_error(
                "Specified paths include both existing and non-existing prims.\n"
                "Ensure all the paths correspond to existing or non-existing prims only.\n"
                "Given paths: " +
                quote(inputPaths) + "\nNon-existing paths: " + quote(nonexistentPaths) + "\n");
        }
        if (inputPaths.empty() ||
            (matchedInputCount != inputPaths.size() && nonexistentPaths.size() != inputPaths.size()))
        {
            throw std::runtime_error(
                "Specified paths are invalid. Possible reasons:\n"
                " - A regex is used but the stage does not contain any prims matching the regex\n"
                " - A specified path is malformed or contains invalid characters\n"
                "Given paths: " +
                quote(inputPaths) + (nonexistentPaths.empty() ? "" : "\nNon-existing paths: " + quote(nonexistentPaths)) +
                "\nInvalid paths: " + quote(invalidPaths) + "\n");
        }
    }
    return { std::move(existingPaths), std::move(nonexistentPaths) };
}

} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
