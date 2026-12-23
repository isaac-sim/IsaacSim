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

#include <isaacsim/common/ovstage/AppliedSchemas.hpp>
#include <isaacsim/common/ovstage/ReadColumn.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/string/String.hpp>
#include <ovstage/ovstage_api/ovstage_api_utils.h>
#include <ovx/path_dictionary/path_dictionary_utils.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics_engines
{
namespace runtime
{
namespace details
{
namespace
{

void check(bool succeeded, std::string_view action, std::string_view detail = {})
{
    if (!succeeded)
    {
        throw std::runtime_error("Failed to " + std::string(action) + (detail.empty() ? "" : ": ") + std::string(detail));
    }
}

void check(ovstage_instance_t* stage, ovstage_api_status_t status, std::string_view action)
{
    if (status != OVSTAGE_OK)
    {
        const char* description = ovstage_get_error_string(stage, status);
        check(false, action, description ? description : "status " + std::to_string(static_cast<int>(status)));
    }
}

/**
 * @brief Checks a path-dictionary result, releasing the error that the dictionary owns.
 */
void check(path_dictionary_instance_t* dictionary, const ovx_api_result_t& result, std::string_view action)
{
    if (result.status != OVX_API_SUCCESS)
    {
        const std::string detail = result.error.ptr ? std::string(result.error.ptr, result.error.length) : "";
        if (result.error.ptr)
        {
            path_dictionary_release_error(dictionary, result.error);
        }
        check(false, action, detail);
    }
}

std::string toString(path_dictionary_instance_t* dictionary, ovx_primpath_t primPath)
{
    // Grow the token buffer until it holds every name of the path.
    std::vector<ovx_token_t> tokenBuffer(64);
    ovx_token_t* pathTokens = nullptr;
    size_t tokenCount = 0;
    for (size_t processedCount = 0;; tokenBuffer.resize(tokenBuffer.size() * 2))
    {
        check(dictionary,
              path_dictionary_get_tokens_from_paths(dictionary, &primPath, 1, tokenBuffer.data(), tokenBuffer.size(),
                                                    &pathTokens, &tokenCount, &processedCount),
              "split a stage prim path");
        // The tokens point into the buffer, so it must not be resized once the path fits.
        if (processedCount == 1)
        {
            break;
        }
    }
    std::vector<ovx_string_t> nameStrings(tokenCount);
    if (tokenCount)
    {
        check(dictionary, path_dictionary_get_strings_from_tokens(dictionary, pathTokens, tokenCount, nameStrings.data()),
              "name a stage prim path");
    }
    std::vector<std::string> primNames;
    for (const ovx_string_t& nameString : nameStrings)
    {
        primNames.emplace_back(nameString.ptr, nameString.length);
    }
    return "/" + common::string::join(primNames, "/");
}

/**
 * @brief Queries the prims that match all predicates into @p query.
 */
void runQuery(ovstage_instance_t* stage,
              const std::vector<ovstage_predicate_t>& predicates,
              isaacsim::common::ovstage::QueryLease& query)
{
    const ovstage_filter_t filter{ predicates.data(), predicates.size() };
    const ovstage_enqueue_result_t operation = ovstage_query(stage, &filter, nullptr, 0, query.getHandleSlot());
    // The operation borrows the filter, so it completes before the filter goes out of scope.
    isaacsim::common::ovstage::waitAndReleaseOperation(stage, operation);
    check(stage, operation.status, "query the stage prims");
    check(query.get() != OVSTAGE_INVALID_QUERY_HANDLE, "query the stage prims", "no query handle was returned");
}

} // namespace

ovx_string_t toOvxString(std::string_view text)
{
    return { text.data(), text.size() };
}

ovstage_predicate_t makePredicate(std::string_view attribute,
                                  ovstage_filter_op_t operation,
                                  const ovx_string_t* values,
                                  size_t valueCount)
{
    ovstage_predicate_t predicate{};
    predicate.attribute = { OVX_INVALID_TOKEN, toOvxString(attribute) };
    predicate.op = operation;
    predicate.values = values;
    predicate.value_count = valueCount;
    return predicate;
}

size_t countPrims(ovstage_instance_t* stage, const std::vector<ovstage_predicate_t>& predicates)
{
    isaacsim::common::ovstage::QueryLease query(stage);
    runQuery(stage, predicates, query);
    ovstage_query_result_t result{};
    check(stage, ovstage_fetch_query_result(stage, query.get(), OVSTAGE_TIMEOUT_INFINITE, &result),
          "fetch the stage query result");
    const size_t count = result.total_prim_count;
    ovstage_release_query_result(stage, &result);
    return count;
}

namespace
{

/**
 * @brief Interns attribute or schema names as tokens of the stage's path dictionary.
 */
std::vector<ovx_token_t> internNames(path_dictionary_instance_t* dictionary, const std::vector<std::string_view>& names)
{
    std::vector<ovx_string_t> strings;
    strings.reserve(names.size());
    for (const std::string_view name : names)
    {
        strings.push_back(toOvxString(name));
    }
    std::vector<ovx_token_t> tokens(names.size(), OVX_INVALID_TOKEN);
    if (!names.empty())
    {
        check(dictionary,
              path_dictionary_create_tokens_from_strings(dictionary, strings.data(), strings.size(), tokens.data()),
              "intern stage names");
    }
    return tokens;
}

/**
 * @brief Reads one attribute of the prims that @p query selects, calling @p visit with the path and the column of
 * every prim row that holds a value.
 * @return False, possibly after some visits, if a selected change above the write floor refused the read.
 * @throws std::runtime_error If the read fails otherwise.
 */
template <class Visit>
bool visitQueriedRows(ovstage_instance_t* stage,
                      path_dictionary_instance_t* dictionary,
                      const isaacsim::common::ovstage::QueryLease& query,
                      std::string_view attribute,
                      Visit&& visit)
{
    const ovx_token_t attributeToken = internNames(dictionary, { attribute }).front();
    ovstage_ordinal_range_t ordinalRange{};
    ordinalRange.end_ordinal = OVSTAGE_ORDINAL_MAX;
    isaacsim::common::ovstage::ReadLease read(stage);
    const ovstage_enqueue_result_t readOperation =
        ovstage_read_attributes(stage, query.get(), &attributeToken, 1, ordinalRange, read.getHandleSlot());
    isaacsim::common::ovstage::waitAndReleaseOperation(stage, readOperation);
    if (readOperation.status == OVSTAGE_ERROR_WRITE_FLOOR_VIOLATION)
    {
        return false;
    }
    check(stage, readOperation.status, "read the stage prims");
    check(read.get() != OVSTAGE_INVALID_READ_HANDLE, "read the stage prims");

    isaacsim::common::ovstage::ReadGroupLease readGroup;
    for (;;)
    {
        const ovstage_api_status_t fetchStatus = read.fetch(readGroup);
        if (fetchStatus == OVSTAGE_ERROR_END_OF_ITERATION)
        {
            return true;
        }
        if (fetchStatus == OVSTAGE_ERROR_WRITE_FLOOR_VIOLATION)
        {
            return false;
        }
        check(stage, fetchStatus, "fetch the stage prims");
        const auto column = isaacsim::common::ovstage::singleColumnView(readGroup.get());
        check(column.has_value(), "read one column per group");
        if (column->is_delete)
        {
            continue;
        }
        const ovstage_prim_group_t& prims = readGroup->prims;
        for (uint32_t rowIndex = 0; rowIndex < prims.count; ++rowIndex)
        {
            // A listed path that names no prim may take a row without a value.
            if (!isaacsim::common::ovstage::rowPresent(*column, rowIndex))
            {
                continue;
            }
            const size_t listIndex = isaacsim::common::ovstage::primListIndex(prims, rowIndex);
            ovx_primpath_t primPath{};
            size_t pathCount = 0;
            check(dictionary,
                  path_dictionary_get_paths_from_path_list(dictionary, prims.list, listIndex, 1, &primPath, &pathCount),
                  "list the stage prim paths");
            check(pathCount == 1, "list the stage prim paths");
            visit(toString(dictionary, primPath), *column, rowIndex);
        }
    }
}

/**
 * @brief A query over an explicit list of prim paths, which selects them without evaluating a filter over every prim
 * of the stage.
 */
class ListQuery
{
public:
    ListQuery(ovstage_instance_t* stage, path_dictionary_instance_t* dictionary, const std::vector<std::string>& paths)
        : list(dictionary), query(stage)
    {
        std::vector<ovx_string_t> pathStrings;
        pathStrings.reserve(paths.size());
        for (const std::string& path : paths)
        {
            pathStrings.push_back(toOvxString(path));
        }
        check(dictionary,
              path_dictionary_create_path_list_from_strings(
                  dictionary, pathStrings.data(), pathStrings.size(), list.getHandleSlot()),
              "list the requested prim paths");
        check(stage, ovstage_query_from_path_list(stage, list.get(), query.getHandleSlot()), "query the requested prims");
        check(query.get() != OVSTAGE_INVALID_QUERY_HANDLE, "query the requested prims", "no query handle was returned");
    }

    // The list outlives the query built from it, which is declared after it and so released first.
    isaacsim::common::ovstage::PathListLease list;
    isaacsim::common::ovstage::QueryLease query;
};

path_dictionary_instance_t* getDictionary(ovstage_instance_t* stage)
{
    path_dictionary_instance_t* dictionary = ovstage_get_path_dictionary(stage);
    check(dictionary != nullptr, "get the stage path dictionary");
    return dictionary;
}

} // namespace

bool isValidPrimPath(const std::string& primPath)
{
    static const std::regex s_kValidPath("(/[A-Za-z_][A-Za-z0-9_]*)+");
    return std::regex_match(primPath, s_kValidPath);
}

std::set<std::string> readPrimPaths(ovstage_instance_t* stage, const std::vector<ovstage_predicate_t>& predicates)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.runtime");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "runtime.readPrimPaths");

    path_dictionary_instance_t* dictionary = getDictionary(stage);
    isaacsim::common::ovstage::QueryLease query(stage);
    runQuery(stage, predicates, query);
    std::set<std::string> primPaths;
    const bool complete =
        visitQueriedRows(stage, dictionary, query, g_kPathAttribute,
                         [&](std::string path, const auto&, size_t) { primPaths.insert(std::move(path)); });
    check(stage, complete ? OVSTAGE_OK : OVSTAGE_ERROR_WRITE_FLOOR_VIOLATION, "read the stage prims");
    return primPaths;
}

std::set<std::string> readExistingPrimPaths(ovstage_instance_t* stage, const std::vector<std::string>& paths)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.runtime");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "runtime.readExistingPrimPaths");

    std::set<std::string> primPaths;
    if (paths.empty())
    {
        return primPaths;
    }
    path_dictionary_instance_t* dictionary = getDictionary(stage);
    const ListQuery listed(stage, dictionary, paths);
    const bool complete =
        visitQueriedRows(stage, dictionary, listed.query, g_kPathAttribute,
                         [&](std::string path, const auto&, size_t) { primPaths.insert(std::move(path)); });
    check(stage, complete ? OVSTAGE_OK : OVSTAGE_ERROR_WRITE_FLOOR_VIOLATION, "read the stage prims");
    return primPaths;
}

std::optional<std::set<std::string>> readPrimPathsWithSchemas(ovstage_instance_t* stage,
                                                              const std::vector<std::string>& paths,
                                                              const std::vector<std::string>& schemas)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.physics_engines.runtime");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "runtime.readPrimPathsWithSchemas");

    std::set<std::string> primPaths;
    if (paths.empty())
    {
        return primPaths;
    }
    path_dictionary_instance_t* dictionary = getDictionary(stage);
    const std::vector<ovx_token_t> required =
        internNames(dictionary, std::vector<std::string_view>(schemas.begin(), schemas.end()));
    const ListQuery listed(stage, dictionary, paths);
    const bool complete = visitQueriedRows(
        stage, dictionary, listed.query, g_kSchemasAttribute,
        [&](std::string path, const isaacsim::common::ovstage::ReadColumnView& column, size_t row)
        {
            std::vector<ovx_token_t> applied;
            isaacsim::common::ovstage::forEachAppliedSchema(
                column, row, [&](ovx_token_t token) { applied.push_back(token); });
            if (std::all_of(required.begin(), required.end(),
                            [&](ovx_token_t schema)
                            {
                                return std::any_of(applied.begin(), applied.end(),
                                                   [&](ovx_token_t token) { return token.raw_id == schema.raw_id; });
                            }))
            {
                primPaths.insert(std::move(path));
            }
        });
    if (!complete)
    {
        return std::nullopt;
    }
    return primPaths;
}

} // namespace details
} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
