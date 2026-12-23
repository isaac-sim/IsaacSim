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

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/physics_engines/runtime/SchemaQuery.hpp>
#include <ovstage/ovstage_api/ovstage_api_types.h>
#include <ovx/string_types.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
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
namespace
{

void validate(void* stage, const std::vector<std::string>& schemas, std::string_view function)
{
    if (!stage)
    {
        throw std::invalid_argument(std::string(function) + ": the stage must not be null");
    }
    if (std::any_of(schemas.begin(), schemas.end(), [](const std::string& schema) { return schema.empty(); }))
    {
        throw std::invalid_argument(std::string(function) + ": a schema name must not be empty");
    }
}

/**
 * @brief Filter predicates that select the prims with every schema applied, after a leading path predicate.
 * @details The predicates point into @c values, so the struct must not be copied or moved once they are built.
 */
struct SchemaFilter
{
    SchemaFilter(const std::vector<std::string>& schemas, ovstage_predicate_t pathPredicate)
    {
        values.reserve(schemas.size());
        predicates.push_back(pathPredicate);
        // CONTAINS matches any of its values, so each required schema takes its own predicate.
        for (const std::string& schema : schemas)
        {
            values.push_back(details::toOvxString(schema));
            predicates.push_back(
                details::makePredicate(details::g_kSchemasAttribute, OVSTAGE_FILTER_OP_CONTAINS, &values.back(), 1));
        }
    }
    SchemaFilter(const SchemaFilter&) = delete;
    SchemaFilter& operator=(const SchemaFilter&) = delete;

    std::vector<ovx_string_t> values;
    std::vector<ovstage_predicate_t> predicates;
};

} // namespace

common::array::Array haveAppliedSchemas(void* stage,
                                        const std::vector<std::string>& paths,
                                        const std::vector<std::string>& schemas)
{
    validate(stage, schemas, "haveAppliedSchemas");
    auto* instance = static_cast<ovstage_instance_t*>(stage);

    // Canonical prim paths are read as a list, so the cost follows their number rather than the stage's. A filter
    // evaluates every prim of the stage.
    // A read of the latest values refuses a change above the write floor, which a filter evaluates, so such a stage is
    // counted with the filter too.
    if (!schemas.empty() && !paths.empty() && std::all_of(paths.begin(), paths.end(), details::isValidPrimPath))
    {
        if (const auto matched = details::readPrimPathsWithSchemas(instance, paths, schemas))
        {
            std::vector<bool> results;
            results.reserve(paths.size());
            for (const std::string& path : paths)
            {
                results.push_back(matched->count(path) != 0);
            }
            return common::array::Array(results, common::array::Dtype::Bool());
        }
    }

    std::vector<ovx_string_t> pathValues;
    pathValues.reserve(paths.size());
    for (const std::string& path : paths)
    {
        pathValues.push_back(details::toOvxString(path));
    }
    // The leading predicate selects the range of paths being counted; it is replaced for each range.
    SchemaFilter filter(schemas, ovstage_predicate_t{});

    // A count equals the size of a range only when every path in it is a distinct matching prim, and is zero only
    // when none matches, so such a range is labeled with one query; a mixed range is split in halves.
    std::vector<bool> results(paths.size(), false);
    std::vector<std::pair<size_t, size_t>> ranges;
    if (!paths.empty())
    {
        ranges.emplace_back(0, paths.size());
    }
    while (!ranges.empty())
    {
        const auto [begin, end] = ranges.back();
        ranges.pop_back();
        filter.predicates.front() = details::makePredicate(
            details::g_kPathAttribute, OVSTAGE_FILTER_OP_IN, pathValues.data() + begin, end - begin);
        const size_t count = details::countPrims(instance, filter.predicates);
        if (count == end - begin || count == 0)
        {
            std::fill(results.begin() + begin, results.begin() + end, count != 0);
            continue;
        }
        const size_t middle = begin + (end - begin) / 2;
        ranges.emplace_back(begin, middle);
        ranges.emplace_back(middle, end);
    }
    return common::array::Array(results, common::array::Dtype::Bool());
}

common::array::Array countAppliedSchemasInPrimRange(void* stage,
                                                    const std::vector<std::string>& paths,
                                                    const std::vector<std::string>& schemas)
{
    validate(stage, schemas, "countAppliedSchemasInPrimRange");
    std::vector<int64_t> counts;
    counts.reserve(paths.size());
    if (paths.empty())
    {
        return common::array::Array(counts, common::array::Dtype::Int64());
    }

    // One query reads every matching prim on the stage; each prim range is then a sorted range of those paths.
    const ovx_string_t rootPrefix = details::toOvxString(details::g_kPseudoRoot);
    const SchemaFilter filter(
        schemas, details::makePredicate(details::g_kPathAttribute, OVSTAGE_FILTER_OP_PREFIX, &rootPrefix, 1));
    const std::set<std::string> matchedSet =
        details::readPrimPaths(static_cast<ovstage_instance_t*>(stage), filter.predicates);
    const std::vector<std::string> matchedPaths(matchedSet.begin(), matchedSet.end());

    for (const std::string& path : paths)
    {
        if (path == details::g_kPseudoRoot)
        {
            counts.push_back(static_cast<int64_t>(matchedPaths.size()));
            continue;
        }
        // A path that is not absolute names no prim, and an empty one would otherwise select every prim below "/".
        if (path.empty() || path.front() != '/')
        {
            counts.push_back(0);
            continue;
        }
        // '0' is the character after '/', so the paths from "<path>/" up to, not including, "<path>0" are exactly the
        // paths that start with "<path>/": the descendants of the prim.
        const auto descendantsBegin = std::lower_bound(matchedPaths.begin(), matchedPaths.end(), path + '/');
        const auto descendantsEnd =
            std::lower_bound(descendantsBegin, matchedPaths.end(), path + static_cast<char>('/' + 1));
        const bool selfMatches = std::binary_search(matchedPaths.begin(), descendantsBegin, path);
        counts.push_back(static_cast<int64_t>(descendantsEnd - descendantsBegin) + (selfMatches ? 1 : 0));
    }
    return common::array::Array(counts, common::array::Dtype::Int64());
}

} // namespace runtime
} // namespace physics_engines
} // namespace isaacsim
