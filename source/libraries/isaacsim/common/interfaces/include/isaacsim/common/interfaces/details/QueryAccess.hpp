// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <algorithm>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace details
{

/** @brief Cache entry bound to a concrete world-state context, never a process-global token domain. */
struct QueryCacheEntry
{
    /** @brief World-state context that installed the payload. */
    std::weak_ptr<const void> owner;
    /** @brief Implementation-owned cached state. */
    std::shared_ptr<void> payload;
};

/**
 * @brief Implementation-only access to query descriptions and transparent implementation state.
 * @details A cache hit is only an optimization: the implementation must still check
 * its time, publication/layout generation and query-membership validity. A native
 * path-list handle must not freeze predicate membership. Reusing a Query in another
 * context cannot reuse the former context's state. Concurrent cache replacement
 * may evict an optimization but does not change a query or invalidate a returned
 * shared cache payload. Implementations synchronize their own mutable payloads and ensure
 * native-resource cleanup remains safe after the owner expires. Cache payloads must
 * not own the originating Query, which would create a reference cycle.
 */
class QueryAccess
{
public:
    /** @brief Inspect the complete conjunction without exposing it on the caller-facing API. */
    static const std::vector<QueryPredicate>& predicates(const Query& query) noexcept
    {
        return query.m_state->predicates;
    }

    /** @brief Check that every entry is a nonempty, distinct path or attribute name. */
    static bool hasDistinctNames(const std::vector<std::string>& entries)
    {
        std::unordered_set<std::string_view> seen;
        return std::all_of(entries.begin(), entries.end(),
                           [&](const auto& entry) { return !entry.empty() && seen.insert(entry).second; });
    }

    /**
     * @brief Map a repeated path selection to a distinct list for batch reads.
     * @param[in] paths Original prim paths in request order.
     * @param[out] distinct Distinct paths in first occurrence order when a gather is necessary.
     * @return Indices reconstructing the requested rows, or an empty vector if the paths are already distinct.
     */
    static std::vector<int64_t> uniquePathRows(const std::vector<std::string>& paths, std::vector<std::string>& distinct)
    {
        distinct.clear();
        if (hasDistinctNames(paths))
        {
            return {};
        }
        std::vector<int64_t> rows;
        std::unordered_map<std::string_view, int64_t> byPath;
        rows.reserve(paths.size());
        for (const auto& path : paths)
        {
            const auto [entry, inserted] = byPath.emplace(path, static_cast<int64_t>(distinct.size()));
            if (inserted)
            {
                distinct.push_back(path);
            }
            rows.push_back(entry->second);
        }
        return rows;
    }

    /** @brief Recognize a path list from syntax, not constructor provenance. */
    static const std::vector<std::string>* pathList(const Query& query) noexcept
    {
        const auto& state = *query.m_state;
        if (!state.invalidReason.empty() || state.predicates.size() != 1)
        {
            return nullptr;
        }
        const auto& predicate = state.predicates.front();
        if (predicate.attribute != "usd-path" || predicate.operation != QueryOperation::eIn || predicate.negated)
        {
            return nullptr;
        }
        return std::get_if<std::vector<std::string>>(&predicate.operand);
    }

    /** @brief Reject malformed descriptions; supported operators/path syntax remain world-state checks. */
    static Result<void> validateStructure(const Query& query)
    {
        if (!query.m_state->invalidReason.empty())
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument, query.m_state->invalidReason, {} });
        }
        for (const auto& predicate : query.m_state->predicates)
        {
            if (predicate.attribute.empty())
            {
                return Unexpected(Status{ StatusCode::eInvalidArgument, "Query attribute must not be empty", {} });
            }
        }
        return {};
    }

    /** @brief Require a path-list selection for operations that do not support predicates. */
    static Result<std::vector<std::string>> requirePathList(const Query& query)
    {
        auto valid = validateStructure(query);
        if (!valid)
        {
            return Unexpected(valid.getError());
        }
        if (const auto* paths = pathList(query))
        {
            return *paths;
        }
        return Unexpected(Status{ StatusCode::eNotSupported, "This operation requires an explicit path list", {} });
    }

    /**
     * @brief Require the selection that IData::readBatch() takes: a nonempty list of distinct paths, and nonempty,
     * distinct attribute names.
     * @param[in] query Prims to read.
     * @param[in] attributes Attribute names.
     * @return The paths; a failure of requirePathList(), or StatusCode::eInvalidArgument for another selection.
     */
    static Result<std::vector<std::string>> requireBatchSelection(const Query& query,
                                                                  const std::vector<std::string>& attributes)
    {
        auto paths = requirePathList(query);
        if (paths && (paths.getValue().empty() || attributes.empty() || !hasDistinctNames(paths.getValue()) ||
                      !hasDistinctNames(attributes)))
        {
            return Unexpected(
                Status{ StatusCode::eInvalidArgument, "Batch reads require nonempty, distinct paths and names", {} });
        }
        return paths;
    }

    /** @brief Obtain cached state only for its still-live, matching world-state identity. */
    static std::shared_ptr<void> cache(const Query& query, const std::shared_ptr<const void>& owner) noexcept
    {
        const auto entry = std::atomic_load(&query.m_state->cache);
        if (!owner || !entry || entry->owner.lock() != owner)
        {
            return {};
        }
        return entry->payload;
    }

    /** @brief Install implementation-owned state; mutation invalidates it and copies share it. */
    static void cache(const Query& query, const std::shared_ptr<const void>& owner, std::shared_ptr<void> payload)
    {
        std::shared_ptr<QueryCacheEntry> entry;
        if (owner && payload)
        {
            entry = std::make_shared<QueryCacheEntry>(QueryCacheEntry{ owner, std::move(payload) });
        }
        std::atomic_store(&query.m_state->cache, std::move(entry));
    }
};

/**
 * @brief Report whether an attribute is structural (`usd-path`, `usd-prim-type`, `usd-children`, ...).
 * @details Structural attributes describe the stage itself; they are read-only and no stored attribute has their
 * prefix.
 * @param[in] attribute Attribute name.
 * @return True for a name that starts with `usd-`.
 */
inline bool isStructuralAttribute(std::string_view attribute) noexcept
{
    return attribute.substr(0, 4) == "usd-";
}

/**
 * @brief Report whether a path names exactly one prim by its text, so a provider can look it up rather than match it.
 * @details A literal path is absolute, has no empty element and no trailing `/`, and none of the characters
 * `.^$|()[]{}*+?\:` or a space. A provider that resolves a selection by pattern, such as a physics view, can match any
 * other path to several prims.
 * @param[in] path Prim path.
 * @return True for a literal prim path; false for the root `/`.
 */
inline bool isLiteralPath(std::string_view path) noexcept
{
    return !path.empty() && path.front() == '/' && path.back() != '/' && path.find("//") == std::string_view::npos &&
           path.find_first_of(R"(.^$|()[]{}*+?\: )") == std::string_view::npos;
}

} // namespace details
} // namespace interfaces
} // namespace common
} // namespace isaacsim
