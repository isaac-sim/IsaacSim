// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <unordered_map>
#include <utility>
#include <vector>

namespace ovgl::detail {

/* A read group may return the exact path-list handle used to create the query, in which case
 * its prim indices address the caller's original path order directly.  Cardinality is not an
 * identity check: a backend may return a different, equally-sized list in a different order.
 * Resolve and cache every distinct non-query handle so those indices address the right paths. */
template <typename ListHandle, typename Path, typename Resolver>
const std::vector<Path>* resolve_batch_group_paths(
    ListHandle group_list,
    ListHandle original_query_list,
    const std::vector<Path>& original_query_paths,
    std::unordered_map<ListHandle, std::vector<Path>>& resolved,
    Resolver&& resolver) {
    if (group_list == original_query_list) return &original_query_paths;

    auto it = resolved.find(group_list);
    if (it == resolved.end()) {
        it = resolved.emplace(
            group_list, std::forward<Resolver>(resolver)(group_list)).first;
    }
    return &it->second;
}

} // namespace ovgl::detail
