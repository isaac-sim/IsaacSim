// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "native_instance_paths.h"
#include <unordered_map>
#include <unordered_set>

namespace ovr::source {

// Input placements are authored graph edges: a placement inside another
// prototype must be expanded at that prototype's external placements. This
// utility owns no SDK handles and does not establish how edges are acquired.
// Publish only complete results; malformed or cyclic graphs leave output intact.
inline bool resolve_native_instance_graph(const std::vector<NativePrototype>& graph,
                                          std::vector<NativePrototype>& output) {
    struct Dependent { size_t child; std::string suffix; };
    std::unordered_map<std::string, size_t> indices;
    for (size_t i = 0; i < graph.size(); ++i) {
        const auto& path = graph[i].path;
        if (path.size() < 2 || path.front() != '/' || path.back() == '/' ||
            !indices.emplace(path, i).second) return false;
    }
    std::vector<NativePrototype> resolved;
    resolved.reserve(graph.size());
    for (const auto& node : graph) resolved.push_back({node.path, {}});
    std::vector<std::vector<Dependent>> dependents(graph.size());
    std::vector<size_t> pending(graph.size(), 0);
    for (size_t child = 0; child < graph.size(); ++child) {
        for (const auto& path : graph[child].instances) {
            if (path.size() < 2 || path.front() != '/' || path.back() == '/') return false;
            size_t owner = graph.size();
            // A root itself is not a placement inside that root.
            if (!indices.count(path)) {
                for (auto end = path.rfind('/'); end != std::string::npos && end != 0;
                     end = path.rfind('/', end - 1)) {
                    const auto found = indices.find(path.substr(0, end));
                    if (found != indices.end()) { owner = found->second; break; }
                }
            }
            if (owner == graph.size()) resolved[child].instances.push_back(path);
            else {
                dependents[owner].push_back({child, path.substr(graph[owner].path.size())});
                ++pending[child];
            }
        }
    }
    std::vector<size_t> ready;
    for (size_t i = 0; i < pending.size(); ++i) if (!pending[i]) ready.push_back(i);
    for (size_t head = 0; head < ready.size(); ++head) {
        const auto parent = ready[head];
        auto& placements = resolved[parent].instances;
        std::sort(placements.begin(), placements.end());
        placements.erase(std::unique(placements.begin(), placements.end()), placements.end());
        for (const auto& edge : dependents[parent]) {
            auto& destination = resolved[edge.child].instances;
            for (const auto& path : placements) destination.push_back(path + edge.suffix);
            if (--pending[edge.child] == 0) ready.push_back(edge.child);
        }
    }
    if (ready.size() != graph.size()) return false;
    // Reduce only after expansion: pruning an intermediate prototype would
    // silently omit descendant paths needed by another prototype.
    for (auto& node : resolved) {
        std::unordered_set<std::string> retained;
        std::vector<std::string> minimal;
        for (auto& path : node.instances) {
            bool covered = false;
            for (auto end = path.rfind('/'); end != std::string::npos && end != 0;
                 end = path.rfind('/', end - 1)) {
                if (retained.count(path.substr(0, end))) { covered = true; break; }
            }
            if (!covered) { retained.insert(path); minimal.push_back(std::move(path)); }
        }
        node.instances = std::move(minimal);
    }
    output = std::move(resolved);
    return true;
}
} // namespace ovr::source
