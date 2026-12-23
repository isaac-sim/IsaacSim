// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "direct_scene.h"
#include "provider/source/snapshot_column_read.h"
#include <algorithm>
#include <numeric>
#include <type_traits>

// Derived worlds are current values, not a complete ordinal change stream.
// A mirror refresh must observe descendants whose world changed only through
// an ancestor; retaining their old world prevents the composition proof from
// seeding the mirror's hierarchy outputs correctly on this runtime revision.
template<class Snapshot>
static bool refresh_world_values(be_ctx* be, ovstage_ordinal_t ordinal, Snapshot& scene,
        PulledScene& delta, std::map<std::string, std::vector<std::string>>& changes,
        bool& changed, const PulledScene* latest_worlds, const PullQuery* complete_query,
        const std::vector<std::string>* transform_roots) {
    ovr::detail::WallProfile profile("world-refresh", ordinal);
    changed = false;
    if constexpr (std::is_same_v<Snapshot, ovr::source::NumericSnapshotRead>) {
        if (!scene.complete() || !scene.matches(be->ext, ordinal)) {
            set_be_err("Numeric current-world snapshot identity unavailable");
            return false;
        }
    }
    auto& binding = be->world_snapshot;
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    if (!dictionary) { set_be_err("Current world dictionary unavailable"); return false; }
    if (binding.owner != be->ext || binding.dictionary != dictionary) {
        binding = {};
        binding.owner = be->ext;
        binding.dictionary = dictionary;
    }
    // Snapshot ingestion invalidates retained destinations before any prim or
    // column membership edit. Unchanged/value-only frames can therefore keep
    // their addresses without rescanning every prim. A fallback scene is local
    // to this step: never retain destinations into that temporary map.
    ovr::source::SnapshotColumnBindings temporary_destinations;
    auto* selected_binding = &binding.destinations;
    if constexpr (std::is_same_v<Snapshot, PulledScene>) {
        // Named snapshots are temporary reference/test inputs; production
        // retention owns numeric columns.
        binding.destinations.invalidate();
        selected_binding = &temporary_destinations;
    }
    auto& selected = *selected_binding;
    const bool rebound = selected.bind(scene, kWorldMatrixAttribute);
    if (rebound) {
        try {
            if (!binding.path_identity || binding.paths != selected.paths()) {
                // Prepare the copy before changing either side of the path/ID
                // layout pair. A partial vector assignment could otherwise
                // leave a failed read's paths paired with old row identities.
                auto next_paths = selected.paths();
                auto next_identity = makeSourceQueryIdentity();
                binding.layout = {};
                binding.order.clear();
                binding.paths.swap(next_paths);
                binding.path_identity = std::move(next_identity);
            }
        } catch (...) {
            // A rejected path-copy cannot establish query-layout provenance.
            selected.invalidate();
            throw;
        }
    }
    const auto destinations = selected.columns();
    const auto& paths = binding.paths;
    if (paths.empty()) return true;
    // The proxy supplement already read current worlds from this external
    // stage at this step's sealed ordinal. Reuse its owned rows when complete.
    // Explicit-path reads remain the fallback if the broad query omitted a
    // required virtual row, or if this step did not need proxy supplementation.
    const bool covered = latest_worlds && std::all_of(paths.begin(), paths.end(), [&](const auto& path) {
        const auto prim = latest_worlds->find(path);
        return prim != latest_worlds->end() && prim->second.count(kWorldMatrixAttribute);
    });
    profile.mark("membership");
    // Diagnostic: OVR_VERIFY_SUBTREE_WORLDS=1 computes the subtree selection,
    // still performs the complete read, and reports changed rows outside it.
    const char* verify_setting = std::getenv("OVR_VERIFY_SUBTREE_WORLDS");
    const bool verify_subtree = verify_setting && std::strcmp(verify_setting, "1") == 0;
    std::vector<size_t> verified_rows;
    // Publish one current world into the retained snapshot and change sets.
    const auto adopt = [&](size_t row, const PulledColumn& current) {
        const auto& retained = *destinations[row];
        if (pulled_columns_equal(retained, current)) return;
        if (verify_subtree && transform_roots &&
            !std::binary_search(verified_rows.begin(), verified_rows.end(), row))
            std::fprintf(stderr, "OVRSUBTREEMISS ordinal=%llu path=%s\n",
                static_cast<unsigned long long>(ordinal), paths[row].c_str());
        changed = true;
        if constexpr (std::is_same_v<Snapshot, PulledScene>) {
            // This binding was made from the mutable named owner above.
            // Numeric owners publish only through their checked API below.
            *const_cast<PulledColumn*>(destinations[row]) = current;
        }
        const auto& path = paths[row];
        delta[path][kWorldMatrixAttribute] = current;
        auto& attributes = changes[path];
        if (std::find(attributes.begin(), attributes.end(), kWorldMatrixAttribute) == attributes.end())
            attributes.push_back(kWorldMatrixAttribute);
    };
    // A bounded transform window can change derived worlds only at or below
    // its roots. Read just those rows; every other retained world is current.
    if (transform_roots && !covered) {
        auto& order = binding.order;
        if (order.size() != paths.size()) {
            order.resize(paths.size());
            std::iota(order.begin(), order.end(), size_t{0});
            std::sort(order.begin(), order.end(),
                [&](size_t a, size_t b) { return paths[a] < paths[b]; });
        }
        const size_t bound = paths.size() / 4;
        std::vector<size_t> rows;
        for (const auto& root : *transform_roots) {
            auto it = std::lower_bound(order.begin(), order.end(), root,
                [&](size_t row, const std::string& key) { return paths[row] < key; });
            for (; it != order.end() && rows.size() <= bound &&
                   paths[*it].compare(0, root.size(), root) == 0; ++it)
                if (ovr::provider::stage::path_is_ancestor_or_self(root, paths[*it]))
                    rows.push_back(*it);
        }
        if (rows.size() <= bound && verify_subtree) {
            std::sort(rows.begin(), rows.end());
            rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
            verified_rows = rows;
            for (const auto& root : *transform_roots)
                std::fprintf(stderr, "OVRSUBTREEROOT ordinal=%llu root=%s\n",
                    static_cast<unsigned long long>(ordinal), root.c_str());
        } else if (rows.size() <= bound) {
            std::sort(rows.begin(), rows.end());
            rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
            if (profile.enabled()) std::fprintf(stderr,
                "OVRWORLDSUBTREE ordinal=%llu roots=%zu rows=%zu of=%zu\n",
                static_cast<unsigned long long>(ordinal), transform_roots->size(),
                rows.size(), paths.size());
            if (rows.empty()) return true;
            std::vector<std::string> subset;
            subset.reserve(rows.size());
            for (const size_t row : rows) subset.push_back(paths[row]);
            auto& cache = be->world_subtree_paths;
            if (!prepare_source_path_query(be->ext, subset, cache)) return false;
            std::vector<ovx_primpath_t> ids(subset.size());
            size_t count = 0;
            if (dictionary->vtable->get_paths_from_path_list(dictionary->context, cache.path_list,
                    0, ids.size(), ids.data(), &count).status != OVX_API_SUCCESS || count != ids.size()) {
                set_be_err("Current subtree world identities unavailable"); return false;
            }
            const WorldReadLayout layout(std::move(ids));
            std::vector<PulledColumn> values(subset.size());
            SnapshotColumnRead read(layout, values, ordinal, SnapshotColumnRead::UnboundRows::Reject);
            PullQuery query{cache.owner, cache.query, subset.size()};
            std::set<std::string> attributes{kWorldMatrixAttribute};
            PulledScene unused;
            if (!pull_scene(cache.owner, ordinal, &unused, nullptr, &attributes, true,
                            &query, &read, false)) return false;
            if (!read.complete()) {
                set_be_err("Current world missing during subtree refresh"); return false;
            }
            profile.mark("subtree-read");
            for (size_t i = 0; i < rows.size(); ++i) adopt(rows[i], values[i]);
            if constexpr (std::is_same_v<Snapshot, ovr::source::NumericSnapshotRead>) {
                for (size_t i = 0; i < rows.size(); ++i) {
                    const auto& retained = *destinations[rows[i]];
                    if (pulled_columns_equal(retained, values[i])) {
                        values[i].ordinal = retained.ordinal;
                        values[i].recorded = retained.recorded;
                    }
                }
                if (!scene.refreshWorlds(be->ext, ordinal, layout, values, binding.numeric_scratch)) {
                    set_be_err("Numeric current-world publication refused");
                    return false;
                }
            }
            profile.mark("compare");
            return true;
        }
    }
    if (!covered || std::is_same_v<Snapshot, ovr::source::NumericSnapshotRead>) {
        auto& cache = be->native_world_paths;
        if (!prepare_source_path_query(be->ext, paths, cache, binding.path_identity)) return false;
        if (binding.layout.size() != paths.size()) {
            std::vector<ovx_primpath_t> ids(paths.size());
            size_t count = 0;
            if (dictionary->vtable->get_paths_from_path_list(dictionary->context, cache.path_list,
                    0, ids.size(), ids.data(), &count).status != OVX_API_SUCCESS || count != ids.size()) {
                set_be_err("Current world identities unavailable"); return false;
            }
            binding.layout = WorldReadLayout(std::move(ids));
        }
        if (!covered) {
            profile.mark("query");
            PullQuery query{cache.owner, cache.query, paths.size()};
            std::set<std::string> attributes{kWorldMatrixAttribute};
            const auto read_values = [&](PullQuery& selected_query,
                    SnapshotColumnRead::UnboundRows unbound = SnapshotColumnRead::UnboundRows::Reject) {
                SnapshotColumnRead read(binding.layout, binding.values, ordinal, unbound);
                PulledScene unused;
                if (!pull_scene(cache.owner, ordinal, &unused, nullptr, &attributes, true,
                                &selected_query, &read, false)) return false;
                if (!read.complete()) {
                    set_be_err("Current world missing during mirror refresh"); return false;
                }
                return true;
            };
            // A match-all selection avoids the runtime's explicit-path order-map
            // construction. The caller proves its current membership; row IDs and
            // complete coverage are still checked. Borrow just the handle so this
            // one-attribute read cannot disturb the range reader's token binding.
            bool read_complete = false;
            bool broad_attempted = false;
            if (complete_query && complete_query->owner == cache.owner &&
                complete_query->query != OVSTAGE_INVALID_QUERY_HANDLE) {
                broad_attempted = true;
                PullQuery broad{complete_query->owner, complete_query->query, complete_query->prim_count};
                read_complete = read_values(broad, SnapshotColumnRead::UnboundRows::Ignore);
            }
            const bool broad_complete = read_complete;
            // Some runtimes omit virtual rows from a broad selection. A fresh
            // explicit retry replaces scratch coverage; no partial read publishes.
            if (!read_complete) read_complete = read_values(query);
            if (!read_complete) return false;
            if (profile.enabled() || std::getenv("OVR_PROFILE_WORLD_READS")) std::fprintf(stderr,
                "OVRWORLDSNAPSHOT ordinal=%llu rows=%zu broad_attempted=%u broad_complete=%u\n",
                static_cast<unsigned long long>(ordinal), paths.size(),
                unsigned(broad_attempted), unsigned(broad_complete));
        }
    }
    profile.mark("read");
    for (size_t i = 0; i < paths.size(); ++i)
        adopt(i, covered ? latest_worlds->at(paths[i]).at(kWorldMatrixAttribute) : binding.values[i]);
    if constexpr (std::is_same_v<Snapshot, ovr::source::NumericSnapshotRead>) {
        if (covered) {
            binding.values.resize(paths.size());
            for (size_t i = 0; i < paths.size(); ++i)
                binding.values[i] = latest_worlds->at(paths[i]).at(kWorldMatrixAttribute);
        }
        // Preserve the named refresh's authority semantics: unchanged world
        // bytes do not adopt a later ordinal merely because they were polled.
        for (size_t i = 0; i < paths.size(); ++i) {
            if (pulled_columns_equal(*destinations[i], binding.values[i])) {
                binding.values[i].ordinal = destinations[i]->ordinal;
                binding.values[i].recorded = destinations[i]->recorded;
            }
        }
        if (!scene.refreshWorlds(be->ext, ordinal, binding.layout, binding.values, binding.numeric_scratch)) {
            set_be_err("Numeric current-world publication refused");
            return false;
        }
    }
    profile.mark("compare");
    return true;
}

extern "C" bool refresh_native_world_values(be_ctx* be, ovstage_ordinal_t ordinal, PulledScene& scene,
        PulledScene& delta, std::map<std::string, std::vector<std::string>>& changes,
        bool& changed, const PulledScene* latest_worlds, const PullQuery* complete_query) {
    return refresh_world_values(be, ordinal, scene, delta, changes, changed, latest_worlds, complete_query, nullptr);
}

extern "C" bool refresh_numeric_world_values(be_ctx* be, ovstage_ordinal_t ordinal, ovr::source::NumericSnapshotRead& scene,
        PulledScene& delta, std::map<std::string, std::vector<std::string>>& changes,
        bool& changed, const PulledScene* latest_worlds, const PullQuery* complete_query,
        const std::vector<std::string>* transform_roots) {
    return refresh_world_values(be, ordinal, scene, delta, changes, changed, latest_worlds,
                                complete_query, transform_roots);
}
