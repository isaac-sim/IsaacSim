// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "read_column.h"
#include <ovstage/ovstage_api/ovstage_api.h>
#include <ovx/path_dictionary/path_dictionary.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ovr::source {

struct QueryPaths {
    std::vector<std::string> paths;
    bool resolve_ok = true;
};

// The public dictionary exposes path IDs as token sequences. Keep the token
// buffer alive until the string views have been copied into owned strings.
inline std::vector<std::string> resolve_paths(path_dictionary_instance_t* dictionary,
                                               const ovx_primpath_t* handles, size_t count) {
    if (!dictionary || !dictionary->vtable || (!handles && count)) return {};
    if (count == 0) return {};
    auto* api = dictionary->vtable;
    auto* context = dictionary->context;
    std::vector<ovx_token_t> tokens(count * 8 + 8);
    std::vector<ovx_token_t*> components(count);
    std::vector<size_t> sizes(count);
    for (;;) {
        size_t processed = 0;
        const auto status = api->get_tokens_from_paths(context, handles, count,
            tokens.data(), tokens.size(), components.data(), sizes.data(), &processed);
        if (status.status != OVX_API_SUCCESS) return {};
        if (processed == count) break;
        if (tokens.size() > std::numeric_limits<size_t>::max() / 2) return {};
        tokens.resize(tokens.size() * 2);
    }
    std::vector<std::string> paths;
    paths.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        if (!sizes[i]) {
            paths.emplace_back("/");
            continue;
        }
        if (!components[i]) return {};
        std::vector<ovx_string_t> strings(sizes[i]);
        if (api->get_strings_from_tokens(context, components[i], sizes[i],
                strings.data()).status != OVX_API_SUCCESS) return {};
        std::string path;
        for (const auto& component : strings) {
            if (!component.ptr || !component.length) return {};
            path += '/';
            path.append(component.ptr, component.length);
        }
        paths.push_back(std::move(path));
    }
    return paths;
}

inline std::string resolve_path(path_dictionary_instance_t* dictionary, ovx_primpath_t handle) {
    if (handle == OVX_INVALID_PRIMPATH) return {};
    auto paths = resolve_paths(dictionary, &handle, 1);
    return paths.empty() ? std::string{} : std::move(paths.front());
}

inline std::vector<std::string> resolve_path_list(path_dictionary_instance_t* dictionary,
                                                  ovx_primpath_list_t list) {
    if (!dictionary || !dictionary->vtable || list == OVX_INVALID_PRIMPATH_LIST) return {};
    auto* api = dictionary->vtable;
    auto* context = dictionary->context;
    size_t count = 0;
    if (api->get_num_paths_from_path_list(context, list, &count).status != OVX_API_SUCCESS || !count)
        return {};
    std::vector<ovx_primpath_t> handles(count);
    for (size_t offset = 0; offset < count;) {
        size_t received = 0;
        if (api->get_paths_from_path_list(context, list, offset, count - offset,
                handles.data() + offset, &received).status != OVX_API_SUCCESS || !received)
            return {};
        offset += received;
    }
    return resolve_paths(dictionary, handles.data(), handles.size());
}

inline bool path_read_unavailable(ovstage_api_status_t status) {
    return status == OVSTAGE_ERROR_NOT_FOUND || status == OVSTAGE_ERROR_PRIM_NOT_FOUND ||
           status == OVSTAGE_ERROR_NOT_SUPPORTED;
}

// A query handle is not a path-list handle. Enumerate the lists owned by its
// read groups, deduplicating across attributes and groups.
inline QueryPaths resolve_query_paths(ovstage_instance_t* stage, ovstage_query_handle_t query,
                                      const ovx_token_t* attributes, size_t attribute_count,
                                      ovstage_ordinal_t ordinal) {
    QueryPaths result;
    if (!stage || query == OVSTAGE_INVALID_QUERY_HANDLE || !attributes || !attribute_count)
        return result;
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) { result.resolve_ok = false; return result; }
    std::unordered_set<std::string> seen;
    const ovstage_ordinal_range_t range{0, ordinal, false};
    for (size_t i = 0; i < attribute_count; ++i) {
        if (attributes[i] == OVX_INVALID_TOKEN) continue;
        ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
        const auto request = ovstage_read_attributes(stage, query, attributes + i, 1, range, &read);
        if (request.status != OVSTAGE_OK || read == OVSTAGE_INVALID_READ_HANDLE) {
            (void)complete_operation(stage, request);
            if (!path_read_unavailable(request.status)) result.resolve_ok = false;
            continue;
        }
        // An unavailable attribute is skipped; its read operation is still
        // completed, but its failure cannot fail the resolve.
        bool unavailable = false;
        for (;;) {
            ovstage_read_group_t group{};
            const auto status = fetch_read_group(stage, read, OVSTAGE_TIMEOUT_INFINITE, &group);
            if (status == OVSTAGE_ERROR_END_OF_ITERATION) break;
            if (path_read_unavailable(status)) { unavailable = true; break; }
            if (status != OVSTAGE_OK) { result.resolve_ok = false; break; }
            if (group.column_count != 1) result.resolve_ok = false;
            else if (!group.columns[0].is_delete && group.prims.count && group.prims.list != OVX_INVALID_PRIMPATH_LIST) {
                auto paths = resolve_path_list(dictionary, group.prims.list);
                if (paths.empty()) result.resolve_ok = false;
                for (auto& path : paths)
                    if (seen.insert(path).second) result.paths.push_back(std::move(path));
            }
            if (release_read_group(stage, &group) != OVSTAGE_OK) result.resolve_ok = false;
        }
        if (complete_operation(stage, request) != OVSTAGE_OK && !unavailable) result.resolve_ok = false;
        if (release_read(stage, read) != OVSTAGE_OK) result.resolve_ok = false;
    }
    return result;
}

// Some OVStage implementations expose query membership through usd-path. This
// cheaper route is accepted only when the caller verifies full query coverage.
inline QueryPaths resolve_metadata_paths(ovstage_instance_t* stage,
                                         ovstage_query_handle_t query, ovstage_ordinal_t ordinal) {
    QueryPaths result;
    if (!stage || query == OVSTAGE_INVALID_QUERY_HANDLE) {
        result.resolve_ok = false;
        return result;
    }
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) { result.resolve_ok = false; return result; }
    const ovx_string_t name{"usd-path", 8};
    ovx_token_t token = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dictionary, &name, 1, &token).status != OVX_API_SUCCESS ||
        token == OVX_INVALID_TOKEN) {
        result.resolve_ok = false;
        return result;
    }
    const ovstage_ordinal_range_t range{0, ordinal, false};
    ovstage_read_handle_t read = OVSTAGE_INVALID_READ_HANDLE;
    const auto request = ovstage_read_attributes(stage, query, &token, 1, range, &read);
    if (request.status != OVSTAGE_OK || read == OVSTAGE_INVALID_READ_HANDLE) {
        (void)complete_operation(stage, request);
        result.resolve_ok = path_read_unavailable(request.status);
        return result;
    }
    std::unordered_set<std::string> seen;
    // Unavailable metadata leaves the caller's fallback; the read operation is
    // still completed, but its failure cannot veto that fallback.
    bool unavailable = false;
    for (;;) {
        ovstage_read_group_t native_group{};
        const auto status = fetch_read_group(stage, read, OVSTAGE_TIMEOUT_INFINITE, &native_group);
        if (status == OVSTAGE_ERROR_END_OF_ITERATION) break;
        if (path_read_unavailable(status)) { result.paths.clear(); unavailable = true; break; }
        if (status != OVSTAGE_OK) { result.resolve_ok = false; break; }
        const ReadColumn group = read_column(native_group, 0);
        bool fallback = false;
        if (native_group.column_count != 1 || group.attribute != token || group.is_delete ||
            (group.prims.count && group.prims.list == OVX_INVALID_PRIMPATH_LIST)) {
            result.resolve_ok = false;
        } else if (group.data.mask) {
            fallback = true;
        } else if (group.prims.count) {
            auto paths = resolve_path_list(dictionary, group.prims.list);
            for (size_t row = 0; row < group.prims.count; ++row) {
                const uint64_t index = group.prims.index_map ? group.prims.index_map[row]
                    : uint64_t(group.prims.offset) + row;
                if (index >= paths.size() || paths[index].empty()) {
                    result.resolve_ok = false;
                    break;
                }
                if (!seen.insert(paths[index]).second) { fallback = true; break; }
                result.paths.push_back(paths[index]);
            }
        }
        if (release_read_group(stage, &native_group) != OVSTAGE_OK) result.resolve_ok = false;
        if (fallback) { result.paths.clear(); break; }
        if (!result.resolve_ok) break;
    }
    if (complete_operation(stage, request) != OVSTAGE_OK && !unavailable) result.resolve_ok = false;
    if (release_read(stage, read) != OVSTAGE_OK) result.resolve_ok = false;
    return result;
}

}  // namespace ovr::source
