// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <ovx/path_dictionary/path_dictionary.h>
#include <string>
#include <utility>
#include <vector>

namespace ovr {

// Resolve a batch of live prim handles without retaining dictionary views.
// The caller owns the dictionary and the group's path-list reference throughout.
inline std::vector<std::string> resolvePrimPaths(
    path_dictionary_instance_t* dictionary, const std::vector<ovx_primpath_t>& handles) {
    if (handles.empty() || !dictionary || !dictionary->vtable) return {};
    auto* api = dictionary->vtable;
    auto* context = dictionary->context;
    std::vector<ovx_token_t> storage;
    if (handles.size() > (storage.max_size() - 8) / 8) return {};
    storage.resize(handles.size() * 8 + 8);
    std::vector<ovx_token_t*> parts(handles.size());
    std::vector<size_t> counts(handles.size());
    for (;;) {
        size_t processed = 0;
        if (api->get_tokens_from_paths(context, handles.data(), handles.size(),
                storage.data(), storage.size(), parts.data(), counts.data(), &processed).status
                != OVX_API_SUCCESS || processed > handles.size()) return {};
        if (processed == handles.size()) break;
        if (storage.size() > storage.max_size() / 2) return {};
        storage.resize(storage.size() * 2);
    }
    // Per-path spans need not be contiguous or ordered in the supplied storage.
    std::vector<ovx_token_t> tokens;
    for (size_t i = 0; i < handles.size(); ++i) {
        if (!counts[i]) continue; // The absolute root has no components.
        if (!parts[i] || counts[i] > tokens.max_size() - tokens.size()) return {};
        tokens.insert(tokens.end(), parts[i], parts[i] + counts[i]);
    }
    std::vector<ovx_string_t> components(tokens.size());
    if (!tokens.empty() && api->get_strings_from_tokens(context, tokens.data(),
            tokens.size(), components.data()).status != OVX_API_SUCCESS) return {};
    std::vector<std::string> paths;
    paths.reserve(handles.size());
    size_t offset = 0;
    for (size_t count : counts) {
        std::string path;
        if (!count) path = "/";
        for (size_t j = 0; j < count; ++j) {
            const auto& component = components[offset++];
            if (!component.ptr || !component.length) return {};
            path.push_back('/');
            path.append(component.ptr, component.length);
        }
        paths.push_back(std::move(path));
    }
    return paths;
}

} // namespace ovr
