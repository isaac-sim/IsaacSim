// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovx/path_dictionary/path_dictionary.h>
#include <string>
#include <vector>

namespace ovr::source {
// Scratch for one synchronous public read. The dictionary outlives this object;
// returned paths own their strings and never borrow these reusable buffers.
class PathNameReader {
public:
    explicit PathNameReader(path_dictionary_instance_t* dictionary) : dictionary_(dictionary) {}
    std::string resolve(ovx_primpath_t handle) {
        if (!dictionary_ || !dictionary_->vtable || handle == OVX_INVALID_PRIMPATH) return {};
        auto* api = dictionary_->vtable;
        if (!api->get_tokens_from_paths || !api->get_strings_from_tokens) return {};
        const auto succeeded = [&](ovx_api_result_t result) {
            if (result.error.ptr && api->release_error)
                api->release_error(dictionary_->context, result.error);
            return result.status == OVX_API_SUCCESS;
        };
        if (tokens_.empty()) tokens_.resize(16);
        ovx_token_t* components = nullptr;
        size_t count = 0;
        for (;;) {
            size_t processed = 0;
            if (!succeeded(api->get_tokens_from_paths(dictionary_->context, &handle, 1,
                    tokens_.data(), tokens_.size(), &components, &count,
                    &processed))) return {};
            if (processed == 1) break;
            if (processed || tokens_.size() > tokens_.max_size() / 2) return {};
            tokens_.resize(tokens_.size() * 2);
        }
        if (!count) return "/";
        if (!components || count > tokens_.size()) return {};
        strings_.resize(count);
        if (!succeeded(api->get_strings_from_tokens(dictionary_->context, components, count,
                strings_.data()))) return {};
        std::string path;
        size_t length = 0;
        for (const auto& component : strings_) {
            if (!component.ptr || !component.length || length >= path.max_size() ||
                component.length > path.max_size() - length - 1) return {};
            length += component.length + 1;
        }
        path.reserve(length);
        for (const auto& component : strings_) {
            path += '/';
            path.append(component.ptr, component.length);
        }
        return path;
    }
private:
    path_dictionary_instance_t* dictionary_;
    std::vector<ovx_token_t> tokens_;
    std::vector<ovx_string_t> strings_;
};
} // namespace ovr::source
