// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Dictionary-lifetime tokens, never cached attribute types or values.
#pragma once
#include <ovstage/ovstage.h>
#include <ovx/path_dictionary/path_dictionary.h>
#include <algorithm>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace ovr::source {
class ReadAttributeBinding {
public:
    bool bind(path_dictionary_instance_t* dictionary,
              const std::set<std::string>& names, bool include_reserved) {
        if (valid_ && dictionary_ == dictionary && names_ == names &&
            include_reserved_ == include_reserved)
            return true;
        // A failed replacement must never expose the preceding request.
        clear();
        if (!dictionary || !dictionary->vtable ||
            !dictionary->vtable->create_tokens_from_strings) return false;
        std::vector<ovx_string_t> strings;
        strings.reserve(names.size() + 2);
        for (const auto& name : names)
            strings.push_back({name.data(), name.size()});
        if (include_reserved) {
            for (const char* name : {"usd-prim-type", "usd-schemas"}) {
                if (!names.count(name)) {
                    const std::string_view view(name);
                    strings.push_back({view.data(), view.size()});
                }
            }
        }
        std::vector<ovx_token_t> tokens(strings.size(), OVX_INVALID_TOKEN);
        if (!strings.empty() &&
            path_dictionary_create_tokens_from_strings(dictionary, strings.data(),
                strings.size(), tokens.data()).status != OVX_API_SUCCESS)
            return false;
        if (std::find(tokens.begin(), tokens.end(), OVX_INVALID_TOKEN) != tokens.end())
            return false;
        // Preserve request order, including dictionaries that alias names.
        tokens_.reserve(tokens.size());
        for (const auto token : tokens)
            if (std::find(tokens_.begin(), tokens_.end(), token) == tokens_.end())
                tokens_.push_back(token);
        names_ = names;
        dictionary_ = dictionary;
        include_reserved_ = include_reserved;
        valid_ = true;
        return true;
    }
    const std::vector<ovx_token_t>& tokens() const { return tokens_; }
    void clear() {
        valid_ = false;
        dictionary_ = nullptr;
        names_.clear();
        tokens_.clear();
    }
private:
    path_dictionary_instance_t* dictionary_ = nullptr;
    std::set<std::string> names_;
    std::vector<ovx_token_t> tokens_;
    bool include_reserved_ = false;
    bool valid_ = false;
};
} // namespace ovr::source
