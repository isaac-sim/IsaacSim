// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstring>
#include <string_view>
#include <unordered_set>

namespace ovgl::detail {

inline bool subtree_path_covers(const char* ancestor, const char* path) {
    if (!ancestor || !path || !ancestor[0]) return false;
    // The pseudo-root covers absolute paths, including repeated separators.
    if (ancestor[0] == '/' && ancestor[1] == '\0') return path[0] == '/';
    const size_t length = std::strlen(ancestor);
    if (std::strncmp(ancestor, path, length) != 0) return false;
    return path[length] == '\0' || path[length] == '/';
}

// Borrows the root array and its strings for one refresh call. The caller must
// keep both unchanged and alive; no index is retained between refreshes.
class SubtreePathSet {
    const char* const* roots_;
    size_t count_;
    std::unordered_set<std::string_view> index_;

public:
    static constexpr size_t kLinearLimit = 8;

    SubtreePathSet(const char* const* roots, size_t count) : roots_(roots), count_(count) {
        if (count_ <= kLinearLimit) return;
        index_.reserve(count_);
        for (size_t i = 0; i < count_; ++i)
            if (roots_[i] && roots_[i][0]) index_.emplace(roots_[i]);
    }

    bool contains(const char* path, size_t* checks = nullptr) const {
        if (!path || !path[0]) return false;
        // Diagnostics count actual linear predicates or hash probes, not the
        // old hypothetical mesh-by-root comparison count or index construction.
        if (count_ <= kLinearLimit) {
            for (size_t i = 0; i < count_; ++i) {
                if (!roots_[i] || !roots_[i][0]) continue;
                if (checks) ++*checks;
                if (subtree_path_covers(roots_[i], path)) return true;
            }
            return false;
        }
        auto probe = [&](std::string_view value) {
            if (checks) ++*checks;
            return index_.find(value) != index_.end();
        };
        if (path[0] == '/' && probe("/")) return true;
        std::string_view ancestor(path);
        for (;;) {
            if (probe(ancestor)) return true;
            const size_t slash = ancestor.rfind('/');
            if (slash == std::string_view::npos || slash == 0) return false;
            // Do not normalize: a trailing or repeated slash is significant
            // to the existing literal-prefix-and-boundary predicate.
            ancestor = ancestor.substr(0, slash);
        }
    }
};

} // namespace ovgl::detail
