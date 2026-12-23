// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string>
#include <unordered_map>
#include <vector>

namespace ovr::provider::collection {
// Collection-local inheritance only. The caller applies its per-prim subset
// fallback afterwards; that fallback must never become an inherited opinion.
// ReadLocal must observe one immutable source, with normal prototype mapping.
class MaterialBindingMemo {
public:
    template<class ReadLocal>
    std::string resolve(const std::string& prim, ReadLocal read) {
        if (prim.empty()) return {};
        auto material = read(prim);
        if (absolute(material)) return material;
        std::string path = prim;
        pending_.clear();
        material.clear();
        while (parent(path)) {
            const auto found = ancestors_.find(path);
            if (found != ancestors_.end()) {
                material = found->second;
                break;
            }
            pending_.push_back(path);
            material = read(path);
            if (absolute(material)) break;
            material.clear();
        }
        for (auto& ancestor : pending_)
            ancestors_.emplace(std::move(ancestor), material);
        return material;
    }

private:
    static bool absolute(const std::string& value) {
        return !value.empty() && value.front() == '/';
    }
    static bool parent(std::string& path) {
        const auto slash = path.rfind('/');
        if (slash == std::string::npos || slash == 0) return false;
        path.resize(slash);
        return true;
    }
    std::unordered_map<std::string, std::string> ancestors_;
    std::vector<std::string> pending_;
};
} // namespace ovr::provider::collection
