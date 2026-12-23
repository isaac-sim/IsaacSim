// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "geometry_input_key.h"
#include <cstring>
#include <string_view>
#include <unordered_map>
#include <utility>

namespace ovr::provider::collection {
// Exact bytes, not floating-point equality or a fingerprint alone. The ordered
// input ranges retain seams, invalid values, signed zero and subset membership.
struct GeometryContentEqual {
    bool operator()(const GeometryInputKey& a, const GeometryInputKey& b) const {
        const auto equal = [](auto x, auto y) {
            return x.size == y.size && (x.data == y.data || !x.size ||
                std::memcmp(x.data, y.data, x.size) == 0);
        };
        if (a.partitions.size() != b.partitions.size()) return false;
        for (size_t i = 0; i < a.attributes.size(); ++i)
            if (!equal(a.attributes[i], b.attributes[i])) return false;
        for (size_t i = 0; i < a.partitions.size(); ++i)
            if (!equal(a.partitions[i], b.partitions[i])) return false;
        return true;
    }
};

struct GeometryContentHash {
    size_t operator()(const GeometryInputKey& input) const {
        size_t hash = 0;
        const auto mix = [&](size_t value) {
            hash ^= value + size_t(0x9e3779b9) + (hash << 6) + (hash >> 2);
        };
        const auto range = [&](const auto& bytes) {
            mix(bytes.size);
            mix(bytes.size ? std::hash<std::string_view>{}({
                reinterpret_cast<const char*>(bytes.data), bytes.size}) : 0);
        };
        for (const auto& bytes : input.attributes) range(bytes);
        mix(input.partitions.size());
        for (const auto& bytes : input.partitions) range(bytes);
        return hash;
    }
};

// Collection-local: all keys borrow one immutable snapshot. Identity lookup
// avoids hashing bytes again for ordinary native placements. Distinct storage
// gets exact content lookup against completed results. Concurrent pending jobs
// can convert equivalent storage separately; publication still shares one result.
template<class Value, class ContentHash = GeometryContentHash>
class GeometryInputCache {
public:
    GeometryInputCache() = default;
    GeometryInputCache(const GeometryInputCache&) = delete;
    GeometryInputCache& operator=(const GeometryInputCache&) = delete;

    const Value* find(const GeometryInputKey& key) {
        if (const auto found = identities_.find(key); found != identities_.end()) {
            ++identityHits;
            return found->second;
        }
        const auto found = contents_.find(key);
        if (found == contents_.end()) { ++contentMisses; return nullptr; }
        ++contentHits;
        const auto* value = &found->second;
        identities_.emplace(key, value);
        return value;
    }

    void insert(GeometryInputKey key, Value value) {
        const auto [entry, inserted] = contents_.try_emplace(key, std::move(value));
        (void)inserted;
        identities_.emplace(std::move(key), &entry->second);
    }

    size_t size() const { return contents_.size(); }
    size_t identities() const { return identities_.size(); }
    size_t identityHits{}, contentHits{}, contentMisses{};

private:
    // unordered_map references remain stable across rehashes.
    std::unordered_map<GeometryInputKey, Value, ContentHash, GeometryContentEqual> contents_;
    std::unordered_map<GeometryInputKey, const Value*, GeometryInputHash> identities_;
};
} // namespace ovr::provider::collection
