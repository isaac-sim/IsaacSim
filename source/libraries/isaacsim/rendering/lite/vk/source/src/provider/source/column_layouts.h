// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <ovstage/ovstage.h>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ovr::source {
using ColumnLayout = std::tuple<uint8_t,uint8_t,uint16_t,ovstage_attribute_semantic_t,bool,size_t>;
enum class EditKind : uint8_t { Unsupported, Metadata, Matrix };
struct ColumnPolicy {
    ColumnLayout layout;
    EditKind kind;
    bool operator==(const ColumnPolicy&) const = default;
};
struct ColumnPolicyInput { std::string_view name; ColumnPolicy policy; };

// Read-only value shared by prims with identical admitted attribute layouts.
// Names are owned here; no source snapshot or temporary reader is retained.
class ColumnPolicies {
public:
    using Table = std::vector<std::pair<std::string, ColumnPolicy>>;
    ColumnPolicies() = default;
    const Table& entries() const { static const Table empty; return table_ ? *table_ : empty; }
    auto begin() const { return entries().begin(); }
    auto end() const { return entries().end(); }
    auto find(std::string_view name) const {
        const auto found = std::lower_bound(begin(), end(), name,
            [](const auto& entry, std::string_view value) { return entry.first < value; });
        return found != end() && found->first == name ? found : end();
    }
    size_t count(std::string_view name) const { return find(name) != end(); }
    const ColumnPolicy& at(std::string_view name) const {
        const auto found = find(name);
        if (found == end()) throw std::out_of_range("Unknown admitted column");
        return found->second;
    }
    size_t size() const { return entries().size(); }
    bool sharesStorage(const ColumnPolicies& other) const { return table_ == other.table_; }
private:
    template<class Hash> friend class BasicColumnPolicyPool;
    explicit ColumnPolicies(std::shared_ptr<const Table> table) : table_(std::move(table)) {}
    std::shared_ptr<const Table> table_;
};

struct ColumnPolicyHash {
    size_t operator()(std::span<const ColumnPolicyInput> input) const {
        size_t hash = input.size();
        const auto mix = [&](size_t value) {
            hash ^= value + size_t(0x9e3779b9u) + (hash << 6) + (hash >> 2);
        };
        for (const auto& entry : input) {
            mix(std::hash<std::string_view>{}(entry.name));
            std::apply([&](auto... value) { (mix(size_t(value)), ...); }, entry.policy.layout);
            mix(size_t(entry.policy.kind));
        }
        return hash;
    }
};

// Weak entries never keep obsolete layouts alive. Growth-triggered cleanup
// bounds stale lookup entries without scanning all layouts on every edit.
template<class Hash = ColumnPolicyHash>
class BasicColumnPolicyPool {
    std::unordered_multimap<size_t, std::weak_ptr<const ColumnPolicies::Table>> tables_;
    size_t cleanup_at_ = 64;
public:
    void clear() { tables_.clear(); cleanup_at_ = 64; }
    size_t cachedLayouts() const { return tables_.size(); }
    ColumnPolicies intern(std::span<const ColumnPolicyInput> input) {
        if (input.empty()) return {};
        for (size_t i = 1; i < input.size(); ++i)
            if (input[i-1].name >= input[i].name)
                throw std::invalid_argument("Column policies must have sorted unique names");
        if (tables_.size() >= cleanup_at_) {
            std::erase_if(tables_, [](const auto& entry) { return entry.second.expired(); });
            cleanup_at_ = std::max(size_t(64), tables_.size() * 2);
        }
        const auto hash = Hash{}(input);
        const auto range = tables_.equal_range(hash);
        for (auto it = range.first; it != range.second;) {
            auto table = it->second.lock();
            if (!table) { it = tables_.erase(it); continue; }
            if (table->size() == input.size() &&
                std::equal(table->begin(), table->end(), input.begin(), [](const auto& a, const auto& b) {
                    return a.first == b.name && a.second == b.policy;
                })) return ColumnPolicies(std::move(table));
            ++it;
        }
        auto table = std::make_shared<ColumnPolicies::Table>();
        table->reserve(input.size());
        for (const auto& entry : input) table->emplace_back(entry.name, entry.policy);
        tables_.emplace(hash, table);
        return ColumnPolicies(std::move(table));
    }
};
using ColumnPolicyPool = BasicColumnPolicyPool<>;
using SceneLayouts = std::map<std::string, ColumnPolicies>;
}
