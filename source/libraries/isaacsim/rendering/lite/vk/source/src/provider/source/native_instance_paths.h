// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ovr::source {
struct NativePrototype {
    std::string path;
    std::vector<std::string> instances;
};

// Owned public census interpretation. Indices refer to vector positions, not
// borrowed strings, so copying/moving a census preserves every lookup lifetime.
class NativeInstancePaths {
    struct Placement { size_t prototype, instance; };
    std::vector<NativePrototype> prototypes_;
    struct PathHash {
        using is_transparent = void;
        size_t operator()(std::string_view path) const { return std::hash<std::string_view>{}(path); }
    };
    template<class Value>
    using PathIndex = std::unordered_map<std::string, Value, PathHash, std::equal_to<>>;
    PathIndex<size_t> prototype_index_;
    std::vector<Placement> placement_index_;
    PathIndex<std::pair<size_t, size_t>> placement_ranges_;
    // Shortest and longest indexed root: prefixes outside these lengths cannot
    // match, so ancestor walks hash only candidate prefixes (factory's change
    // classification hashed every ancestor of ~6,000 paths a frame).
    size_t placement_min_{}, placement_max_{}, prototype_min_{}, prototype_max_{};

    static bool contains(std::string_view root, std::string_view path) {
        return path == root || (path.size() > root.size() &&
            path.compare(0, root.size(), root) == 0 &&
            (path[root.size()] == '/' || path[root.size()] == '.'));
    }
    const std::string& placement_path(const Placement& entry) const {
        return prototypes_[entry.prototype].instances[entry.instance];
    }
    static std::string_view parent(std::string_view path) {
        const auto separator = path.find_last_of("/.");
        return separator == std::string_view::npos ? std::string_view{} : path.substr(0, separator);
    }
    template<class Accept>
    const Placement* placement(std::string_view path, bool include_self, Accept accept) const {
        if (placement_index_.empty()) return nullptr;
        for (auto prefix = include_self ? path : parent(path); prefix.size() >= placement_min_ && !prefix.empty();
             prefix = parent(prefix)) {
            if (prefix.size() > placement_max_) continue;
            const auto found = placement_ranges_.find(prefix);
            if (found == placement_ranges_.end()) continue;
            // Ranges preserve census tie order. A remap can reject one
            // prototype and accept another at the same placement root.
            for (size_t i = found->second.first; i < found->second.second; ++i)
                if (accept(placement_index_[i])) return &placement_index_[i];
        }
        return nullptr;
    }
    const NativePrototype* prototype(std::string_view path) const {
        if (prototype_index_.empty()) return nullptr;
        for (auto prefix = path; prefix.size() >= prototype_min_ && !prefix.empty(); prefix = parent(prefix)) {
            if (prefix.size() > prototype_max_) continue;
            const auto it = prototype_index_.find(prefix);
            if (it != prototype_index_.end()) return &prototypes_[it->second];
        }
        return nullptr;
    }
protected:
    void clear() {
        prototypes_.clear(); prototype_index_.clear(); placement_index_.clear(); placement_ranges_.clear();
        placement_min_ = placement_max_ = prototype_min_ = prototype_max_ = 0;
    }
    void replace(std::vector<NativePrototype> values) {
        // Publish only a complete index. Allocation failure cannot leave
        // indices referring to a partially replaced census.
        NativeInstancePaths next;
        next.prototypes_ = std::move(values);
        next.prototype_index_.reserve(next.prototypes_.size());
        for (size_t i = 0; i < next.prototypes_.size(); ++i)
            next.prototype_index_.try_emplace(next.prototypes_[i].path, i);
        next.placement_index_.reserve(next.instance_count());
        for (size_t p = 0; p < next.prototypes_.size(); ++p)
            for (size_t i = 0; i < next.prototypes_[p].instances.size(); ++i)
                next.placement_index_.push_back({p, i});
        std::stable_sort(next.placement_index_.begin(), next.placement_index_.end(),
            [&](const Placement& a, const Placement& b) { return next.placement_path(a) < next.placement_path(b); });
        next.placement_ranges_.reserve(next.placement_index_.size());
        for (size_t begin = 0; begin < next.placement_index_.size();) {
            size_t end = begin + 1;
            const auto& root = next.placement_path(next.placement_index_[begin]);
            while (end < next.placement_index_.size() &&
                   next.placement_path(next.placement_index_[end]) == root) ++end;
            next.placement_ranges_.emplace(root, std::pair{begin, end});
            begin = end;
        }
        const auto bounds = [](const auto& index, size_t& low, size_t& high) {
            low = index.empty() ? 0 : SIZE_MAX; high = 0;
            for (const auto& entry : index) {
                low = std::min(low, entry.first.size());
                high = std::max(high, entry.first.size());
            }
        };
        bounds(next.placement_ranges_, next.placement_min_, next.placement_max_);
        bounds(next.prototype_index_, next.prototype_min_, next.prototype_max_);
        prototypes_.swap(next.prototypes_);
        prototype_index_.swap(next.prototype_index_);
        placement_index_.swap(next.placement_index_);
        placement_ranges_.swap(next.placement_ranges_);
        placement_min_ = next.placement_min_; placement_max_ = next.placement_max_;
        prototype_min_ = next.prototype_min_; prototype_max_ = next.prototype_max_;
    }

public:
    NativeInstancePaths() = default;
    explicit NativeInstancePaths(std::vector<NativePrototype> values) { replace(std::move(values)); }
    // Exact private consumer identity; prototype-only roots are retained too.
    bool membership_signature(std::vector<std::pair<std::string,std::string>>* out) const {
        if (!out) return false;
        out->clear();
        for (const auto& prototype : prototypes_) {
            out->emplace_back(prototype.path, std::string());
            for (const auto& instance : prototype.instances) out->emplace_back(prototype.path, instance);
        }
        std::sort(out->begin(), out->end());
        return std::adjacent_find(out->begin(), out->end()) == out->end();
    }

    // Exact, order-independent identity for two already-owned public censuses.
    // Stable ordered censuses require no comparison-key allocation.
    bool same_census(const NativeInstancePaths& other) const {
        if (this == &other) return true;
        // Stable provider order is common; avoid copying keys in that case.
        bool ordered_equal = prototypes_.size() == other.prototypes_.size();
        for (size_t i = 0; ordered_equal && i < prototypes_.size(); ++i)
            ordered_equal = prototypes_[i].path == other.prototypes_[i].path &&
                prototypes_[i].instances == other.prototypes_[i].instances;
        if (ordered_equal) return true;
        auto key = [](const std::vector<NativePrototype>& prototypes) {
            std::vector<std::pair<std::string, std::vector<std::string>>> out;
            out.reserve(prototypes.size());
            for (const auto& prototype : prototypes) {
                auto instances = prototype.instances;
                std::sort(instances.begin(), instances.end());
                out.emplace_back(prototype.path, std::move(instances));
            }
            std::sort(out.begin(), out.end());
            return out;
        };
        return key(prototypes_) == key(other.prototypes_);
    }

    // A new prim must be unrelated to both physical prototype namespaces and
    // logical placements. This also excludes currently unmaterialized proxy
    // descendants, empty prototypes, and nested instance roots.
    // At, inside or above a physical prototype: edits there move proxies of
    // every placement of that prototype, not only those below `path`.
    bool touches_prototype(const std::string& path) const {
        if (prototype(path)) return true;
        for (const auto& prototype : prototypes_)
            if (contains(path, prototype.path)) return true;
        return false;
    }
    bool intersects_namespace(const std::string& path) const {
        // At or inside a physical prototype or a logical placement.
        if (prototype(path) || placement(path, true, [](const Placement&) { return true; }))
            return true;
        for (const auto& prototype : prototypes_)
            if (contains(path, prototype.path)) return true;
        // Placements are sorted by path, so those below `path` share its
        // prefix and form one contiguous range.
        auto it = std::lower_bound(placement_index_.begin(), placement_index_.end(), path,
            [&](const Placement& entry, const std::string& key) { return placement_path(entry) < key; });
        for (; it != placement_index_.end(); ++it) {
            const auto& candidate = placement_path(*it);
            if (candidate.compare(0, path.size(), path) != 0) break;
            if (contains(path, candidate)) return true;
        }
        return false;
    }

    bool has_instances() const {
        return std::any_of(prototypes_.begin(), prototypes_.end(),
            [](const NativePrototype& prototype) { return !prototype.instances.empty(); });
    }

    size_t prototype_count() const { return prototypes_.size(); }
    size_t instance_count() const {
        size_t total = 0;
        for (const auto& prototype : prototypes_) total += prototype.instances.size();
        return total;
    }
    bool is_proxy(const std::string& path) const {
        const auto* entry = placement(path, false, [](const Placement&) { return true; });
        return entry && prototypes_[entry->prototype].path != placement_path(*entry);
    }
    std::string backing_path(const std::string& path) const {
        const auto* entry = placement(path, false, [](const Placement&) { return true; });
        return entry ? prototypes_[entry->prototype].path + path.substr(placement_path(*entry).size()) : path;
    }
    std::string remap_target(const std::string& prim, const std::string& target) const {
        // String-valued attributes share this decoder with relationship paths.
        // Missing values, ordinary tokens and external paths cannot refer to a
        // prototype. Reject them before searching the much larger placement
        // namespace for every ancestor of the consumer prim. Keep the original
        // search for real prototype targets: nested/duplicate placements may
        // select an ancestor prototype rather than the most specific one.
        if (!prototype(target)) return target;
        const auto* entry = placement(prim, true, [&](const Placement& value) {
            return contains(prototypes_[value.prototype].path, target);
        });
        return entry ? placement_path(*entry) + target.substr(prototypes_[entry->prototype].path.size()) : target;
    }
    std::vector<std::string> expand(const std::vector<std::string>& paths) const {
        std::vector<std::string> out;
        for (const auto& path : paths) {
            const auto* owner = prototype(path);
            if (!owner) out.push_back(path);
            else for (const auto& instance : owner->instances)
                out.push_back(instance + path.substr(owner->path.size()));
        }
        std::sort(out.begin(), out.end());
        out.erase(std::unique(out.begin(), out.end()), out.end());
        return out;
    }
    static bool is_world_matrix(const std::string& attribute) {
        return attribute == "omni:fabric:worldMatrix" || attribute == "worldMatrix";
    }
};
} // namespace ovr::source
