// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "byte_payload.h"
#include <ovstage/ovstage.h>
#include <algorithm>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace ovr::source {
using PulledBytes = BytePayload;

struct PulledColumn {
    PulledBytes bytes;
    DLDataType dtype{};
    ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE;
    bool is_array = false;
    ovstage_ordinal_t ordinal = 0;
    bool deleted = false;
    bool recorded = false;
};

// Canonical resolved transform layout used by selective operator acquisition.
inline bool canonicalTransformColumn(const PulledColumn& column) {
    return !column.deleted && !column.is_array && column.dtype.code == kDLFloat &&
        column.dtype.bits == 64 && column.dtype.lanes == 16 &&
        column.semantic == OVSTAGE_SEMANTIC_MATRIX && column.bytes.size() == 16 * sizeof(double);
}

// Value identity excludes provenance. Identical transform values with newer
// ordinals can change authority and must be considered separately by callers.
inline bool equalColumnValue(const PulledColumn& a, const PulledColumn& b) {
    return a.deleted == b.deleted && a.is_array == b.is_array &&
           a.semantic == b.semantic && a.dtype.code == b.dtype.code &&
           a.dtype.bits == b.dtype.bits && a.dtype.lanes == b.dtype.lanes &&
           a.bytes == b.bytes;
}

// Small sorted tables keep each prim's attribute records together. Names are
// immutable keys; insertion/erasure invalidates column pointers and iterators.
// Consumers may bind columns only after ingestion, while membership is stable.
// The owning prim nodes remain stable in PulledScene during ingestion.
class PulledColumns {
    friend class SnapshotBuilder;
    using Storage = std::vector<std::pair<std::string, PulledColumn>>;
    Storage columns_;
    static bool before(const Storage::value_type& column, std::string_view name) {
        return column.first < name;
    }
public:
    using iterator = Storage::iterator;
    using const_iterator = Storage::const_iterator;
    iterator begin() { return columns_.begin(); }
    iterator end() { return columns_.end(); }
    const_iterator begin() const { return columns_.begin(); }
    const_iterator end() const { return columns_.end(); }
    size_t size() const { return columns_.size(); }
    bool empty() const { return columns_.empty(); }
    void clear() { columns_.clear(); }
    iterator find(std::string_view name) {
        auto it = std::lower_bound(begin(), end(), name, before);
        return it != end() && it->first == name ? it : end();
    }
    const_iterator find(std::string_view name) const {
        auto it = std::lower_bound(begin(), end(), name, before);
        return it != end() && it->first == name ? it : end();
    }
    size_t count(std::string_view name) const { return find(name) != end(); }
    PulledColumn& operator[](const std::string& name) {
        auto it = std::lower_bound(begin(), end(), name, before);
        if (it == end() || it->first != name)
            it = columns_.emplace(it, name, PulledColumn{});
        return it->second;
    }
    PulledColumn& at(std::string_view name) {
        auto it = find(name);
        if (it == end()) throw std::out_of_range("Missing snapshot attribute");
        return it->second;
    }
    const PulledColumn& at(std::string_view name) const {
        auto it = find(name);
        if (it == end()) throw std::out_of_range("Missing snapshot attribute");
        return it->second;
    }
    iterator erase(iterator it) { return columns_.erase(it); }
    size_t erase(std::string_view name) {
        auto it = find(name);
        if (it == end()) return 0;
        erase(it);
        return 1;
    }
    void merge(PulledColumns& other) {
        if (&other == this || other.empty()) return;
        if (empty()) { columns_.swap(other.columns_); return; }
        // Both tables are sorted. Repeated insertion and erasure shifts the
        // remaining records for every transferred column; merge once instead.
        // Duplicate keys retain the destination value and stay in the source,
        // matching std::map::merge. No payload bytes are copied.
        Storage merged;
        merged.reserve(size() + other.size());
        size_t dst = 0, src = 0, retained = 0;
        while (dst < size() && src < other.size()) {
            if (columns_[dst].first < other.columns_[src].first) {
                merged.push_back(std::move(columns_[dst++]));
            } else if (other.columns_[src].first < columns_[dst].first) {
                merged.push_back(std::move(other.columns_[src++]));
            } else {
                merged.push_back(std::move(columns_[dst++]));
                if (retained != src)
                    other.columns_[retained] = std::move(other.columns_[src]);
                ++retained;
                ++src;
            }
        }
        while (dst < size()) merged.push_back(std::move(columns_[dst++]));
        while (src < other.size()) merged.push_back(std::move(other.columns_[src++]));
        columns_.swap(merged);
        other.columns_.resize(retained);
    }
};

// Snapshot payloads own their bytes; no native group memory escapes a read.
using PulledScene = std::map<std::string, PulledColumns>;
} // namespace ovr::source
