// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include "provider/sorted_lookup.h"

namespace ovr::source {
// Borrowed, lexically ordered columns for metadata consumers. Named snapshots
// expose their existing rows; numeric snapshots reuse one small value-view array.
// Neither form copies payloads or constructs a second scene representation.
class SnapshotRecordColumns {
public:
    struct Reference { const std::string* name; ColumnValueView value; };
    struct Entry { const std::string& first; ColumnValueView second; };
    explicit SnapshotRecordColumns(const PulledColumns& columns) : named_(&columns) {}
    explicit SnapshotRecordColumns(const std::vector<Reference>& columns) : numeric_(&columns) {}
    size_t size() const { return named_ ? named_->size() : numeric_->size(); }
    struct Iterator {
        const SnapshotRecordColumns* owner;
        size_t index;
        Entry operator*() const {
            if (owner->named_) {
                const auto& entry = *(owner->named_->begin() + index);
                return {entry.first, ColumnValueView(entry.second)};
            }
            const auto& entry = owner->numeric_->at(index);
            return {*entry.name, entry.value};
        }
        Iterator& operator++() { ++index; return *this; }
        bool operator!=(const Iterator& other) const { return index != other.index; }
    };
    Iterator begin() const { return {this, 0}; }
    Iterator end() const { return {this, size()}; }
    std::optional<ColumnValueView> find(const char* name) const {
        if (named_) {
            const auto found = named_->find(name);
            return found == named_->end() ? std::nullopt : std::optional(ColumnValueView(found->second));
        }
        const auto found = std::lower_bound(numeric_->begin(), numeric_->end(), name,
            [](const Reference& entry, const char* value) { return *entry.name < value; });
        return found == numeric_->end() || *found->name != name ? std::nullopt : std::optional(found->value);
    }
private:
    const PulledColumns* named_{};
    const std::vector<Reference>* numeric_{};
};

// Reusable metadata view builder. Resolve attribute names once, then visit only
// selected prims for incremental admission; never copy scene payloads.
class SnapshotRecordReader {
public:
    explicit SnapshotRecordReader(const SceneReadContext& source, size_t requests = 0, bool sorted = true) : source_(source) {
        if (requests && source.namedSnapshot()) named_rows_.emplace(*source.namedSnapshot(), requests, sorted);
        if (const auto* numeric = source.numericSnapshot()) {
            names_.reserve(numeric->coveredAttributes().size());
            for (const auto token : numeric->coveredAttributes()) {
                std::string name;
                if (!dict_token_string(ovstage_get_path_dictionary(source.sourceStage()), token, &name) || name.empty())
                    throw std::runtime_error("Unresolvable snapshot attribute token");
                names_.emplace(token, std::move(name));
            }
        }
    }
    // A found view borrows this reader's value-view scratch until its next lookup.
    std::optional<SnapshotRecordColumns> find(const std::string& path) {
        if (source_.numericSnapshot()) {
            const auto columns = source_.numericRecord(path);
            if (!columns) return std::nullopt;
            return numericView(*columns);
        }
        const PulledColumns* columns = nullptr;
        if (named_rows_) {
            const auto found = named_rows_->find(path);
            if (found != source_.namedSnapshot()->end()) columns = &found->second;
        } else columns = source_.snapshotColumns(path);
        if (!columns) return std::nullopt;
        return SnapshotRecordColumns(*columns);
    }
    template<class Visit>
    bool visit(const std::string& path, Visit&& callback) {
        const auto columns = find(path);
        if (!columns) return false;
        callback(*columns);
        return true;
    }
    template<class Visit>
    bool visitAllWhile(Visit&& visit) {
        return source_.visitSnapshotPrimsWhile([&](const std::string& path, ovx_primpath_t id, const PulledColumns* columns) {
            if (columns) return visit(path, SnapshotRecordColumns(*columns));
            return visit(path, numericView(id));
        });
    }
    SnapshotRecordColumns numericView(ovx_primpath_t id) {
        const auto row = source_.numericSnapshot()->recordView(id);
        if (!row) throw std::logic_error("Missing enumerated source record");
        return numericView(*row);
    }
    SnapshotRecordColumns numericView(NumericSnapshotRead::RecordView columns) {
        // Repeated instance/prim layouts need only fresh values. Keep the
        // token-to-sorted-slot binding, not another copy of their metadata.
        // Compare every token: equal counts alone cannot establish a layout.
        bool reuse = layout_valid_ && layout_.size() == columns.size();
        if (reuse) {
            size_t index = 0;
            for (const auto& [attribute, value] : columns) {
                const auto& binding = layout_[index++];
                if (binding.first != attribute) { reuse = false; break; }
                ordered_[binding.second].value = value;
            }
            if (reuse) return SnapshotRecordColumns(ordered_);
        }
        layout_valid_ = false;
        layout_.clear();
        ordered_.clear();
        ordered_.reserve(columns.size());
        layout_.reserve(columns.size());
        for (const auto& [attribute, value] : columns) {
            ordered_.push_back({&names_.at(attribute), value});
            layout_.emplace_back(attribute, 0);
        }
        std::sort(ordered_.begin(), ordered_.end(), [](const auto& a, const auto& b) { return *a.name < *b.name; });
        for (auto& [attribute, slot] : layout_) {
            const auto& name = names_.at(attribute);
            slot = std::lower_bound(ordered_.begin(), ordered_.end(), name,
                [](const auto& entry, const auto& name) { return *entry.name < name; }) - ordered_.begin();
        }
        layout_valid_ = true;
        return SnapshotRecordColumns(ordered_);
    }
private:
    const SceneReadContext& source_;
    std::optional<ovr::SortedLookup<PulledScene>> named_rows_;
    std::unordered_map<ovx_token_t, std::string> names_;
    std::vector<SnapshotRecordColumns::Reference> ordered_;
    std::vector<std::pair<ovx_token_t, size_t>> layout_;
    bool layout_valid_{};
};

// All callback views are borrowed until the next visit. Metadata must intern
// its own names; payload owners remain in the snapshot.
template<class Visit>
void visitSnapshotRecords(const SceneReadContext& source, Visit&& visit) {
    SnapshotRecordReader reader(source);
    source.visitSnapshotPrims([&](const std::string& path, ovx_primpath_t id, const PulledColumns* columns) {
        if (columns) visit(path, SnapshotRecordColumns(*columns));
        else visit(path, reader.numericView(id));
    });
}
} // namespace ovr::source
