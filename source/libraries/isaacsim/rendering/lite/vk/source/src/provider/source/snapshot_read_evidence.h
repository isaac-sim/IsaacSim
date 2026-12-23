// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "scene_read_context.h"
#include <utility>
#include <variant>

namespace ovr::source {
// Owned evidence for raw snapshot reads, including absent optional attributes.
// Callers must record only raw column reads, not resolved transform overrides.
// Payload equality is authoritative here; neither pointer nor ordinal equality
// alone establishes that a snapshot value is unchanged. No live read is skipped
// unless the current context supplies a complete snapshot for the same stage.
class SnapshotReadEvidence {
public:
    explicit SnapshotReadEvidence(const SceneReadContext& source)
        : owner_(source.sourceStage()), usable_(source.hasCompleteSnapshot()) {}
    void record(const std::string& path, const std::string& name,
                SceneReadStatus status, const SceneAttribute& value) {
        if (!usable_) return;
        if (status == SceneReadStatus::Invalid) { usable_ = false; return; }
        cells_.push_back({path, name, status == SceneReadStatus::Missing, value});
    }
    void record(const std::string& path, const std::string& name,
                SceneReadStatus status, const SceneAttributeView& value) {
        if (!usable_) return;
        if (status == SceneReadStatus::Invalid) { usable_ = false; return; }
        // Copy once while the scoped view is valid. Evidence survives decoder,
        // source-context and snapshot destruction without retaining their spans.
        Cell cell{path, name, status == SceneReadStatus::Missing, SceneAttribute{}};
        auto& owned = std::get<SceneAttribute>(cell.value);
        if (!value.bytes.empty())
            owned.bytes.assign(value.bytes.begin(), value.bytes.end());
        owned.dtype = value.dtype;
        owned.semantic = value.semantic;
        owned.element_count = value.element_count;
        owned.is_array = value.is_array;
        cells_.push_back(std::move(cell));
    }
    // The decoder already retained this payload for data access. Keep the
    // same immutable owner instead of duplicating its raw bytes for evidence.
    // Missing columns need no payload; valid columns require a non-null owner.
    void recordShared(const std::string& path, const std::string& name,
                      SceneReadStatus status, std::shared_ptr<const SceneAttribute> value) {
        if (!usable_) return;
        if (status == SceneReadStatus::Invalid || (status == SceneReadStatus::Valid && !value)) {
            usable_ = false;
            return;
        }
        cells_.push_back({path, name, status == SceneReadStatus::Missing, std::move(value)});
    }
    void seal() { ready_ = usable_; }
    bool matches(const SceneReadContext& source) const { return matches(source,false); }
    // Raw numerical authority treats a different immutable allocation as a
    // change. Metadata still participates; private payloads always re-read.
    bool matchesIdentity(const SceneReadContext& source) const { return matches(source,true); }
private:
    bool matches(const SceneReadContext& source,bool identityOnly) const {
        if (!ready_ || !source.hasCompleteSnapshot() || source.sourceStage() != owner_)
            return false;
        for (const auto& cell : cells_) {
            const auto current = source.snapshotValue(cell.path, cell.name);
            // A future tombstone is invalid too, exactly as in snapshot reads.
            if (current && current->ordinal > source.readOrdinal()) return false;
            if (!current || current->deleted) {
                if (!cell.missing) return false;
                continue;
            }
            if (cell.missing) return false;
            const auto& previous = cell.attribute();
            if (current->dtype.code != previous.dtype.code ||
                current->dtype.bits != previous.dtype.bits ||
                current->dtype.lanes != previous.dtype.lanes ||
                current->semantic != previous.semantic ||
                current->is_array != previous.is_array) return false;
            if(identityOnly) {
                const auto owner=current->sharedBytes();
                if(!owner || owner!=previous.bytes.sharedOwner()) return false;
            } else if(!current->equalBytes(previous.bytes)) return false;
        }
        return true;
    }
private:
    struct Cell {
        std::string path, name;
        bool missing{};
        std::variant<SceneAttribute, std::shared_ptr<const SceneAttribute>> value;
        const SceneAttribute& attribute() const {
            if (const auto* owned = std::get_if<SceneAttribute>(&value)) return *owned;
            return *std::get<std::shared_ptr<const SceneAttribute>>(value);
        }
    };
    ovstage_instance_t* owner_{}; // identity only
    bool usable_{}, ready_{};
    std::vector<Cell> cells_;
};
} // namespace ovr::source
