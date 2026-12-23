// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "world_read.h"

namespace ovr::source {
// Single-attribute latest-value read into reusable owned columns. Identity,
// completeness and ordinal precedence are checked on every read; no group memory
// or dictionary-owned strings survive record(). Publication is the caller's job
// after both the public read and complete() succeed.
class SnapshotColumnRead final : public ReadRowSink {
public:
    enum class UnboundRows { Reject, Ignore };
    SnapshotColumnRead(const WorldReadLayout& layout, std::vector<PulledColumn>& values,
                       ovstage_ordinal_t ordinal,
                       UnboundRows unbound = UnboundRows::Reject)
        : layout_(layout), values_(values), ordinal_(ordinal), seen_(layout.size()), unbound_(unbound) {
        values_.resize(layout.size());
    }
    bool needs_path_names() const override { return false; }
    bool record(const ReadPathEntry& source, const ReadColumn& group,
                const uint8_t* value, size_t bytes, bool deleted) override {
        if (!source.source_id.raw_id || group.ordinal > ordinal_ || (bytes && !value))
            return false;
        const size_t row = layout_.row(source.source_id, source.source_index);
        // A broad public query may include rows outside the selected snapshot.
        // They never establish coverage or publish bytes. Transport/ordinal
        // errors remain failures even when the offending identity is unbound.
        if (row == layout_.size()) return unbound_ == UnboundRows::Ignore;
        auto& column = values_[row];
        // Match complete snapshot assembly: newest ordinal wins, and equal
        // ordinals retain arrival precedence. Scratch from a previous read is
        // never evidence of coverage or precedence for the current read.
        if (seen_[row] && column.ordinal > group.ordinal) return true;
        column.recorded = true;
        column.ordinal = group.ordinal;
        column.deleted = deleted;
        column.dtype = deleted || !group.data.tensors
            ? DLDataType{} : group.data.tensors[0].dtype;
        column.semantic = group.semantic;
        column.is_array = group.is_array;
        if (bytes) column.bytes.assign(value, value + bytes);
        else column.bytes.clear();
        seen_[row] = 1;
        return true;
    }
    bool complete() const {
        return std::all_of(seen_.begin(), seen_.end(), [](uint8_t v) { return v != 0; });
    }
private:
    const WorldReadLayout& layout_;
    std::vector<PulledColumn>& values_;
    ovstage_ordinal_t ordinal_;
    std::vector<uint8_t> seen_;
    UnboundRows unbound_;
};
} // namespace ovr::source
