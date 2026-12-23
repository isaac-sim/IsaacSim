// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Complete validation of freshly decoded public usd-parent values.
#pragma once
#include "attribute_reader.h"
#include <cstring>

namespace ovr::source {
class ParentReadValidation final : public ReadRowSink {
public:
    ParentReadValidation(const std::unordered_map<ovx_primpath_t, size_t>& source_rows,
                         const std::vector<ovx_primpath_t>& parent_ids,
                         const std::vector<ovx_primpath_t>& source_ids)
        : source_rows_(source_rows), parent_ids_(parent_ids), source_ids_(source_ids), seen_(parent_ids.size()) {}
    bool needs_path_names() const override { return false; }
    bool record(const ReadPathEntry& source, const ReadColumn& group,
                const uint8_t* value, size_t bytes, bool deleted) override {
        if (deleted || group.is_array || bytes != sizeof(ovx_primpath_t) || !value ||
            !group.data.tensors || group.data.tensor_count != 1) return false;
        const auto dtype = group.data.tensors[0].dtype;
        if (dtype.code != kDLUInt || dtype.bits != 64 || dtype.lanes != 1) return false;
        size_t row = source.source_index;
        // An index is only a hint: groups may reorder or compact their lists.
        // Verify the actual public path ID before using a direct array lookup.
        if (row >= source_ids_.size() || source_ids_[row] != source.source_id) {
            const auto found = source_rows_.find(source.source_id);
            if (found == source_rows_.end()) return false;
            row = found->second;
        }
        if (row >= seen_.size() || seen_[row]) return false;
        ovx_primpath_t parent{};
        std::memcpy(&parent, value, sizeof(parent));
        if (!parent.raw_id || parent != parent_ids_[row]) return false;
        seen_[row] = 1;
        return true;
    }
    bool complete() const {
        // Every nonroot must have exactly one current value. Roots contribute
        // no row; an omitted child must never masquerade as a parentless root.
        for (size_t i = 0; i < seen_.size(); ++i)
            if (bool(seen_[i]) != bool(parent_ids_[i].raw_id)) return false;
        return true;
    }
private:
    const std::unordered_map<ovx_primpath_t, size_t>& source_rows_;
    const std::vector<ovx_primpath_t>& parent_ids_;
    const std::vector<ovx_primpath_t>& source_ids_;
    std::vector<uint8_t> seen_;
};
} // namespace ovr::source
