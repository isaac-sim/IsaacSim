// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
// Copy current public world matrices directly into renderer-owned records.
#pragma once
#include "attribute_reader.h"
#include "provider/scene/transform_transaction.h"
#include <cstring>

namespace ovr::source {
// Owned identities for one consumer-set revision. No group/list pointer is
// retained. A fresh reader still verifies identity and completeness each tick.
class WorldReadLayout {
public:
    WorldReadLayout() = default;
    explicit WorldReadLayout(std::vector<ovx_primpath_t> ids) : ids_(std::move(ids)) {
        rows_.reserve(ids_.size());
        for (size_t i = 0; i < ids_.size(); ++i)
            if (!ids_[i].raw_id || !rows_.emplace(ids_[i], i).second)
                throw std::invalid_argument("Invalid world source identity");
    }
    size_t size() const { return ids_.size(); }
    ovx_primpath_t id(size_t row) const { return ids_.at(row); }
    size_t row(ovx_primpath_t id, size_t hint) const {
        // Group order is not query order. Trust a row hint only after checking
        // its actual public path identity against the retained binding.
        if (hint < ids_.size() && ids_[hint] == id) return hint;
        const auto found = rows_.find(id);
        return found == rows_.end() ? ids_.size() : found->second;
    }
private:
    std::vector<ovx_primpath_t> ids_;
    std::unordered_map<ovx_primpath_t, size_t> rows_;
};

class WorldRead final : public ReadRowSink {
public:
    WorldRead(const WorldReadLayout& layout,
              std::vector<ovr::scene::TransformEdit>& edits)
        : layout_(layout), edits_(edits), seen_(layout.size()) {
        if (layout.size() != edits.size()) throw std::invalid_argument("World binding size mismatch");
    }
    bool needs_path_names() const override { return false; }
    bool record(const ReadPathEntry& source, const ReadColumn& group,
                const uint8_t* value, size_t bytes, bool deleted) override {
        if (deleted || group.is_array || group.semantic != OVSTAGE_SEMANTIC_MATRIX ||
            !value || bytes != sizeof(ovr::scene::Transform) ||
            !group.data.tensors || group.data.tensor_count != 1) return false;
        const auto dtype = group.data.tensors[0].dtype;
        if (dtype.code != kDLFloat || dtype.bits != 64 || dtype.lanes != 16) return false;
        const size_t row = layout_.row(source.source_id, source.source_index);
        if (row == layout_.size() || seen_[row]) return false;
        std::memcpy(edits_[row].value.data(), value, bytes);
        if (!ovr::scene::finiteMatrix(edits_[row].value)) return false;
        seen_[row] = 1;
        return true;
    }
    bool complete() const {
        return std::all_of(seen_.begin(), seen_.end(), [](uint8_t value) { return value != 0; });
    }
private:
    const WorldReadLayout& layout_;
    std::vector<ovr::scene::TransformEdit>& edits_;
    std::vector<uint8_t> seen_;
};
} // namespace ovr::source
