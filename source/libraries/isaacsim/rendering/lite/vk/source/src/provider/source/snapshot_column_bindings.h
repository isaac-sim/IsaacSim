// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "attribute_snapshot.h"
#include <span>
#include <utility>

namespace ovr::source {
class NumericSnapshotRead;
// Destinations in an owned snapshot, not evidence that source values are current.
// Value replacement preserves PulledColumn addresses. The owner must invalidate
// BEFORE replacing the snapshot or inserting/erasing any prim or column.
class SnapshotColumnBindings {
public:
    void invalidate() noexcept { owner_ = nullptr; }

    // Returns true when membership was scanned; unchanged bindings do no work.
    bool bind(PulledScene& scene, std::string_view attribute) {
        if (owner_ == &scene && attribute_ == attribute) return false;
        invalidate();
        std::vector<std::string> paths;
        std::vector<const PulledColumn*> columns;
        for (auto& [path, values] : scene) {
            const auto found = values.find(attribute);
            if (found == values.end()) continue;
            paths.push_back(path);
            columns.push_back(&found->second);
        }
        // Publish only after all allocations succeed. Failed admission leaves
        // the old destinations inaccessible and the next bind rescans.
        std::string name(attribute);
        paths_ = std::move(paths);
        columns_ = std::move(columns);
        attribute_ = std::move(name);
        owner_ = &scene;
        return true;
    }
    bool bind(const NumericSnapshotRead& scene, std::string_view attribute);
    const std::vector<std::string>& paths() const {
        requireBound();
        return paths_;
    }
    std::span<const PulledColumn* const> columns() const {
        requireBound();
        return columns_;
    }

private:
    void requireBound() const {
        if (!owner_) throw std::logic_error("Invalid snapshot column bindings");
    }
    const void* owner_{};
    std::string attribute_;
    std::vector<std::string> paths_;
    std::vector<const PulledColumn*> columns_;
};
} // namespace ovr::source
