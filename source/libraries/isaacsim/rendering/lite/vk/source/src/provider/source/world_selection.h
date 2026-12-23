// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "provider/scene/transform_state.h"

namespace ovr::source {
// Immutable-generation topology selects which consumer worlds to read. It
// never computes a world matrix or retains a borrowed native value. Every
// descendant is conservative, including reset/absolute-world boundaries.
class WorldSelection {
public:
  using NodeId = ovr::scene::TransformState::NodeId;
  WorldSelection() = default;
  WorldSelection(const ovr::scene::TransformState &state,
                 std::span<const NodeId> consumers)
      : generation_(state.generation()), rowsByNode_(state.size(), noRow),
        visited_(state.size()) {
    for (size_t row = 0; row < consumers.size(); ++row) {
      const auto node = consumers[row];
      if (node >= state.size() || rowsByNode_[node] != noRow)
        throw std::invalid_argument("Invalid world consumer node");
      rowsByNode_[node] = row;
    }
    work_.reserve(state.size());
    rows_.reserve(consumers.size());
  }

  std::span<const size_t> select(const ovr::scene::TransformState &state,
                                 std::span<const NodeId> roots) {
    if (!generation_ || state.generation() != generation_ ||
        state.size() != rowsByNode_.size())
      throw std::invalid_argument("Stale world dependency generation");
    for (const auto root : roots)
      if (root >= state.size())
        throw std::invalid_argument("Unknown world dependency root");
    work_.clear();
    rows_.clear();
    if (++epoch_ == 0) {
      std::fill(visited_.begin(), visited_.end(), 0);
      ++epoch_;
    }
    const auto enqueue = [&](NodeId node) {
      if (visited_[node] != epoch_) {
        visited_[node] = epoch_;
        work_.push_back(node);
      }
    };
    for (const auto root : roots)
      enqueue(root);
    for (size_t index = 0; index < work_.size(); ++index) {
      const auto node = work_[index];
      if (rowsByNode_[node] != noRow)
        rows_.push_back(rowsByNode_[node]);
      for (const auto child : state.children(node))
        enqueue(child);
    }
    // Stable query ordering also permits reuse across reordered/overlapping roots.
    std::sort(rows_.begin(), rows_.end());
    return rows_;
  }
  size_t visitedCount() const { return work_.size(); }

private:
  static constexpr size_t noRow = std::numeric_limits<size_t>::max();
  uint64_t generation_{};
  uint32_t epoch_{};
  std::vector<size_t> rowsByNode_, rows_;
  std::vector<uint32_t> visited_;
  std::vector<NodeId> work_;
};
} // namespace ovr::source
