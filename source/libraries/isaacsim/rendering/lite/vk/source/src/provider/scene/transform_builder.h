// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "transform_state.h"

namespace ovr::scene {
// Populate an unpublished graph directly from completed source rows. Paths are
// owned once by the graph; parent names and decoded values are consumed during
// set(), never retained in a second parent map or matrix array. The caller must
// establish successful source-read completion before calling finish().
class TransformBuilder {
public:
  using NodeId = TransformState::NodeId;
  TransformBuilder(const TransformState& previous, std::span<const std::string> paths) {
    if (previous.updating_)
      throw std::logic_error("Cannot rebuild an active transform transaction");
    if (previous.generation_ == std::numeric_limits<uint64_t>::max() ||
        paths.size() >= TransformState::noParent)
      throw std::runtime_error("Transform identity space exhausted");
    next_.generation_ = previous.generation_ + 1;
    next_.nodes_.resize(paths.size());
    next_.indices_.reserve(paths.size());
    states_.resize(paths.size());
    for (NodeId i = 0; i < paths.size(); ++i)
      if (!next_.indices_.emplace(paths[i], i).second)
        throw std::runtime_error("Duplicate transform node");
  }
  TransformBuilder(const TransformBuilder&) = delete;
  TransformBuilder& operator=(const TransformBuilder&) = delete;

  void set(size_t row, std::string_view parent, const TransformValue& input) {
    if (closed_) throw std::logic_error("Transform builder is closed");
    try {
      if (row >= states_.size() || states_[row] != missing)
        throw std::runtime_error("Invalid or duplicate transform row");
      if (!finiteMatrix(input.value)) throw std::runtime_error("Invalid input transform");
      const auto authority = input.authority == Authority::Identity ? identityValue
          : input.authority == Authority::Local ? localValue
          : input.authority == Authority::World ? worldValue : missing;
      if (authority == missing) throw std::runtime_error("Invalid transform authority");
      const auto parentId = parent.empty() || parent == "/" ? TransformState::noParent : next_.id(parent);
      if (!parent.empty() && parent != "/" && parentId == TransformState::noParent)
        throw std::runtime_error("Missing parent: " + std::string(parent));
      auto& node = next_.nodes_[row];
      node.parent = parentId;
      node.reset = input.reset;
      node.local = input.value; // Authored world is backsolved only after parents resolve.
      if (parentId != TransformState::noParent)
        next_.nodes_[parentId].children.push_back(static_cast<NodeId>(row));
      states_[row] = authority;
    } catch (...) {
      closed_ = true;
      throw;
    }
  }

  TransformState finish() && {
    if (closed_) throw std::logic_error("Transform builder is closed");
    closed_ = true;
    if (std::find(states_.begin(), states_.end(), missing) != states_.end())
      throw std::runtime_error("Incomplete transform input");
    // Explicit ancestor stack handles arbitrarily deep hierarchies without
    // recursive C++ calls. Even reset/world-authority nodes validate ancestry.
    std::vector<NodeId> chain;
    for (NodeId start = 0; start < next_.nodes_.size(); ++start) {
      auto current = start;
      while (current != TransformState::noParent && !(states_[current] & resolved)) {
        if (states_[current] & visiting) throw std::runtime_error("Cyclic parent graph");
        states_[current] |= visiting;
        chain.push_back(current);
        current = next_.nodes_[current].parent;
      }
      while (!chain.empty()) {
        const auto id = chain.back(); chain.pop_back();
        auto& node = next_.nodes_[id];
        const auto parent = node.parent == TransformState::noParent || node.reset
            ? identity() : next_.nodes_[node.parent].world;
        const auto authority = states_[id] & authorityMask;
        if (authority == worldValue) {
          node.world = node.local;
          node.local = product(node.world, inverse(parent));
        } else {
          if (authority == identityValue) node.local = identity();
          node.world = product(node.local, parent);
        }
        if (!finiteMatrix(node.local) || !finiteMatrix(node.world))
          throw std::runtime_error("Invalid resolved transform");
        states_[id] = resolved;
        ++next_.resolved_;
      }
    }
    return std::move(next_);
  }
private:
  static constexpr uint8_t missing = 0, identityValue = 1, localValue = 2, worldValue = 3;
  static constexpr uint8_t authorityMask = 3, visiting = 4, resolved = 8;
  TransformState next_;
  std::vector<uint8_t> states_;
  bool closed_{};
};
} // namespace ovr::scene
