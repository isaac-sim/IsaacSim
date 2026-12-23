// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "transform_state.h"

namespace ovr::scene {
enum class Purpose { Inherit, Included, Excluded };
struct VisibilityInput {
  TransformState::NodeId node, parent;
  bool invisible{};
  Purpose purpose = Purpose::Inherit;
};

// Visibility/purpose follow namespace ancestry, independently of native
// transform parents and reset-stack flags. An authored purpose overrides its
// inherited purpose; visibility cannot override an invisible ancestor.
class VisibilityState {
  using NodeId = TransformState::NodeId;
  struct Node {
    NodeId parent = TransformState::noParent;
    std::vector<NodeId> children;
    Purpose purpose = Purpose::Inherit;
    bool invisible{}, inheritedInvisible{}, included = true;
  };
  std::vector<Node> nodes_;
  uint64_t generation_{};

public:
  uint64_t generation() const { return generation_; }
  size_t size() const { return nodes_.size(); }
  bool visible(NodeId id) const {
    const auto &node = nodes_.at(id);
    return !node.inheritedInvisible && node.included;
  }
  VisibilityState prepare(const std::vector<VisibilityInput> &inputs,
                          uint64_t generation) const {
    return prepare(inputs.size(), generation, [&](const auto& accept) {
      for (const auto& input : inputs) accept(input);
    });
  }
  // Populate the unpublished destination directly. The producer must establish
  // complete membership and finish successfully; no scene-sized input array is
  // needed. Every row is consumed synchronously and no borrowed input survives.
  template<class Populate>
  VisibilityState prepare(size_t count, uint64_t generation, Populate&& populate) const {
    const bool rebuild = generation_ != generation;
    VisibilityState next = rebuild ? VisibilityState{} : *this;
    if (rebuild) {
      next.nodes_.resize(count);
      next.generation_ = generation;
    }
    if (next.nodes_.size() != count)
      throw std::runtime_error("Visibility membership changed");
    std::vector<uint8_t> seen(count), dirty(count), visiting(count);
    std::vector<NodeId> affected;
    populate([&](const VisibilityInput& input) {
      if (input.node >= count || seen[input.node]++ ||
          (input.parent != TransformState::noParent &&
           input.parent >= count))
        throw std::runtime_error("Invalid visibility identity");
      auto &node = next.nodes_[input.node];
      if (!rebuild && node.parent != input.parent)
        throw std::runtime_error("Visibility ancestry changed");
      if (rebuild) {
        node.parent = input.parent;
        if (input.parent != TransformState::noParent)
          next.nodes_[input.parent].children.push_back(input.node);
      }
      if (rebuild || node.invisible != input.invisible ||
          node.purpose != input.purpose) {
        dirty[input.node] = 1;
        affected.push_back(input.node);
      }
      node.invisible = input.invisible;
      node.purpose = input.purpose;
    });
    if (std::find(seen.begin(), seen.end(), uint8_t(0)) != seen.end())
      throw std::runtime_error("Incomplete visibility membership");
    for (size_t i = 0; i < affected.size(); ++i)
      for (auto child : next.nodes_[affected[i]].children)
        if (!dirty[child]) {
          dirty[child] = 1;
          affected.push_back(child);
        }
    std::vector<NodeId> chain;
    for (auto id : affected) {
      auto current = id;
      while (current != TransformState::noParent && dirty[current] && visiting[current] != 2) {
        if (visiting[current] == 1) throw std::runtime_error("Cyclic visibility ancestry");
        visiting[current] = 1;
        chain.push_back(current);
        current = next.nodes_[current].parent;
      }
      while (!chain.empty()) {
        const auto nodeId = chain.back(); chain.pop_back();
        auto& node = next.nodes_[nodeId];
        const bool root = node.parent == TransformState::noParent;
        node.inheritedInvisible = node.invisible || (!root && next.nodes_[node.parent].inheritedInvisible);
        node.included = node.purpose == Purpose::Inherit
            ? root || next.nodes_[node.parent].included : node.purpose == Purpose::Included;
        visiting[nodeId] = 2;
      }
    }
    return next;
  }
};
} // namespace ovr::scene
