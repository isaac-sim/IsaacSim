// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "visibility_state.h"
#include <cstring>
#include <span>
#include <ovr/scene.h>

namespace ovr::scene {
struct InstanceSeed {
  TransformState::NodeId node;
  Bounds local, world;
  ovr::Instance material;
  ovr::Draw draw{};
  bool hasVertices{}, prototypeOnly{};
};
struct InstanceRecord {
  TransformState::NodeId node;
  Bounds local, world;
  ovr::Draw draw{};
  bool hasVertices{}, prototypeOnly{}, visible{};
  Transform publishedWorld{};
  bool worldValid{}, boundsDirty = true;
};
class InstanceState {
  uint64_t generation_{};
  size_t leafBase_ = 1;
  std::vector<Bounds> boundsTree_;
  // Generation-scoped node -> instance adjacency. Multiple meshes may consume
  // the same source transform. No path lookup or scan of unrelated records.
  std::vector<size_t> nodeOffsets_, nodeInstances_, pendingBounds_, selected_;
  std::vector<uint8_t> selectedFlags_;
  size_t visited_{};
  bool initialized_{};

  void updateBounds(size_t index, const Bounds &leaf) {
    index += leafBase_;
    if (boundsTree_[index].min == leaf.min && boundsTree_[index].max == leaf.max) return;
    boundsTree_[index] = leaf;
    // Refit only ancestors whose aggregate actually changed. An interior
    // moving object usually stops well before the scene root.
    while (index > 1) {
      index /= 2;
      Bounds merged;
      for (unsigned c = 0; c < 3; ++c) {
        merged.min[c] = std::min(boundsTree_[index * 2].min[c], boundsTree_[index * 2 + 1].min[c]);
        merged.max[c] = std::max(boundsTree_[index * 2].max[c], boundsTree_[index * 2 + 1].max[c]);
      }
      if (boundsTree_[index].min == merged.min && boundsTree_[index].max == merged.max) break;
      boundsTree_[index] = merged;
    }
  }

  void validate(const TransformState &transforms,
                const VisibilityState &visibility) const {
    if (generation_ != transforms.generation() ||
        visibility.generation() != transforms.generation())
      throw std::runtime_error("Stale instance generation");
    if (gpu.size() != records.size() ||
        nodeOffsets_.size() != transforms.size() + 1 ||
        visibility.size() != transforms.size())
      throw std::runtime_error("Invalid instance storage");
  }
  void updateRecord(size_t i, const TransformState &transforms,
                    const VisibilityState &visibility, bool refreshBounds) {
    ++visited_;
    auto &record = records[i];
    const auto &world = transforms.world(record.node);
    const bool worldChanged = !record.worldValid ||
        std::memcmp(world.data(), record.publishedWorld.data(), sizeof(Transform)) != 0;
    if (worldChanged) {
      for (size_t c = 0; c < 16; ++c)
        gpu[i].transform[c] = static_cast<float>(world[c]);
      record.publishedWorld = world;
      record.worldValid = true;
      if (!record.boundsDirty) pendingBounds_.push_back(i);
      record.boundsDirty = true;
    }
    const bool visibilityChanged = record.visible != visibility.visible(record.node);
    record.visible = visibility.visible(record.node);
    const bool boundsChanged = refreshBounds && record.boundsDirty;
    if (boundsChanged) {
      record.world = transformedBounds(record.local.min.data(),
                                       record.local.max.data(), world);
      record.boundsDirty = false;
    }
    drawsChanged |= visibilityChanged && !record.prototypeOnly && record.draw.indexCount;
    if (worldChanged || boundsChanged || visibilityChanged)
      changes.push_back({i, worldChanged, boundsChanged, visibilityChanged});
    if (boundsChanged || visibilityChanged)
      updateBounds(i, record.visible && !record.prototypeOnly && record.hasVertices ? record.world : Bounds{});
  }
  void finish(bool refreshBounds) {
    if (refreshBounds) pendingBounds_.clear();
    if (drawsChanged) {
      draws.clear();
      for (const auto &record : records)
        if (record.visible && !record.prototypeOnly && record.draw.indexCount)
          draws.push_back(record.draw);
    }
    bounds = boundsTree_.empty() ? Bounds{} : boundsTree_[1];
  }

public:
  struct Change { size_t index; bool transform, bounds, visibility; };
  std::vector<InstanceRecord> records;
  std::vector<ovr::Instance> gpu;
  std::vector<ovr::Draw> draws;
  std::vector<Change> changes;
  bool drawsChanged{};
  Bounds bounds;
  void seed(const std::vector<InstanceSeed> &seeds, uint64_t generation, size_t nodeCount) {
    InstanceState next;
    next.generation_ = generation;
    if (seeds.size() >= TransformState::noParent)
      throw std::runtime_error("Instance identity space exhausted");
    next.records.reserve(seeds.size());
    next.gpu.reserve(seeds.size());
    next.draws.reserve(seeds.size());
    next.changes.reserve(seeds.size());
    next.pendingBounds_.reserve(seeds.size());
    next.selected_.reserve(seeds.size());
    next.selectedFlags_.resize(seeds.size());
    next.nodeOffsets_.resize(nodeCount + 1);
    next.nodeInstances_.resize(seeds.size());
    for (const auto &seed : seeds) {
      if (seed.node >= nodeCount) throw std::runtime_error("Invalid instance node");
      ++next.nodeOffsets_[seed.node + 1];
    }
    for (size_t i = 1; i < next.nodeOffsets_.size(); ++i)
      next.nodeOffsets_[i] += next.nodeOffsets_[i - 1];
    auto cursor = next.nodeOffsets_;
    for (size_t i = 0; i < seeds.size(); ++i) {
      next.nodeInstances_[cursor[seeds[i].node]++] = i;
      next.pendingBounds_.push_back(i);
    }
    while (next.leafBase_ < seeds.size()) next.leafBase_ *= 2;
    next.boundsTree_.resize(next.leafBase_ * 2);
    for (const auto &seed : seeds) {
      auto draw = seed.draw;
      draw.firstInstance = static_cast<uint32_t>(next.records.size());
      draw.instanceCount = 1;
      next.records.push_back({seed.node, seed.local, seed.world, draw,
                              seed.hasVertices, seed.prototypeOnly, false});
      next.gpu.push_back(seed.material);
    }
    *this = std::move(next);
  }
  uint64_t generation() const { return generation_; }
  void update(const TransformState &transforms,
              const VisibilityState &visibility, bool refreshBounds) {
    validate(transforms, visibility);
    // The full adapter also validates records before mutating anything. Topology
    // changes and visibility changes continue to enter through this path.
    for (const auto &record : records)
      if (record.node >= transforms.size())
        throw std::runtime_error("Invalid instance node");
    changes.clear();
    drawsChanged = false;
    visited_ = 0;
    for (size_t i = 0; i < records.size(); ++i)
      updateRecord(i, transforms, visibility, refreshBounds);
    finish(refreshBounds);
    initialized_ = true;
  }
  // Caller supplies the complete affected set from a live transform transaction
  // and proves visibility unchanged. Initial publication and topology/visibility
  // updates must use update(). Nothing here asserts source history coverage.
  void updateChanged(const TransformState &transforms,
                     const VisibilityState &visibility, bool refreshBounds,
                     std::span<const TransformState::NodeId> nodes) {
    validate(transforms, visibility);
    for (auto node : nodes)
      if (node >= transforms.size())
        throw std::runtime_error("Invalid changed instance node");
    if (!initialized_) {
      update(transforms, visibility, refreshBounds);
      return;
    }
    selected_.clear();
    const auto select = [&](size_t i) {
      if (!selectedFlags_[i]) {
        selectedFlags_[i] = 1;
        selected_.push_back(i);
      }
    };
    for (auto node : nodes)
      for (size_t j = nodeOffsets_[node]; j < nodeOffsets_[node + 1]; ++j)
        select(nodeInstances_[j]);
    // Deferred bound updates must be applied even when this tick has no new
    // transform changes. The queue contains each dirty instance exactly once.
    if (refreshBounds) for (size_t i : pendingBounds_) select(i);
    changes.clear();
    drawsChanged = false;
    visited_ = 0;
    for (size_t i : selected_) {
      updateRecord(i, transforms, visibility, refreshBounds);
      selectedFlags_[i] = 0;
    }
    finish(refreshBounds);
  }
  size_t visitedCount() const { return visited_; }
};
} // namespace ovr::scene
