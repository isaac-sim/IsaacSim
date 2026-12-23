// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "ovgl_scene.h"
#include "point_instance_transforms.h"
#include "transform_state.h"
#include <algorithm>
#include <cstdint>
#include <vector>

namespace ovr::scene {
inline Bounds pointInstanceBounds(const Scene& scene, uint32_t index) {
  const auto& placement = scene.point_instances[index];
  const auto& mesh = scene.meshes[placement.prototype_mesh];
  if (!placement.visible || mesh.nvertices <= 0) return {};
  Transform world;
  const auto current=ovr::source::pointInstanceWorld(scene,index);
  std::copy(current.begin(),current.end(),world.begin());
  return transformedBounds(mesh.local_bounds_min, mesh.local_bounds_max, world);
}

// Scene-wide aggregate for CPU queries and lighting setup, not a culling tree.
// Owned by one fixed-membership transform tracker; visibility, local geometry
// and prototype/membership changes require a new tracker. Keep one aggregate per
// contiguous block, so a sparse transform edit does not transform every bound.
class PointInstanceBounds {
public:
  static constexpr size_t blockSize = 64;
  struct Stats { size_t placements{}, blocks{}; };

  // Parent factor motion can invalidate every block without enumerating its
  // placements. Storage stays allocated; a later prepare starts a cold rebuild.
  void invalidate() noexcept { ready_ = false; }

  // Allocate before publishing any changed scene matrices. A cold cache rebuilds
  // all blocks once; callers can defer this until the first actual placement edit.
  void prepare(size_t count) {
    if (ready_ && count_ == count) return;
    ready_ = false;
    count_ = count;
    const size_t blocks = (count + blockSize - 1) / blockSize;
    blocks_.assign(blocks, {});
    dirty_.assign(blocks, 1);
    pending_.resize(blocks);
    for (size_t i = 0; i < blocks; ++i) pending_[i] = i;
    ready_ = true;
  }

  void mark(uint32_t index) {
    if (!ready_ || index >= count_)
      throw std::runtime_error("Invalid changed point bound index");
    const size_t block = index / blockSize;
    if (!dirty_[block]) {
      // Capacity was allocated by prepare; no allocation during scene publication.
      pending_.push_back(block);
      dirty_[block] = 1;
    }
  }

  void markAll() {
    if (!ready_) throw std::runtime_error("Unprepared point bounds");
    pending_.resize(blocks_.size());
    for (size_t i = 0; i < blocks_.size(); ++i) {
      pending_[i] = i;
      dirty_[i] = 1;
    }
  }

  Stats refresh(Scene& scene) {
    if (!ready_ || scene.npoint_instances != count_)
      throw std::runtime_error("Stale point bounds membership");
    Stats stats;
    if (pending_.empty() && count_) return stats;
    for (const size_t block : pending_) {
      Bounds reduced;
      const size_t end = std::min(count_, (block + 1) * blockSize);
      for (size_t i = block * blockSize; i < end; ++i) {
        const auto bound = pointInstanceBounds(scene, uint32_t(i));
        for (unsigned c = 0; c < 3; ++c) {
          reduced.min[c] = std::min(reduced.min[c], bound.min[c]);
          reduced.max[c] = std::max(reduced.max[c], bound.max[c]);
        }
        ++stats.placements;
      }
      blocks_[block] = reduced;
      ++stats.blocks;
    }
    for (const auto block:pending_) dirty_[block]=0;
    pending_.clear();
    Bounds reduced;
    for (const auto& block : blocks_)
      for (unsigned c = 0; c < 3; ++c) {
        reduced.min[c] = std::min(reduced.min[c], block.min[c]);
        reduced.max[c] = std::max(reduced.max[c], block.max[c]);
      }
    std::copy(reduced.min.begin(), reduced.min.end(), scene.point_bounds_min);
    std::copy(reduced.max.begin(), reduced.max.end(), scene.point_bounds_max);
    scene.point_bounds_dirty = 0;
    scene.bounds_dirty = 1;
    return stats;
  }

private:
  bool ready_{};
  size_t count_{};
  std::vector<Bounds> blocks_;
  std::vector<uint8_t> dirty_;
  std::vector<size_t> pending_;
};
} // namespace ovr::scene
