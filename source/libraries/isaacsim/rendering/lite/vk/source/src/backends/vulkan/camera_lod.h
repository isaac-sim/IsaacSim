// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "camera_work.h"
#include <ovr/geometry_lod_queue.h>
#include <deque>
#include <unordered_map>

namespace ovr::detail {
struct CameraWork::LodState {
  struct Source {
    uint32_t firstVertex{}, firstIndex{}, count{};
    std::shared_ptr<const GeometryStorage> owner;
  };
  struct Entry {
    geometry::LodQueue::Request request;
    LodRecord record;
    uint64_t revision{}, priority{};
    // Chain levels (finest first) with index-buffer-absolute ranges, and the
    // entry's position in the level table; empty for a single candidate.
    std::vector<geometry::Lod::Level> levels;
    uint32_t table{};
  };
  // Large scenes admit very dense prototypes (DSX has 10-13M index ranges):
  // a 1 GiB source and 128 MiB result bound instead of 128/32 MiB.
  explicit LodState(bool largeScene)
      : queue(largeScene ? geometry::LodQueue::Limits{64, size_t(1) << 30, size_t(128) << 20, 3}
                         : geometry::LodQueue::Limits{}) {}
  geometry::LodQueue queue;
  uint64_t generation{1}, revision{1};
  std::vector<Source> sources;
  std::unordered_map<uint64_t, Entry> entries;
  std::vector<uint64_t> waiting;
  // (revision, key) of each publication in ascending revision order. Slots
  // rewrite only records of keys published since their last revision.
  std::vector<std::pair<uint64_t, uint64_t>> published;
  size_t cursor{};
  bool prioritiesChanged{}, idleReported{};
  // nextIndex/nextNode include space reserved for candidates still uploading.
  uint32_t nextIndex{}, capacity{};
  // Level table entries follow the per-record LOD records in each slot's
  // buffer. Capacity covers every registered key at the configured levels.
  uint32_t nextTable{}, tableCapacity{};
  uint32_t nextNode{}, nodeCapacity{};
  // Candidates admitted for upload, in FIFO order. Each owns its reserved
  // index and node range; offsets advance only after a successful submission.
  struct Upload {
    geometry::LodQueue::Completion completion;
    uint32_t indexBase{}, nodeBase{};
    size_t offset{}, nodeOffset{};
  };
  std::deque<Upload> uploads;
  // Per-frame upload budget. Many small candidates share one frame's staging
  // copy; one large candidate still spans several frames.
  static constexpr size_t uploadBytes = 8u * 1024u * 1024u;
  static constexpr unsigned maximumTakes = 256;
};
} // namespace ovr::detail
