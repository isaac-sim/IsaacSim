// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "moment_prepare.h"

namespace ovr::detail {
// Retained directional records for aggregate hierarchy nodes. A node is a
// capture prototype; each view has a stable row independent of cache eviction.
class CoverageMomentTable {
public:
  using Record = CoverageMomentPreparation::Record;
  struct Range {
    uint32_t geometryRevision{}, materialRevision{}, first{}, count{};
  };
  static_assert(sizeof(Range) == 16);
  // ways=0 retains dense node/view rows. Sparse storage uses four/eight-way
  // buckets; records/ways is a power of two and independent of node/view count.
  // Range.first is zero and count is the direction inventory for sparse nodes.
  // epoch is a nonzero transaction token for recency in Usage. Consumers must
  // copy selected values into frame-owned work before publication can evict them.
  struct Limits { uint32_t budget{}, slots{}, nodes{}, records{}, ways{}, epoch{}; };
  enum Binding { Ranges, Jobs, Entries, Prepared, Resident, Completions, Usage, BindingCount };
  static VkDeviceSize usageBytes(uint32_t records,uint32_t ways);
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  // Once when allocating/changing layout, not for per-frame revision edits.
  // Dense ranges are disjoint; sparse ranges describe node direction inventory.
  static void validateLayout(std::span<const Range>, uint32_t capacity,uint32_t ways=0);
  CoverageMomentTable(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  // Retired descriptor slots only. All ranges are disjoint STORAGE buffers;
  // resident/usage storage additionally needs TRANSFER_DST. work is the cache's
  // INDIRECT scratch. Caller owns resources and validates immutable row layout.
  void prepare(unsigned frame, const std::array<VkDescriptorBufferInfo, BindingCount>&,
               VkDescriptorBufferInfo work, Limits);
  // New allocation/namespace only, together with the associated cache reset.
  // Existing readers must precede reset on this queue or retain an old table.
  void recordReset(VkCommandBuffer, unsigned frame) const;
  // Between capture/reduction and cache resolve. Failed/stale jobs leave the
  // resident row untouched and report Failed; successful complete records are
  // copied before Success is visible. No count readback or internal wait.
  // Sparse publication serializes the bounded job batch, replacing
  // stale/empty/oldest rows. A row published by this batch cannot be evicted by
  // a later job in the same batch. Sparse callers clear capture-cache entries each
  // transaction: their Ready bit cannot establish retained-table residency.
  // Consumers check current node revisions, view identity and Success. Cache
  // slot generations are transient and are not the retained row's identity.
  void record(VkCommandBuffer, unsigned frame);
private:
  struct Frame {
    VkDescriptorBufferInfo resident{}, usage{}, work{};
    Limits limits{};
    bool ready{};
  };
  VkDevice device_{};
  ComputeProgram program_;
  std::array<Frame, 3> frames_{};
};
} // namespace ovr::detail
