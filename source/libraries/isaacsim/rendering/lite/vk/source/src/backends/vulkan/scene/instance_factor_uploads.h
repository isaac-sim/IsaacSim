// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "instance_transforms.h"
#include <functional>
#include <memory>
#include <ovr/instance_transform_source.h>

namespace ovr::detail {
// Shared factor tables with independent world provenance in three frame slots.
// All calls are renderer-thread serialized. prepare requires a retired slot;
// prepare/record/submitted-or-abort complete before preparing another slot.
class InstanceFactorUploads {
public:
  using Range = InstanceTransformSource::ParentRange;
  struct Allocation {
    std::shared_ptr<void> owner;
    VkDescriptorBufferInfo buffer{};
    void* mapped{};
  };
  // Device tables need device-local memory. Mapped staging/status allocations
  // must be host coherent. The device/allocator context must outlive all owners.
  using Allocate = std::function<Allocation(VkDeviceSize, VkBufferUsageFlags, bool)>;
  InstanceFactorUploads(VkPhysicalDevice, VkDevice, Allocate,
                        FactorArithmetic = FactorArithmetic::Baseline,
                        VkPipelineCache = VK_NULL_HANDLE);
  ~InstanceFactorUploads(); // caller retires all submissions first
  InstanceFactorUploads(const InstanceFactorUploads&) = delete;
  InstanceFactorUploads& operator=(const InstanceFactorUploads&) = delete;

  // Admission (including numerical precision) is the caller's responsibility.
  // Only these sorted, disjoint source-parent ranges become GPU-owned. Copies
  // and references are staged synchronously; source need not outlive this call.
  // worldGeneration must change whenever the destination allocation is replaced.
  // The caller retains that destination until the submission fence retires.
  void prepare(unsigned retiredSlot, const InstanceTransformSource&,
               std::span<const Range> admitted, VkDescriptorBufferInfo worlds,
               uint64_t worldGeneration);
  // False means no commands, NOT loss of GPU authority over admitted().
  bool record(VkCommandBuffer, unsigned slot);
  void submitted(unsigned slot) noexcept;
  // Discard the unsubmitted command buffer before abort. No publication occurs;
  // retry reinitializes worlds and any uncertain shared-table contents.
  void abort(unsigned slot) noexcept;
  // Call if a CPU/fallback path overwrites this slot's factored matrix rows.
  void invalidateWorlds(unsigned slot) noexcept;

  std::span<const Range> admitted(unsigned slot) const;
  std::span<const InstanceTransforms::Range> work(unsigned slot) const;
  // Diagnostics count local preparations, independently of dependent worlds.
  // Parent-only updates compose worlds while this count remains zero.
  size_t preparedPoses(unsigned slot) const;
  VkDeviceSize uploadedBytes(unsigned slot) const;
  size_t metadataVisits(unsigned slot) const;
  // Diagnostic only, after the ordinary slot fence. A late status read is never
  // admission or a correctness fallback for already consumed output matrices.
  uint32_t failure(unsigned slot) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
