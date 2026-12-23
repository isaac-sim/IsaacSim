// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_requests.h"

namespace ovr::detail {
// Optional diagnostic reduction, never an admission or publication dependency.
// Counts source index weight, not post-LOD or post-occlusion submitted work.
class CoverageDiagnostics {
public:
  enum Reason { Disabled, Excluded, ViewRejected, CacheMissing, ConsumerRejected, Accepted, ReasonCount };
  struct Count { uint32_t sources{},indicesLow{},indicesHigh{},reserved{};
    uint64_t indices() const {return (uint64_t(indicesHigh)<<32)|indicesLow;} };
  static_assert(sizeof(Count)==16);
  // Aggregate mode uses Disabled/Bypass/Ordinary/Owned in the first four rows.
  // Original/prototypes retain the original source namespace, while Filtered
  // contains hierarchy candidates. Requests/Results are unused in this mode.
  struct Limits {uint32_t candidates{},prototypes{},slots{};bool aggregates{};};
  enum Binding { Original,Filtered,Prototypes,Requests,Results,Acceptance,Counts,BindingCount };
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageDiagnostics(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Counts needs TRANSFER_DST and TRANSFER_SRC; all source inputs are read-only.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  void record(VkCommandBuffer,unsigned) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {Limits limits{};VkDescriptorBufferInfo counts{};bool ready{};};
  std::array<Slot,3> slots_{};
};
} // namespace ovr::detail
