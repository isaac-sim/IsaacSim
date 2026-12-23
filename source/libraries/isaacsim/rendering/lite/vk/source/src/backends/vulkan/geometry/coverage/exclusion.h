// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_requests.h"

namespace ovr::detail {
// Conservative screen-space disjointness from ordinary transparent geometry.
// Filter before view requests: excluded candidates keep source geometry and do
// not spend capture budget. All transforms and overlap decisions stay on GPU.
class CoverageExclusion {
public:
  struct Blocker {
    std::array<float,3> minimum{};
    uint32_t instance{};
    std::array<float,3> maximum{};
    uint32_t reserved{};
  };
  static_assert(sizeof(Blocker)==32);
  static constexpr uint32_t tileSide=16;
  struct Limits {
    uint32_t candidates{},prototypes{},instances{},blockers{},width{},height{},firstMip{};
    bool aggregates{};
  };
  enum Binding { Candidates,Prototypes,Instances,Blockers,Mask,Filtered,BindingCount };
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageExclusion(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Caller retains buffers until the ordinary slot fence. Mask needs TRANSFER_DST.
  // Inputs are immutable; Mask and Filtered must not alias any other range.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  void record(VkCommandBuffer,unsigned,std::span<const float,16>) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot { Limits limits{}; VkDescriptorBufferInfo mask{}; bool ready{}; };
  std::array<Slot,3> slots_{};
};
} // namespace ovr::detail
