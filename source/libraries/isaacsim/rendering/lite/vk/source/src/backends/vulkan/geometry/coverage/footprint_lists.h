// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "footprint_work.h"

namespace ovr::detail {
// Immutable pixel lists after record(). Each entry is {footprint,next}; empty
// heads use UINT_MAX. Consumers read normal words, not atomics. A failed list
// invalidates every aggregate and restores source draws through FootprintWork.
class CoverageFootprintLists {
public:
  struct Limits {uint32_t width{},height{},footprints{},entries{};};
  enum Binding {Footprints,Control,Heads,Entries,State,BindingCount};
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageFootprintLists(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Heads, Entries and State are disjoint output storage buffers. Control is
  // FootprintWork's read/write control. State contains the saturated entry count.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  // Use inside FootprintWork's list callback so overflow recovers source before
  // drawing. No host counts or allocations. The control's dispatch row width
  // must equal FootprintWork::dispatchWidth() on the same physical device.
  void record(VkCommandBuffer,unsigned);
private:
  struct Frame {std::array<VkDescriptorBufferInfo,BindingCount> buffers{};Limits limits{};bool ready{};};
  VkDevice device_{};ComputeProgram program_;std::array<Frame,3> frames_{};
};
} // namespace ovr::detail
