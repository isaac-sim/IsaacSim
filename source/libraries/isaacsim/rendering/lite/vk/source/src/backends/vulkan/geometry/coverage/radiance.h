// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "footprint_work.h"

namespace ovr::detail {
// Fast Diffuse lighting for selected aggregate footprints. Uses the ordinary
// Lighting/LightRecord ABI and light estimators, before pixel composition.
// Captured material moments contain no illumination, so light edits need no
// material capture. Mixed normals use a second-order angular approximation;
// parallel/antiparallel groups evaluate the ordinary model at one/two normals.
class CoverageRadiance {
public:
  struct Limits {uint32_t footprints{},cuts{},nodes{},instances{},lights{},cells{},lightIndices{};};
  enum Binding {Footprints,Control,Cuts,Nodes,Instances,Lights,Radiance,Dispatch,Counts,LightIndices,BindingCount};
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageRadiance(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  ~CoverageRadiance();
  // All buffers and the standard frame Lighting UBO belong to a retired slot.
  // Control/Radiance/Dispatch must not alias any input or each other. Dispatch
  // needs INDIRECT usage. Geometry/material namespace matches FootprintWork.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,
               VkDescriptorBufferInfo lighting,VkDescriptorBufferInfo clusters,Limits);
  // Inside FootprintWork's list callback, before its final recovery. Invalid
  // lighting sets LightingFailure; the same recovery retains complete sources.
  // GPU-sized work; no world reads, allocation, counts or queue waits here.
  void record(VkCommandBuffer,unsigned);
private:
  struct Frame {
    std::array<VkDescriptorBufferInfo,BindingCount> buffers{};
    Limits limits{};bool ready{};
  };
  VkDevice device_{};VkDescriptorSetLayout lighting_{};VkDescriptorPool pool_{};
  std::array<VkDescriptorSet,3> sets_{};std::array<Frame,3> frames_{};
  std::unique_ptr<ComputeProgram> program_;
  void destroy();
};
} // namespace ovr::detail
