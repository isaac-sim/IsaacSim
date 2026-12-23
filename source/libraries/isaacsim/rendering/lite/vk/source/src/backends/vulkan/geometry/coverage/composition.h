// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "footprint_lists.h"

namespace ovr::detail {
// Linear color composition of compact coverage/depth distributions over the
// remaining source render. Lighting is supplied separately, once per footprint;
// this pass neither evaluates materials nor integrates lights per pixel sample.
class CoverageComposition {
public:
  struct Limits {
    uint32_t width{},height{},footprints{},entries{};
    // Regular spatial source grid: 1, 2 or 4 samples per axis. This is NOT
    // native MSAA or temporal reconstruction. 4 retains the experimental oracle.
    uint32_t sampleSide{1};bool reversedDepth{true};
  };
  struct Image {
    VkImage image{};VkDescriptorImageInfo view{};
    uint32_t width{},height{};VkFormat format{};
  };
  enum Binding {Footprints,Control,Heads,Entries,Radiance,BindingCount};
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageComposition(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  ~CoverageComposition();
  // Radiance is one linear RGB vec4 per footprint, prepared from the same
  // material/lighting snapshot as sourceColor. Alpha is ignored. Source inputs
  // are single-sample 2D floating-point images at width/height * sampleSide.
  // Output is a distinct RGBA16F storage image at width/height, in GENERAL.
  // Caller transitions images and retains all resources through slot retirement.
  // Distinct views of the same image (and aliased image memory) are not allowed.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,
               const Image& sourceColor,const Image& sourceDepth,const Image& output,Limits);
  // After FootprintWork/list recovery AND source drawing. Failed/empty lists
  // resolve only source samples. No persistent color history or private copies.
  void record(VkCommandBuffer,unsigned);
private:
  struct Frame {Limits limits{};bool ready{};};
  VkDevice device_{};VkDescriptorSetLayout images_{};VkDescriptorPool pool_{};
  std::array<VkDescriptorSet,3> sets_{};std::array<Frame,3> frames_{};
  std::unique_ptr<ComputeProgram> program_;
  void destroy();
};
} // namespace ovr::detail
