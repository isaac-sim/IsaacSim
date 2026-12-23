// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "draw_work.h"

namespace ovr::detail {
// Camera color consumer for ordered diffuse proxy planes. Uses the renderer's
// existing lighting descriptor set and minimalDiffuse implementation. Like
// ordinary transparent draws it tests opaque depth but does not write depth.
// Picking, depth-only/debug and other passes still require their own qualified
// consumer; this component must not suppress those source draws.
class CoverageRaster {
public:
  enum Binding { Work, Prototypes, Instances, Directions, Requests, Metadata, BufferCount };
  // UNDEFINED second format selects the ordinary single-target color pass.
  CoverageRaster(VkPhysicalDevice, VkDevice, VkPipelineCache, VkDescriptorSetLayout lighting,
                 std::array<VkFormat,2> colors, VkSampleCountFlagBits = VK_SAMPLE_COUNT_1_BIT, bool lightField=false);
  ~CoverageRaster();
  CoverageRaster(const CoverageRaster&) = delete;
  void prepare(unsigned retiredSlot,const std::array<VkDescriptorBufferInfo,BufferCount>&,
               const std::array<VkDescriptorImageInfo,3>& coverageAlbedoNormal,
               VkDescriptorImageInfo field={},VkDescriptorBufferInfo fieldState={});
  // Within matching dynamic rendering, with viewport/scissor already set.
  // Accepts the public forward-depth camera (as draw work does); converts it
  // once to the renderer's reversed-depth attachment convention.
  // Uses CoverageDrawWork's sorted buffer and indirect Control::draw. The cache
  // and all source descriptors must match the work producer's immutable frame.
  void draw(VkCommandBuffer,unsigned frame,VkDescriptorSet lighting,std::span<const float,16> matrix,
            VkDescriptorBufferInfo control) const;
private:
  void destroy();
  VkDevice device_{};
  bool lightField_{};
  VkPhysicalDeviceLimits limits_{};
  VkDescriptorSetLayout descriptors_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  std::array<VkDescriptorSet,3> sets_{};
  std::array<bool,3> ready_{};
};
} // namespace ovr::detail
