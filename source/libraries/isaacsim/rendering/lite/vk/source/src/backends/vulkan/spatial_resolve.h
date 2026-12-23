// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Per-slot descriptors; caller has retired that slot before changing them.
// Normally resolves directly to output buffers. The image variant supplies
// a full-resolution color attachment when raster overlays follow the resolve.
class SpatialResolve {
public:
  SpatialResolve(VkPhysicalDevice, VkDevice, uint32_t slots, bool imageOutput = false);
  ~SpatialResolve();
  SpatialResolve(const SpatialResolve &) = delete;
  SpatialResolve &operator=(const SpatialResolve &) = delete;
  void validate(uint32_t outputWidth, uint32_t outputHeight, bool motion) const;
  void record(VkCommandBuffer, uint32_t slot,
              const std::array<VkDescriptorImageInfo, 2> &images,
              const std::array<VkDescriptorBufferInfo, 5> &buffers,
              uint32_t width, uint32_t height, uint32_t outputWidth,
              uint32_t outputHeight, uint32_t flags, VkImageView output = VK_NULL_HANDLE);

private:
  void destroy();
  VkDevice device_{};
  bool imageOutput_{};
  VkDescriptorSetLayout setLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  VkSampler sampler_{};
  VkBuffer dummy_{};
  VkDeviceMemory memory_{};
  VkDeviceSize maxRange_{};
  std::array<VkDescriptorSet, 3> sets_{};
};
} // namespace ovr::detail
