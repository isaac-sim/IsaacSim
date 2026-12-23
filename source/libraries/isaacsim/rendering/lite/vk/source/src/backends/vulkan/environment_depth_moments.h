// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <span>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Camera-independent, queue-ordered moments of the ordinary directional depth
// captures. The caller retires readers before replacing image storage.
class EnvironmentDepthMoments {
public:
  EnvironmentDepthMoments(VkPhysicalDevice, VkDevice);
  ~EnvironmentDepthMoments();
  EnvironmentDepthMoments(const EnvironmentDepthMoments &) = delete;
  EnvironmentDepthMoments &operator=(const EnvironmentDepthMoments &) = delete;
  void
  prepare(uint32_t side, uint32_t layers, VkImageView depth,
          VkImageLayout depthLayout = VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL);
  void initialize(VkCommandBuffer);
  void record(VkCommandBuffer, std::span<const VkRect2D> changedDepth);
  void submitted() { initialized_ = true; }
  VkDescriptorImageInfo sampled() const {
    return {sampler_, sampled_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  }
  uint64_t bytes() const { return bytes_; }

private:
  void releaseImage();
  void transition(VkCommandBuffer, VkImageLayout, VkImageLayout,
                  VkPipelineStageFlags2, VkAccessFlags2, VkPipelineStageFlags2,
                  VkAccessFlags2, uint32_t first = 0, uint32_t count = 0);
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkImage image_{};
  VkDeviceMemory memory_{};
  VkImageView sampled_{};
  std::array<VkImageView, 9> views_{};
  std::array<VkDescriptorSet, 9> sets_{};
  VkSampler sampler_{}, depthSampler_{};
  VkDescriptorSetLayout descriptors_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  uint32_t side_{}, layers_{}, levels_{};
  uint64_t bytes_{};
  bool initialized_{};
};
} // namespace ovr::detail
