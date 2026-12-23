// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Writes nearest covered depth into an already initialized D32 capture layer.
// The caller transitions the image into/out of DEPTH_ATTACHMENT_OPTIMAL and
// owns scene/texture descriptors and the capture projection epoch.
class SoftwareDepthCapture {
public:
  SoftwareDepthCapture(VkDevice,VkDescriptorSetLayout scene,VkDescriptorSetLayout textures,
                       VkPipelineCache pipelineCache = VK_NULL_HANDLE);
  ~SoftwareDepthCapture();
  SoftwareDepthCapture(const SoftwareDepthCapture&)=delete;
  SoftwareDepthCapture& operator=(const SoftwareDepthCapture&)=delete;
  void record(VkCommandBuffer,VkDescriptorSet scene,VkDescriptorSet textures,
              VkImageView layer,uint32_t width,uint32_t height,VkRect2D region,
              const std::array<float,16>& inverseViewProjection) const;
private:
  VkDevice device_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
};
} // namespace ovr::detail
