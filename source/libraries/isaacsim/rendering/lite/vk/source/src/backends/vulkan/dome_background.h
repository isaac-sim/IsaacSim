// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Camera-visible dome composited under the finished RGBA8 color target
// (dome_background.frag). Needs only the frame's lighting and texture sets:
// no depth, surface IDs or scene geometry.
class DomeBackground {
public:
  DomeBackground(VkDevice, VkDescriptorSetLayout lighting,
                 VkDescriptorSetLayout textures);
  ~DomeBackground();
  DomeBackground(const DomeBackground &) = delete;
  DomeBackground &operator=(const DomeBackground &) = delete;
  // The target is in COLOR_ATTACHMENT_OPTIMAL and stays there.
  // Emitters (lightCount > 0) are depth-tested against `depth`, which is in
  // DEPTH_ATTACHMENT_OPTIMAL; the dome then composites under the result.
  void record(VkCommandBuffer, VkDescriptorSet lighting,
              VkDescriptorSet textures, VkImageView color, VkImageView depth,
              uint32_t width, uint32_t height, const float *viewProjection,
              uint32_t lightCount, bool dome);

private:
  void destroy();
  VkDevice device_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{}, emitterPipeline_{};
};
} // namespace ovr::detail
