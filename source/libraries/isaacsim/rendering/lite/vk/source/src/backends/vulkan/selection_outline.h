// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// GPU-only separable outline dilation and RGBA8 composition. The caller owns
// frame resources, producer barriers and completion. Record active groups in
// ascending order to preserve public selection-style layering.
class SelectionOutline {
public:
  SelectionOutline(VkDevice, uint32_t maxGroupsX, uint32_t maxGroupsY);
  ~SelectionOutline();
  SelectionOutline(const SelectionOutline&) = delete;
  SelectionOutline& operator=(const SelectionOutline&) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  // Storage buffers: uvec2 mask[pixels] (x=group, UINT_MAX=background),
  // uint horizontal[pixels], uint RGBA8 color[pixels]. No full-frame CPU copy.
  // Fill modes: 0/1 leave interior unchanged, 2 outline color, 3 fill color.
  void record(VkCommandBuffer, VkDescriptorSet, VkExtent2D, uint32_t group,
              uint32_t radius, uint32_t fillMode,
              const std::array<float,4>& outline,
              const std::array<float,4>& fill) const;
private:
  VkDevice device_{};
  uint32_t maxGroupsX_{}, maxGroupsY_{};
  VkDescriptorSetLayout layout_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline pipeline_{};
  void destroy();
};
}
