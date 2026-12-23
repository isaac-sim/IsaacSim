// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Convert opaque surface radiance after lighting consumers, before transparent
// display-space blending. No image ownership or CPU readback. Per-slot sets
// may be updated only after that slot retires.
class HdrDisplay {
public:
  enum class Input { Surface, Reflections, Coverage };
  HdrDisplay(VkDevice, VkDescriptorSetLayout lighting, Input = Input::Surface,
             bool sampledReflections = false);
  ~HdrDisplay();
  HdrDisplay(const HdrDisplay &) = delete;
  HdrDisplay &operator=(const HdrDisplay &) = delete;
  void prepare(unsigned slot, VkImageView radiance, VkImageView identities,
               VkImageView depth, VkDescriptorBufferInfo instances,
               VkDescriptorBufferInfo reflections = {});
  // Coverage input has no surface ID: aggregate pixels can cover source-clear
  // samples. Control/heads come from a completed FootprintWork transaction.
  void prepareCoverage(unsigned, VkImageView radiance, VkImageView depth,
                       VkDescriptorBufferInfo control,VkDescriptorBufferInfo heads);
  void record(VkCommandBuffer, unsigned slot, VkDescriptorSet lighting,
              VkImageView output, uint32_t width, uint32_t height,
              const std::array<float, 16> &inverseCamera,
              bool reflectionsEnabled = false);

private:
  void destroy();
  VkDevice device_{};
  bool reflections_{};
  bool coverage_{};
  VkDescriptorSetLayout descriptorLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  VkSampler sampler_{};
  std::array<VkDescriptorSet, 3> sets_{};
};
} // namespace ovr::detail
