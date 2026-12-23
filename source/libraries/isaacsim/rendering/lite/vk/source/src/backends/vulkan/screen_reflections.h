// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <vulkan/vulkan.h>
namespace ovr::detail {
class ScreenReflectionPass {
public:
  struct Statistics {
    uint32_t queued{}, traced{}, hits{}, queries{}, outside{}, rejected{};
  };
  ScreenReflectionPass(VkPhysicalDevice, VkDevice, uint32_t samples = 0);
  ~ScreenReflectionPass();
  ScreenReflectionPass(const ScreenReflectionPass &) = delete;
  ScreenReflectionPass &operator=(const ScreenReflectionPass &) = delete;
  void prepare(unsigned, uint32_t, uint32_t, VkImageView, VkImageView,
               VkImageView, const std::array<float, 16> &,
               const std::array<float, 16> &, const std::array<float, 4> &,
               float sourceScale = 1);
  VkDescriptorBufferInfo guides(unsigned slot) const;
  // Reuse the current-frame GPU scratch after previous consumers finish.
  void beginGuideWrites(VkCommandBuffer);
  void record(VkCommandBuffer, unsigned);
  Statistics statistics(unsigned) const; // after the ordinary slot fence
private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  struct Slot {
    Buffer parameters, readback;
    VkDescriptorSet set{};
  };
  struct Scratch {
    Buffer guides, work, counters;
    uint32_t width{}, height{};
    VkDeviceSize pixelCapacity{};
  } scratch_;
  Buffer allocate(VkDeviceSize, VkBufferUsageFlags, bool);
  void release(Buffer &);
  void destroy();
  bool profile_{};
  uint32_t samples_{}, guideWords_{8};
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout setLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  std::array<VkPipeline, 3> pipelines_{};
  VkSampler sampler_{};
  VkDeviceSize maxRange_{};
  uint32_t maxGroups_{};
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
