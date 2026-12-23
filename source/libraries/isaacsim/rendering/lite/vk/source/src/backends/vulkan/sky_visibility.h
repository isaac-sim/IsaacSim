// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <span>
#include <vulkan/vulkan.h>
#include <ovr/detail/shadow_atlas.h>

namespace ovr::detail {

// Diffuse skylight visibility at the visible receiver. The result is separate
// from the directional/specular environment field and from indirect bounce.
class SkyVisibility {
public:
  SkyVisibility(VkPhysicalDevice physical, VkDevice device,
                VkPipelineCache cache);
  ~SkyVisibility();
  SkyVisibility(const SkyVisibility &) = delete;
  SkyVisibility &operator=(const SkyVisibility &) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  VkDescriptorSet set(unsigned slot) const { return slots_[slot].set; }
  void prepare(unsigned slot, uint32_t width, uint32_t height);
  // Call only after this submission's fence completes; no work when disabled.
  void report(unsigned slot, uint64_t serial) const;
  void record(VkCommandBuffer command, unsigned slot,
              std::span<const VkDescriptorSetLayout, 5> inputLayouts,
              std::span<const VkDescriptorSet, 5> inputs,
              const float *viewProjection, uint32_t vertexCount,
              bool splitVertices, uint64_t serial, uint64_t sceneRevision,
              uint64_t changesFromRevision, bool allChanged,
              std::span<const ShadowBounds> changedBounds);

private:
  struct Slot {
    VkImage image{};
    VkImageView view{};
    VkDeviceMemory memory{};
    VkDescriptorSet set{};
    VkBuffer historyParameters{};
    VkDeviceMemory historyMemory{};
    void *historyMapped{};
    VkBuffer statisticsBuffer{};
    VkDeviceMemory statisticsMemory{};
    void *statisticsMapped{};
    uint64_t statisticsSerial{};
    uint32_t width{}, height{};
  };
  void release(Slot &slot);
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineCache cache_{};
  bool profile_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline pipeline_{};
  VkSampler sampler_{};
  std::array<Slot, 3> slots_{};
  std::array<float, 16> previousCamera_{};
  uint64_t previousSerial_{}, previousSceneRevision_{};
  uint32_t previousSlot_{}, steadyFrames_{};
};
} // namespace ovr::detail
