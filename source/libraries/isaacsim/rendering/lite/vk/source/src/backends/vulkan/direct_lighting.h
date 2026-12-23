// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Linear direct-light signals, consumed before the next submission overwrites
// them on the same ordered queue. No history or CPU readback. Resize requires
// the renderer's existing device-idle boundary, unlike per-slot resources.
class DirectLighting {
public:
  DirectLighting(VkPhysicalDevice physical, VkDevice device);
  ~DirectLighting();
  DirectLighting(const DirectLighting&)=delete;
  DirectLighting& operator=(const DirectLighting&)=delete;
  VkDescriptorSetLayout layout() const {return layout_;}
  VkDescriptorSet set() const {return set_;}
  VkImageView view(unsigned lobe) const {return images_[lobe].view;}
  void prepare(uint32_t width,uint32_t height);
  void begin(VkCommandBuffer command);
  void ready(VkCommandBuffer command);
  // Minimal shading dynamically skips these samplers, but Vulkan still needs
  // valid bindings/layouts for the shared shader. No light evaluation or clear.
  void ensureReadable(VkCommandBuffer command);
  static constexpr VkFormat format=VK_FORMAT_R16G16B16A16_SFLOAT;
private:
  struct Image {VkImage handle{};VkImageView view{};VkDeviceMemory memory{};};
  void release(Image &image);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkDescriptorSet set_{};
  VkSampler sampler_{};
  std::array<Image,2> images_{};
  uint32_t width_{},height_{};
  bool initialized_{};
};
}
