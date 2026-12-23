// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <span>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Private reduced-resolution GI gathering. The shared output is consumed on
// the ordered renderer queue; per-slot camera and diagnostics obey slot fences.
class DiffuseReceiverResolve {
public:
  DiffuseReceiverResolve(VkPhysicalDevice, VkDevice, VkPipelineLayout,
                         uint32_t stride, uint32_t frameCount);
  ~DiffuseReceiverResolve();
  DiffuseReceiverResolve(const DiffuseReceiverResolve &) = delete;
  DiffuseReceiverResolve &operator=(const DiffuseReceiverResolve &) = delete;
  void prepare(uint32_t slot, VkDescriptorSet lighting, uint32_t width,
               uint32_t height, const std::array<float, 16> &camera,
               uint32_t vertices, bool split, bool active);
  void prepareImages(VkCommandBuffer);
  void record(VkCommandBuffer, std::span<const VkDescriptorSet> inputs);
  void capture(VkCommandBuffer, uint32_t slot);
  std::array<uint32_t, 4> statistics(uint32_t slot) const;

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  struct Slot {
    Buffer camera, snapshot;
  };
  struct Image {
    VkImage handle{};
    VkDeviceMemory memory{};
    VkImageView view{};
  };
  Buffer allocate(VkDeviceSize, VkBufferUsageFlags, bool mapped = false);
  void release(Buffer &);
  Image allocateImage(VkFormat, uint32_t, uint32_t);
  void release(Image &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  Buffer output_;
  std::array<Image, 2> images_{};
  std::array<VkSampler, 2> samplers_{};
  std::vector<Slot> slots_;
  uint32_t stride_{}, width_{}, height_{};
  bool profile_{}, imagesReady_{};
};
} // namespace ovr::detail
