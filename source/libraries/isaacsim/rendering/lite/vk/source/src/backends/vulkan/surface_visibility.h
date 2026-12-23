// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>
#include "../../shaders/environment_traversal_layout.h"

namespace ovr::detail {
// Frame-local RGB visibility ratios and material guides. No history or baking.
// Slot preparation/inspection requires its normal renderer fence to be retired.
class SurfaceVisibility {
public:
  struct Statistics {
    uint64_t pixels{}, lit{};
    uint64_t queueEntries{}, queueInvocations{};
    std::array<uint64_t, 3> needed{}, reused{};
    std::array<uint64_t, 3> historyAccepted{};
    std::array<std::array<uint64_t, OVR_ENVIRONMENT_TRAVERSAL_COUNTERS>,
               OVR_ENVIRONMENT_TRAVERSAL_STAGES> traversal{};
  };
  SurfaceVisibility(VkPhysicalDevice physical, VkDevice device, unsigned stride,
                    bool profile, bool queued = false, bool prepared = false);
  ~SurfaceVisibility();
  SurfaceVisibility(const SurfaceVisibility &) = delete;
  SurfaceVisibility &operator=(const SurfaceVisibility &) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  VkDescriptorSet set(unsigned slot) const { return slots_[slot].set; }
  VkImage image(unsigned slot, unsigned signal) const {
    return slots_[slot].images[signal].handle;
  }
  VkImageView view(unsigned slot, unsigned signal) const {
    return slots_[slot].images[signal].view;
  }
  VkExtent2D extent(unsigned slot) const { return slots_[slot].extent; }
  void prepare(unsigned slot, uint32_t width, uint32_t height);
  void beginProfile(VkCommandBuffer command, unsigned slot) const;
  void endProfile(VkCommandBuffer command, unsigned slot) const;
  VkBuffer queue(unsigned slot) const { return slots_[slot].queue.handle; }
  VkBuffer resolved(unsigned slot) const { return slots_[slot].resolved.handle; }
  VkBuffer materials(unsigned slot) const { return slots_[slot].materials.handle; }
  void beginQueue(VkCommandBuffer command, unsigned slot) const;
  void classified(VkCommandBuffer command) const;
  void dispatchReady(VkCommandBuffer command) const;
  void evaluationComplete(VkCommandBuffer command) const;
  void materialHeader(VkCommandBuffer command, unsigned slot,
                      const float *camera, uint32_t vertexCount,
                      bool split) const;
  void materialsReady(VkCommandBuffer command) const;
  Statistics statistics(unsigned slot) const;

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
  };
  Buffer gpuBuffer(VkDeviceSize size, VkBufferUsageFlags usage) const;
  struct Image {
    VkImage handle{};
    VkImageView view{};
    VkDeviceMemory memory{};
  };
  struct Slot {
    std::array<Image, 4> images{};
    VkBuffer flags{};
    VkDeviceMemory flagsMemory{};
    VkBuffer readback{};
    VkDeviceMemory readbackMemory{};
    void *mapped{};
    VkExtent2D extent{};
    uint32_t width{}, height{};
    Buffer queue, resolved, materials;
    VkDescriptorSet set{};
  };
  void release(Slot &slot);
  void destroy();
  VkDeviceSize profileBytes(uint32_t width, uint32_t height) const {
    return (VkDeviceSize(width) * height +
            (prepared_ && queued_ ? OVR_ENVIRONMENT_TRAVERSAL_WORDS : 0u)) *
           sizeof(uint32_t);
  }
  uint32_t memoryType(uint32_t bits, VkMemoryPropertyFlags flags,
                      VkMemoryPropertyFlags preferred = 0) const;
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  unsigned stride_{};
  bool profile_{};
  bool queued_{};
  bool prepared_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
