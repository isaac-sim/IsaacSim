// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "core/extent_resource_cache.h"
#include <array>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Linear surface radiance, before exposure, display transfer and haze. These
// images belong to retired frame slots, not to the externally retained RGBA8
// result. The caller retires a slot before prepare/reuse and drains the device
// before destruction. Background RGB is zero; depth identifies missing
// surfaces.
class HdrSceneColor {
public:
  HdrSceneColor(VkPhysicalDevice, VkDevice, VkSampleCountFlagBits,
                bool storage);
  ~HdrSceneColor();
  HdrSceneColor(const HdrSceneColor &) = delete;
  HdrSceneColor &operator=(const HdrSceneColor &) = delete;
  static constexpr VkFormat format = VK_FORMAT_R16G16B16A16_SFLOAT;
  void prepare(unsigned slot, uint32_t width, uint32_t height);
  VkImage image(unsigned slot) const {
    return slots_.at(slot).current().resolved.handle;
  }
  VkImageView view(unsigned slot) const {
    return slots_.at(slot).current().resolved.view;
  }
  VkRenderingAttachmentInfo attachment(unsigned slot) const;
  void begin(VkCommandBuffer, unsigned slot);
  void ready(VkCommandBuffer, unsigned slot);
  // Resume linear transparent blending after opaque consumers/display.
  void resume(VkCommandBuffer, unsigned slot);
  // Diagnostic synchronous readback only. The caller validates the frame token
  // and waits for its completion. No host storage/copy is used during
  // rendering.
  // An optional completed composition image has the same extent/format and
  // sampled layout, and is retained by the caller through this readback.
  std::vector<std::array<float, 4>> read(unsigned slot, VkQueue, VkCommandPool,
                                        VkImage composed = VK_NULL_HANDLE);

private:
  struct Image {
    VkImage handle{};
    VkDeviceMemory memory{};
    VkImageView view{};
    VkDeviceSize allocationBytes{};
  };
  struct Slot {
    HdrSceneColor *owner;
    explicit Slot(HdrSceneColor *owner) : owner(owner) {}
    ~Slot();
    uint64_t bytes() const noexcept {
      return resolved.allocationBytes + multisample.allocationBytes;
    }
    Image resolved, multisample;
    uint32_t width{}, height{};
    bool initialized{};
  };
  Image allocate(uint32_t, uint32_t, VkSampleCountFlagBits, VkImageUsageFlags);
  uint32_t memoryType(uint32_t, VkMemoryPropertyFlags) const;
  void release(Image &);
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkSampleCountFlagBits samples_{};
  bool storage_{};
  VkExtent3D maximumExtent_{};
  // Each cache contains only resources retired by its corresponding fence.
  // The three inactive budgets sum to at most 64 MiB.
  std::array<ExtentResourceCache<Slot>, 3> slots_{
      ExtentResourceCache<Slot>{(64ull << 20) / 3},
      ExtentResourceCache<Slot>{(64ull << 20) / 3},
      ExtentResourceCache<Slot>{(64ull << 20) / 3}};
};
} // namespace ovr::detail
