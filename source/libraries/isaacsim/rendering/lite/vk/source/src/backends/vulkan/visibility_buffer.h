// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include "core/extent_resource_cache.h"
#include <array>
#include <memory>
#include <vulkan/vulkan.h>

namespace ovr::detail {
class MultisampleIdentityResolve;
// Shared scene geometry descriptors and optional per-frame identity targets.
// Geometry and instance buffers remain owned by the renderer. Preparation
// requires the corresponding slot fence to be retired.
class VisibilityBuffer {
public:
  // Extra regional readers must correspond to stages enabled on this device.
  VisibilityBuffer(VkPhysicalDevice physical, VkDevice device,
                   bool motion = false, bool regional = false,
                   VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT,
                   VkPipelineCache cache = VK_NULL_HANDLE,
                   VkShaderStageFlags regionalReadStages = 0);
  ~VisibilityBuffer();
  VisibilityBuffer(const VisibilityBuffer &) = delete;
  VisibilityBuffer &operator=(const VisibilityBuffer &) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  VkDescriptorSetLayout emptyLayout() const { return emptyLayout_; }
  void prepare(unsigned slot, uint32_t width, uint32_t height,
               const std::array<VkBuffer, 3> &buffers,
               const std::array<VkDeviceSize, 3> &sizes,
               const std::array<VkBuffer, 2> &motionBuffers = {},
               const std::array<VkDeviceSize, 2> &motionSizes = {},
               const std::array<VkDescriptorBufferInfo, 7> &regional = {});
  // Descriptor-only preparation for forward geometry: no ID target allocation.
  // Geometry is vertices/indices/instances; regional is clusters/references/
  // positions/triangles/requests/selected work/pass data (bindings 6 through
  // 12). All resources and descriptor writes require the slot's retirement.
  void
  prepareGeometry(unsigned slot,
                  const std::array<VkDescriptorBufferInfo, 3> &geometry,
                  const std::array<VkDescriptorBufferInfo, 2> &motion = {},
                  const std::array<VkDescriptorBufferInfo, 7> &regional = {});
  VkImage image(unsigned slot) const {
    return slots_.at(slot).targets.current().image;
  }
  VkImageView view(unsigned slot) const {
    return slots_.at(slot).targets.current().view;
  }
  VkImage rasterImage(unsigned slot) const {
    const auto &target = slots_.at(slot).targets.current();
    return samples_ == VK_SAMPLE_COUNT_1_BIT ? target.image
                                             : target.multisampleImage;
  }
  VkImageView rasterView(unsigned slot) const {
    const auto &target = slots_.at(slot).targets.current();
    return samples_ == VK_SAMPLE_COUNT_1_BIT ? target.view
                                             : target.multisampleView;
  }
  // Inputs must be shader-readable and destination color-attachment writable.
  // Depth is the retained multisample depth; the caller publishes MAX depth.
  void resolveIdentities(VkCommandBuffer cmd, unsigned slot, VkImageView depth,
                         uint32_t width, uint32_t height);
  VkDescriptorSet set(unsigned slot) const { return slots_[slot].set; }

private:
  struct Targets {
    VisibilityBuffer *owner;
    explicit Targets(VisibilityBuffer *owner) : owner(owner) {}
    ~Targets();
    VkDeviceSize allocationBytes{};
    uint64_t bytes() const noexcept { return allocationBytes; }
    VkImage image{};
    VkDeviceMemory memory{};
    VkImageView view{};
    VkImage multisampleImage{};
    VkDeviceMemory multisampleMemory{};
    VkImageView multisampleView{};
  };
  struct Slot {
    // Each slot's fence retires its images before switching or eviction.
    ExtentResourceCache<Targets> targets{(64ull << 20) / 3};
    VkDescriptorSet set{};
  };
  void updateDescriptors(unsigned slot,
                         const std::array<VkDescriptorBufferInfo, 3> &geometry,
                         const std::array<VkDescriptorBufferInfo, 2> &motion,
                         const std::array<VkDescriptorBufferInfo, 7> &regional,
                         const VkDescriptorImageInfo *image,
                         const VkDescriptorImageInfo *multisample = nullptr);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout layout_{}, emptyLayout_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  VkDeviceSize maxBufferRange_{}, bufferAlignment_{};
  bool motion_{}, regional_{};
  VkSampleCountFlagBits samples_{VK_SAMPLE_COUNT_1_BIT};
  std::unique_ptr<MultisampleIdentityResolve> resolve_;
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
