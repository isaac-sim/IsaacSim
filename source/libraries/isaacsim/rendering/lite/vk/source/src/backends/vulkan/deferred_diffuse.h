// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Transient material targets shared by submissions on the ordered graphics
// queue. They are consumed before the next material pass, not retained frame
// output or history. Slot fences protect descriptor/depth binding updates.
class DeferredDiffuse {
public:
  static constexpr std::array<VkFormat,2> formats{
      VK_FORMAT_R16G16B16A16_SFLOAT, VK_FORMAT_R16G16_SNORM};
  static bool supported(VkPhysicalDevice) noexcept;
  // historyDefault enables compact irradiance history (large-scene policy);
  // OVR_DIFFUSE_HISTORY=0/1 overrides it.
  DeferredDiffuse(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout lighting,
                  VkPipelineCache,bool compactLightingSupported,bool historyDefault=false);
  // Camera and lighting identity for irradiance history (see CompactDiffuse).
  struct History {
    std::array<float,16> viewProjection{}; // Camera-relative.
    std::array<double,3> eye{};
    uint64_t key{};
  };
  ~DeferredDiffuse();
  DeferredDiffuse(const DeferredDiffuse&)=delete;
  DeferredDiffuse& operator=(const DeferredDiffuse&)=delete;
  // Pipeline-only preparation owns no frame images or command-buffer work.
  // The first frame rechecks selection against its current extent/light count.
  void preparePipelines(uint32_t width,uint32_t height,uint32_t localLights);
  // Extent changes require completion of prior submissions. Transient material
  // images are retained by extent under a bounded inactive allocation budget.
  void prepare(unsigned slot,uint32_t width,uint32_t height,VkImageView depth,uint32_t localLights);
  void beginMaterials(VkCommandBuffer,VkImageView depth);
  void endMaterials(VkCommandBuffer);
  void evaluate(VkCommandBuffer,unsigned slot,VkDescriptorSet lighting,const History&);
  // Commit layout readiness only after the recorded work is enqueued.
  void submitted() noexcept;
  // Caller transitions depth to sampled read and begins the output rendering
  // scope. Draw evaluates lighting once for each winning opaque pixel.
  void draw(VkCommandBuffer,unsigned slot,VkDescriptorSet lighting);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
