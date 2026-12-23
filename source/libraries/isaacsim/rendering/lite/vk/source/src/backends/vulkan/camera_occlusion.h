// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <stdexcept>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Current-frame, reverse-Z conservative depth hierarchy. No temporal visibility
// is trusted: callers rasterize real opaque geometry with current transforms.
class CameraOcclusion {
public:
  // Optional capability/allocation failures may fall back to ordinary culling.
  // Other Vulkan failures, including device loss, must remain fatal.
  class Unavailable : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
  };
  static bool supported(VkPhysicalDevice, VkSampleCountFlagBits);
  CameraOcclusion(VkPhysicalDevice, VkDevice,
                  VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT);
  ~CameraOcclusion();
  CameraOcclusion(const CameraOcclusion &) = delete;
  CameraOcclusion &operator=(const CameraOcclusion &) = delete;
  VkDescriptorSetLayout layout() const { return cullLayout_; }
  VkDescriptorSet set() const { return cullSet_; }
  // Extent changes require all prior frame slots to retire.
  void prepare(unsigned slot, uint32_t width, uint32_t height);
  // Retire prior users before releasing incomplete or unused optional targets.
  // Layouts/pipelines stay alive for CameraWork's immutable bindings.
  void releaseTargets();
  // Keep the occluder target separate from final material depth, using the
  // same raster sample count. build() preserves uncovered samples as zero.
  VkImageView beginDepth(VkCommandBuffer);
  void build(VkCommandBuffer, unsigned slot);

private:
  void releaseImage();
  void destroy();
  VkPhysicalDevice physical_;
  VkDevice device_;
  VkSampleCountFlagBits samples_;
  VkDescriptorSetLayout reduceLayout_{}, cullLayout_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline pipeline_{}, multisamplePipeline_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  VkImage depthImage_{};
  VkDeviceMemory depthMemory_{};
  VkImageView depthView_{};
  VkImage image_{};
  VkDeviceMemory memory_{};
  VkImageView view_{};
  std::vector<VkImageView> mips_;
  std::array<std::vector<VkDescriptorSet>, 3> sets_;
  VkDescriptorSet cullSet_{};
  uint32_t width_{}, height_{}, baseWidth_{}, baseHeight_{};
};
} // namespace ovr::detail
