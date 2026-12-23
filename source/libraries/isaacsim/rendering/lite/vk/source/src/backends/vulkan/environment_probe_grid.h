// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <ovr/renderer.h>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Queue-ordered, renderer-owned environment transport. Camera state is not a
// preparation dependency. The owner retires the queue before destruction.
class EnvironmentProbeGrid {
public:
  EnvironmentProbeGrid(VkPhysicalDevice physical, VkDevice device, unsigned axis,
                       bool selective, bool diffuse = true);
  ~EnvironmentProbeGrid();
  EnvironmentProbeGrid(const EnvironmentProbeGrid &) = delete;
  EnvironmentProbeGrid &operator=(const EnvironmentProbeGrid &) = delete;
  std::array<uint32_t, 4> countsFor(const std::array<float, 4> &spacing) const;
  VkDeviceSize bytes() const { return bytes_; }
  VkDescriptorImageInfo sampled() const;
  VkDescriptorImageInfo storage() const;
  VkDescriptorBufferInfo state() const { return {state_.handle, 0, VK_WHOLE_SIZE}; }
  void initialize(VkCommandBuffer command);
  bool compatible(const Lighting &lighting) const;
  void invalidate() { ready_ = false; }
  void record(VkCommandBuffer command, VkPipelineLayout layout,
              const std::array<VkDescriptorSet, 3> &inputs,
              const std::array<uint32_t, 4> &counts, bool full, unsigned slot);
  void submitted(const Lighting &lighting);
  void report(unsigned slot); // Only after this slot's submission fence.

private:
  struct Buffer { VkBuffer handle{}; VkDeviceMemory memory{}; void *mapped{}; VkDeviceSize bytes{}; };
  Buffer allocate(VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped = false);
  void release(Buffer &buffer);
  void destroy();
  void transition(VkCommandBuffer command, VkImageLayout oldLayout,
                  VkImageLayout newLayout, VkPipelineStageFlags2 source,
                  VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
                  VkAccessFlags2 destinationAccess);
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkImage image_{};
  VkDeviceMemory memory_{};
  VkImageView view_{};
  VkSampler sampler_{};
  VkPipeline pipeline_{};
  Buffer state_;
  std::array<Buffer, 3> readback_{};
  std::array<bool, 3> reported_{};
  bool incremental_{}, profile_{}, selective_{}, diffuse_{true};
  uint32_t axis_{};
  VkDeviceSize bytes_{};
  Lighting lighting_{};
  bool ready_{};
};
} // namespace ovr::detail
