// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <span>
#include <vector>
#include "lighting/diffuse_probe_schedule.h"
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Private world-surface irradiance cache. Fragment demand feeds next-frame
// GPU work; the host never reads requests to schedule visibility queries.
class DiffuseReceiverCache {
public:
  struct Statistics {
    std::array<uint32_t, 4> config, dispatch, work, demand, health, field,
        maintenance, pages, pageAddress;
  };
  DiffuseReceiverCache(VkPhysicalDevice, VkDevice, VkPipelineLayout,
                       DiffuseReceiverOptions, uint32_t frameCount);
  ~DiffuseReceiverCache();
  DiffuseReceiverCache(const DiffuseReceiverCache &) = delete;
  DiffuseReceiverCache &operator=(const DiffuseReceiverCache &) = delete;
  void bind(VkDescriptorSet);
  void invalidate() { reset_ = true; }
  void prepareImage(VkCommandBuffer);
  void record(VkCommandBuffer, std::span<const VkDescriptorSet>,
              bool currentDependencies);
  void capture(VkCommandBuffer, uint32_t slot);
  void submitted() { reset_ = false; }
  Statistics statistics(uint32_t slot) const;

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
  };
  Buffer allocate(VkDeviceSize, VkBufferUsageFlags, bool mapped = false);
  void createAtlas();
  void release(Buffer &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  DiffuseReceiverOptions options_;
  VkDeviceSize bytes_{};
  Buffer cache_;
  Buffer pages_;
  VkImage atlas_{};
  VkDeviceMemory atlasMemory_{};
  VkImageView atlasView_{};
  VkSampler sampler_{};
  uint32_t columns_{}, atlasWidth_{}, atlasHeight_{};
  std::vector<Buffer> snapshots_;
  bool profile_{}, reset_{true}, imageReady_{};
};
} // namespace ovr::detail
