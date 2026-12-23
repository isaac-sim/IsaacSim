// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Publishes the identity paired with reverse-Z MAX depth for per-pixel queries
// and effects. Multisample identities remain authoritative for color/coverage.
// The caller owns image transitions and must retire the slot before recording.
class MultisampleIdentityResolve {
public:
  MultisampleIdentityResolve(VkDevice device, VkPipelineCache cache);
  ~MultisampleIdentityResolve();
  MultisampleIdentityResolve(const MultisampleIdentityResolve &) = delete;
  MultisampleIdentityResolve &
  operator=(const MultisampleIdentityResolve &) = delete;
  void record(VkCommandBuffer cmd, unsigned slot, VkImageView identities,
              VkImageView depth, VkImageView destination, uint32_t width,
              uint32_t height);

private:
  void destroy();
  VkDevice device_{};
  VkDescriptorSetLayout descriptors_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  VkPipelineLayout layout_{};
  VkPipeline pipeline_{};
  std::array<VkDescriptorSet, 3> sets_{};
};
} // namespace ovr::detail
