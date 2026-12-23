// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <vulkan/vulkan.h>
namespace ovr::detail {
class CompactDiffuse {
public:
  // Diffuse irradiance history (see compact_diffuse_history.glsl). The
  // evaluator's irradiance has no visibility term, so history stays valid
  // while `key` (light revision and lighting terms) is unchanged; each reuse
  // is bounded by its distance to the evaluated point.
  struct History {
    bool enabled{};
    std::array<float, 16> viewProjection{}; // Camera-relative.
    std::array<double, 3> eye{};
    uint64_t key{};
    float distance{1}; // Reuse distance in pixel footprints.
  };
  CompactDiffuse(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout,
                 VkDescriptorSetLayout, VkPipelineCache);
  ~CompactDiffuse();
  static bool supported(VkPhysicalDevice, uint32_t, uint32_t) noexcept;
  void prepare(uint32_t, uint32_t);
  void evaluate(VkCommandBuffer, VkDescriptorSet, VkDescriptorSet,
                const History &);
  void draw(VkCommandBuffer, VkDescriptorSet, VkDescriptorSet);
  // The recorded frame was enqueued: its outputs become the next history.
  void submitted() noexcept;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
