// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <span>
#include <stdexcept>
#include <vector>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Shared Vulkan ownership for storage-buffer compute kernels. Regional work defaults
// to eight bindings; scene transforms use fewer. Three retired descriptor slots.
class ComputeProgram {
public:
  class Unavailable : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
  };
  static constexpr uint32_t bindingCount = 8;
  ComputeProgram(VkPhysicalDevice, VkDevice, std::span<const uint32_t> code,
                 uint32_t phases, uint32_t pushBytes,
                 uint32_t storageBindings = bindingCount,
                 VkPipelineCache pipelineCache = VK_NULL_HANDLE,
                 VkDescriptorSetLayout additionalLayout = VK_NULL_HANDLE);
  ~ComputeProgram();
  ComputeProgram(const ComputeProgram &) = delete;
  ComputeProgram &operator=(const ComputeProgram &) = delete;
  VkPhysicalDeviceLimits limits{};
  VkPipelineLayout layout{};
  std::vector<VkPipeline> pipelines;
  std::array<VkDescriptorSet, 3> sets{};

private:
  void destroy();
  VkDevice device_{};
  VkDescriptorSetLayout descriptors_{};
  VkDescriptorPool pool_{};
};
} // namespace ovr::detail
