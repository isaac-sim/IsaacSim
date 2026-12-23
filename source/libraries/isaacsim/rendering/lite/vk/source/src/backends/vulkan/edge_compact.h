// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <span>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Caller owns retired-slot buffers. Stable GPU filtering into reserved ranges;
// output counts stay on the GPU and feed camera indirect-command generation.
class EdgeCompact {
public:
  explicit EdgeCompact(VkDevice);
  ~EdgeCompact();
  EdgeCompact(const EdgeCompact&)=delete;
  EdgeCompact& operator=(const EdgeCompact&)=delete;
  void prepare(unsigned, const std::array<VkDescriptorBufferInfo,4>&);
  void record(VkCommandBuffer,unsigned,std::span<const std::array<uint32_t,3>>,float,bool);
private:
  void destroy();
  VkDevice device_{};
  VkDescriptorSetLayout setLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  std::array<VkPipeline,4> pipelines_{};
  std::array<VkDescriptorSet,3> sets_{};
};
}
