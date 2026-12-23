// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <cstdint>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Diagnostic pipeline and frame-slot descriptors only. Lighting layout,
// previous-atlas images/samplers and parameter buffers remain caller-owned.
// update() requires a retired slot; destruction requires all users retired.
class ShadowReuseAudit {
public:
  ShadowReuseAudit(VkDevice device, VkDescriptorSetLayout lighting,
                   VkShaderStageFlags graphicsStages, uint32_t slots = 3);
  ~ShadowReuseAudit();
  ShadowReuseAudit(const ShadowReuseAudit &) = delete;
  ShadowReuseAudit &operator=(const ShadowReuseAudit &) = delete;
  VkPipelineLayout layout() const { return pipelineLayout_; }
  VkPipeline preparePipeline() const { return preparePipeline_; }
  VkDescriptorSet descriptors(unsigned slot) const { return sets_.at(slot); }
  void update(unsigned slot, VkDescriptorImageInfo previousAtlas,
              VkDescriptorBufferInfo parameters);

private:
  void destroy();
  VkDevice device_{};
  VkDescriptorSetLayout descriptorLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline preparePipeline_{};
  std::vector<VkDescriptorSet> sets_;
};
} // namespace ovr::detail
