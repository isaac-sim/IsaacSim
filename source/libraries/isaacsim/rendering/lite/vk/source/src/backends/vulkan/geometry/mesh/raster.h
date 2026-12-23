// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "capabilities.h"
#include <array>
#include <span>
namespace ovr::detail {
// Fixed common-material identity pass. Resolve, texture records, coverage and
// geometry publication remain shared with indexed rendering. Own the distinct
// mesh push-constant/layout interface rather than altering every graphics pass.
class RegionalMeshRaster {
public:
  RegionalMeshRaster(VkDevice, VkPipelineCache,
                     std::span<const VkDescriptorSetLayout> prefix,
                     VkSampleCountFlagBits);
  ~RegionalMeshRaster();
  RegionalMeshRaster(const RegionalMeshRaster &) = delete;
  RegionalMeshRaster &operator=(const RegionalMeshRaster &) = delete;
  void prepare(unsigned retiredSlot, VkDescriptorBufferInfo pairs);
  void bind(VkCommandBuffer, unsigned slot,
            std::span<const VkDescriptorSet> prefix, bool coverage) const;
  void draw(VkCommandBuffer, std::span<const float, 16> matrix, uint32_t first,
            uint32_t count, uint32_t vertices, uint32_t rasterControl,
            VkBuffer dispatches, VkDeviceSize offset) const;

private:
  void destroy();
  VkDevice device_{};
  MeshCommands commands_;
  VkDescriptorSetLayout workLayout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout layout_{};
  std::array<VkPipeline, 2> pipelines_{};
  std::array<VkDescriptorSet, 3> sets_{};
};
} // namespace ovr::detail
