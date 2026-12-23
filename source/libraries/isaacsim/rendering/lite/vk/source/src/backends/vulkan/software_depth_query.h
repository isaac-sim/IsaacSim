// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Nearest opaque depth along finite world-relative segments. This private
// compute consumer reuses SoftwareScene's GPU-built object/geometry BVHs;
// inputs and outputs are caller-owned buffers, so the capture scheduler can
// later generate sparse queries and consume results without a CPU round trip.
class SoftwareDepthQuery {
public:
  struct Query {
    std::array<float,4> origin{}; // xyz relative to SoftwareScene origin, w=max t
    std::array<float,4> direction{}; // xyz; point(t)=origin+t*direction
  };
  struct Result {
    uint32_t parameterBits{}; // float t bits; max t when no hit
    uint32_t instancePlusOne{}, firstIndexPlusOne{}, objectPlusOne{};
  };
  static_assert(sizeof(Query)==32 && sizeof(Result)==16);
  SoftwareDepthQuery(VkPhysicalDevice,VkDevice,VkDescriptorSetLayout scene,
                     VkDescriptorSetLayout textures,uint32_t frameCount);
  ~SoftwareDepthQuery();
  SoftwareDepthQuery(const SoftwareDepthQuery&)=delete;
  SoftwareDepthQuery& operator=(const SoftwareDepthQuery&)=delete;
  // The slot must be retired. The caller owns the output dependency for its
  // next consumer (compute, image copy or an explicit diagnostic readback).
  void record(VkCommandBuffer,uint32_t slot,VkDescriptorSet scene,
              VkDescriptorSet textures,VkBuffer queries,VkBuffer results,
              uint32_t count);
private:
  void destroy();
  VkDevice device_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline pipeline_{};
  uint32_t maxGroupsX_{},maxGroupsY_{};
  uint64_t maxRange_{};
  std::vector<VkDescriptorSet> sets_;
};
} // namespace ovr::detail
