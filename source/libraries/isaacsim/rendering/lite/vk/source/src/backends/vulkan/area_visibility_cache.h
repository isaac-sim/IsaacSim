// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <span>
#include <vulkan/vulkan.h>

namespace ovr::detail {
struct AreaVisibilityOptions {
  uint32_t entries{262144};
  uint32_t freshConnectionsPerFrame{16384};
  uint32_t samplesPerUpdate{16};
  uint32_t samplesPerPatch{64};
  float patchSize{.25f};
  bool profile{false};
  float maxVisibilityUncertainty{0};
  bool currentDemand{true}; // Private comparison control; normal retained path.
  bool packetTraversal{true}; // Capability-gated compute subgroup votes.
};
struct AreaVisibilitySurface {
  VkDescriptorSet descriptors{};
  std::array<float,16> camera;
  uint32_t vertexCount{},width{},height{};
  bool splitVertices{};
};
// Validate retained history, request current visible triangle patches, then
// sample compact fresh work before shading. No queue wait/readback is needed.
class AreaVisibilityCache {
public:
  AreaVisibilityCache(VkPhysicalDevice, VkDevice, VkPipelineLayout,
                      AreaVisibilityOptions, uint32_t frameCount,
                      std::span<const VkDescriptorSetLayout> layouts);
  ~AreaVisibilityCache();
  AreaVisibilityCache(const AreaVisibilityCache &) = delete;
  AreaVisibilityCache &operator=(const AreaVisibilityCache &) = delete;
  void bind(uint32_t slot, VkDescriptorSet lighting);
  void invalidate();
  void prepare(uint32_t slot, uint32_t objects, uint32_t instances,
               uint32_t lights, uint64_t membershipGeneration,
               uint32_t updateBudget = 0, float visibilityUncertainty = -1);
  void record(VkCommandBuffer, uint32_t slot,
              std::span<const VkDescriptorSet> sets,
              const AreaVisibilitySurface &surface);
  void capture(VkCommandBuffer, uint32_t slot);
  void submitted();
  std::array<uint32_t, 16> statistics(uint32_t slot) const;
  // Fresh patches, rejected/preserved/examined retained connections, grants.
  std::array<uint32_t, 5> connectionStatistics(uint32_t slot) const;
  // Full-source intervals, UV candidates, rejected pairs, refined connections,
  // and connections certified occluded by an unchanged blocking instance.
  // Last counter is light/receiver stencils accepted with bounded visibility.
  std::array<uint32_t, 6> revalidationStatistics(uint32_t slot) const;
  // Newly allocated nodes, compact fresh requests, unpublished/exhausted lookups.
  std::array<uint32_t,3> demandStatistics(uint32_t slot) const;
  std::array<uint64_t, 9> stageTimestamps(uint32_t slot) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
