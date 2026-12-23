// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Internal GPU pass, recorded by the frame owner. Inputs must be the same
// completed visibility pass: RG32_UINT (first triangle index, instance index)
// and sampled device depth. UINT_MAX primitive marks background. Eligibility
// filters visible instances; it does not make occluders transparent to picking.
class SelectionQuery {
public:
  struct Hit {
    std::array<uint32_t, 4>
        identity;                  // instance, triangle first index, pixel x/y
    std::array<float, 4> position; // world xyz, device depth
  };
  struct Rectangle {
    uint32_t x{}, y{}, width{}, height{};
  };
  SelectionQuery(VkDevice, uint32_t maxGroupsX, uint32_t maxGroupsY);
  ~SelectionQuery();
  SelectionQuery(const SelectionQuery &) = delete;
  SelectionQuery &operator=(const SelectionQuery &) = delete;
  VkDescriptorSetLayout layout() const { return layout_; }
  // Bindings: sampled IDs, sampled depth, eligibility uint[instances], scratch
  // uint[instances], result {uint[4] header; Hit[capacity]}. Header contains
  // total hits and overflow count. Read at most min(total, capacity) records. A
  // query resets its own scratch/header. Even empty rectangles produce an empty
  // result. Input image layouts and producer barriers belong to the frame
  // owner. The owner must fence slot reuse/readback; no queue submission or CPU
  // wait occurs.
  void record(VkCommandBuffer, VkDescriptorSet, VkExtent2D, Rectangle,
              uint32_t instances, uint32_t capacity,
              const std::array<float, 16> &inverseViewProjection) const;
  static VkDeviceSize resultBytes(uint32_t capacity) {
    return 16 + VkDeviceSize(capacity) * sizeof(Hit);
  }

private:
  VkDevice device_{};
  uint32_t maxGroupsX_{}, maxGroupsY_{};
  VkDescriptorSetLayout layout_{};
  VkPipelineLayout pipelineLayout_{};
  VkPipeline pipeline_{};
  void destroy();
};
static_assert(sizeof(SelectionQuery::Hit) == 32);
} // namespace ovr::detail
