// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_work.h"

namespace ovr::detail {
// Filters an already selected cut against current-frame ORIGINAL-only seed
// depth. It never changes request status or adds a selected bit. Input and
// descriptors remain owned by the retired frame slot; no extra geometry,
// command or mask allocation is needed.
class RegionalOcclusion {
public:
  struct Limits {
    uint32_t requests{}, maskWords{}, specificationFirst{};
    bool transformClasses{};
    // requests is capacity; RegionalWork header[14] and [8..10] supply the
    // actual count and bounded indirect dispatch from GPU request admission.
    bool gpuRequestCount{};
  };
  enum Binding { Clusters, Requests, Instances, Control, Specifications, BindingCount };
  static constexpr uint32_t testedWord = 11, occludedWord = 12, activeWord = 13;
  static bool supported(VkPhysicalDevice);
  RegionalOcclusion(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout hierarchyLayout);
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount>&, Limits);
  void record(VkCommandBuffer, unsigned slot, const RegionalWork::Camera&,
              VkDescriptorSet hierarchy) const;

private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo control{};
    Limits limits{};
    bool ready{};
  };
  std::array<Slot, 3> slots_;
};
} // namespace ovr::detail
