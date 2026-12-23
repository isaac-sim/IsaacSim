// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "draw_work.h"
#include "../allocation.h"
#include <memory>

namespace ovr::detail {
// Experimental unshadowed rectangle irradiance field. Bounds come from the
// selected GPU proxy planes; punctual lights stay exact. Each retired frame
// slot owns its image and bindings. No CPU geometry reads or queue waits.
class CoverageLighting {
public:
  static constexpr uint32_t maxLights=256, width=32, height=16, depth=16;
  enum Binding { Work, Prototypes, Instances, Directions, Requests, Metadata,
    Control, Accepted, Lights, Field, BindingCount };
  struct State {
    std::array<uint32_t,4> dispatch{}, minimum{}, maximum{}, status{};
    std::array<float,4> originScale{}, extent{};
    std::array<uint32_t,maxLights> exact{}, rectangles{};
  };
  static_assert(sizeof(State)==96+maxLights*8);
  CoverageLighting(VkPhysicalDevice,VkDevice,VkPipelineCache,AllocateGeometry);
  ~CoverageLighting();
  // First nine bindings are frame-owned; Field is allocated internally.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,Field>&,
               CoverageDrawWork::Limits,uint32_t lightCount);
  // Must follow draw work and precede source masking. Invalid preparation
  // clears proxy acceptance and draw count on GPU, restoring complete sources.
  void record(VkCommandBuffer,unsigned);
  void submitted(unsigned);
  void abort(unsigned);
  void retire(unsigned);
  VkDescriptorImageInfo image(unsigned) const;
  VkDescriptorBufferInfo state(unsigned) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
