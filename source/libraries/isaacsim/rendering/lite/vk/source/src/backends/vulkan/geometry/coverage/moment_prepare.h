// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "capture.h"

namespace ovr::detail {
// Compact aggregate inputs from the ordinary material capture. No texture
// coordinates, material expressions, lighting or instance transforms are baked
// into this stage. Capture jobs and all reduction counts remain GPU-owned.
class CoverageMomentPreparation {
public:
  static constexpr uint32_t partialCount = 256, vectors = 7;
  struct alignas(16) Record {
    CoverageViewCache::Key key;
    uint32_t generation{}, state{}, samples{}, reserved{};
    // Center-relative prototype position and projected area in prototype units.
    std::array<float, 4> positionArea{};
    // Position covariance: xx/xy/xz and yy/yz/zz; w is zero.
    std::array<float, 4> covariance0{}, covariance1{};
    // Linear base color, then the first and second moments of capture-facing
    // geometric normals: xyz; xx/xy/xz; yy/yz/zz. Do not normalize the mean
    // normal before filtering. These moments do not encode color/normal
    // correlation or a complete distribution for arbitrary lighting.
    std::array<float, 4> albedo{}, normal{}, normalSecond0{}, normalSecond1{};
  };
  static_assert(sizeof(Record) == 144);
  enum Binding { Jobs, Entries, Views, CaptureStatus, Partials, Records, BindingCount };
  struct Limits { uint32_t budget{}, slots{}; };
  static std::array<VkDeviceSize, BindingCount> bufferBytes(Limits);
  CoverageMomentPreparation(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  ~CoverageMomentPreparation();
  CoverageMomentPreparation(const CoverageMomentPreparation&) = delete;
  // Retired descriptor slot only. Buffers are disjoint STORAGE ranges; work is
  // the same cache transaction's INDIRECT scratch. Images are disjoint sampled
  // 512² arrays, with at least budget layers: D32 depth and RGBA16F albedo/normal.
  // They stay in their supplied readable layouts. Caller owns resources and
  // retirement. Views/status must come from CoverageCapture::DiffuseSurface.
  void prepare(unsigned frame, const std::array<VkDescriptorBufferInfo, BindingCount>&,
               VkDescriptorBufferInfo work, const std::array<VkDescriptorImageInfo, 3>&,
               Limits);
  // After capture, before cache resolution, on the same queue. A record is per
  // scheduled JOB, not resident slot; inactive output is untouched. Success
  // requires matching key/generation and valid winning surface samples. Empty
  // successful captures have zero samples and moments. Publication/consumption
  // must check state and ownership; this stage does not publish cache entries.
  void record(VkCommandBuffer, unsigned frame);
private:
  struct Frame { VkDescriptorBufferInfo work{}; Limits limits{}; bool ready{}; };
  VkDevice device_{};
  VkDescriptorSetLayout images_{};
  VkDescriptorPool pool_{};
  std::array<VkDescriptorSet, 3> sets_{};
  std::array<Frame, 3> frames_{};
  std::unique_ptr<ComputeProgram> program_;
  void destroy();
};
} // namespace ovr::detail
