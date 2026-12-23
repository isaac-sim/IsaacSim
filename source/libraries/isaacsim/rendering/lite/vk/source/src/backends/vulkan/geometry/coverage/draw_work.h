// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_requests.h"

namespace ovr::detail {
// GPU-only preparation of ready four-plane proxies. The accepted mask belongs
// to this frame/camera, not to persistent scene classification. Source work may
// be suppressed only for accepted candidates, and only by a compatible proxy
// consumer. A ready cache entry alone never authorizes removal of source work.
class CoverageDrawWork {
public:
  struct Limits { uint32_t candidates{}, prototypes{}, instances{}, directions{}, slots{}; };
  // Ascending sortKey is descending positive NDC depth. Identity is request*4
  // + layer, a deterministic tie break independent of atomic reservation order.
  struct Record { uint32_t sortKey{}, identity{}, slot{}, instance{};
    bool operator==(const Record&) const = default; };
  struct Control { VkDrawIndirectCommand draw{}; VkDispatchIndirectCommand sort{}; uint32_t extent{}; };
  static_assert(sizeof(Record) == 16 && sizeof(Control) == 32);
  enum Binding { Candidates, Prototypes, Instances, Directions, Requests,
    Entries, Metadata, Results, Work, Temporary, ControlBuffer, Accepted, BindingCount };
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageDrawWork(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  // All storage ranges must cover bufferBytes. The four outputs must not alias
  // any other range. Control also needs INDIRECT usage. Caller retains all
  // buffers and immutable cache/source snapshots until this slot retires.
  void prepare(unsigned retiredSlot,
      const std::array<VkDescriptorBufferInfo,BindingCount>&, Limits);
  // Record after cache resolve, before source/proxy draws, using the same camera
  // and instance snapshot as request generation. All readiness, compaction,
  // ordering and indirect counts stay on the GPU. No mapping or queue waits.
  void record(VkCommandBuffer, unsigned frame, std::span<const float,16> matrix);
  VkDescriptorBufferInfo sorted(unsigned frame) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Frame {
    std::array<VkDescriptorBufferInfo,BindingCount> buffers{};
    Limits limits{};
    uint32_t capacity{};
    bool ready{};
  };
  std::array<Frame,3> frames_{};
};
} // namespace ovr::detail
