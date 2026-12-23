// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include "../geometry/allocation.h"
#include <ovr/detail/motion_keys.h>

namespace ovr::detail {
struct GpuMotionHistory {
  std::shared_ptr<const MotionKeys::Topology> topology;
  GeometryAllocation worlds;
  std::array<float, 16> camera{};
  uint32_t count{};
  void clear() { *this = {}; }
  uint64_t bytes() const { return worlds.buffer.range; }
};

// CPU keys, GPU matrices. Prepare only a retired slot; record after this
// frame's instances become compute-readable. Commit candidate() only after a
// successful queue submission. Slots retain both history generations until
// their own next retirement; a saved view may retain a generation longer.
class GpuMotionPreparation {
public:
  GpuMotionPreparation(VkPhysicalDevice, VkDevice, VkPipelineCache,
                       AllocateGeometry);
  void prepare(unsigned slot, const GpuMotionHistory &,
               std::span<const uint64_t>, const std::array<float, 16> &camera,
               std::array<uint32_t, 4> extentGeometry, uint32_t count,
               bool reset, VkDescriptorBufferInfo instances,
               VkDescriptorBufferInfo output);
  void record(VkCommandBuffer, unsigned slot);
  const GpuMotionHistory &candidate(unsigned slot) const {
    return slots_.at(slot).next;
  }

private:
  struct Parameters {
    std::array<float, 16> current, previous;
    std::array<uint32_t, 4> extentGeometry, counts;
  };
  static_assert(sizeof(Parameters) == 160);
  struct Slot {
    GeometryAllocation parameters;
    std::shared_ptr<const std::vector<uint32_t>> mapping;
    GpuMotionHistory previous, next;
    uint32_t count{};
    bool ready{}, recorded{};
  };
  VkDevice device_;
  AllocateGeometry allocate_;
  ComputeProgram program_;
  std::array<Slot, 3> slots_;
  // A following slot can still read a retired slot's snapshot. Keep a small
  // cross-slot pool so that it becomes reusable after that reader retires.
  std::vector<GeometryAllocation> retired_;
};
} // namespace ovr::detail
