// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Converts RegionalWork's completed selection into one indexed indirect draw
// per compatible render-state bin. Each encoded index names a selected-work
// entry and a cluster-local vertex; consumers recover the source instance from
// that work entry. No visibility/count readback or CPU prefix sums are needed.
// Overflow or malformed geometry disables the entire affected bin and marks
// all its requests for original-geometry fallback (status bit 16).
class RegionalDraw {
public:
  struct Request {
    uint32_t bin{}, firstTriangleWord{}, triangleWordCount{}, firstSourceIndex{};
    // Validated ordinary scene draw, one original instance per request.
    uint32_t originalFirstIndex{}, originalIndexCount{}, instance{},
        sourceIndexCount{};
  };
  static_assert(sizeof(Request) == 32);
  struct Limits {
    uint32_t requests{}, workCapacity{}, bins{}, indexCapacity{};
  };
  enum Binding {
    Clusters,
    TriangleWords,
    Requests,
    SelectionControl,
    SelectedWork,
    Bins,
    Indices,
    Offsets,
    BindingCount
  };
  static constexpr uint32_t binWords = 8, fallbackBit = 16;
  // First five words of each bin are VkDrawIndexedIndirectCommand. Words 5/6
  // contain its requested index count/failure bits; word 7 is the work-offset
  // table base, in words from the Bins descriptor start, or UINT32_MAX when it
  // cannot be addressed through that buffer.
  static std::array<VkDeviceSize, 3> scratchBytes(Limits);
  // Offsets scratch ends with one VkDrawIndexedIndirectCommand per request,
  // in request order. Successful/culled requests have indexCount zero; failed
  // requests draw their entire original range. Group requests by render state
  // to submit contiguous fallback ranges without CPU status/count readback.
  static VkDeviceSize fallbackOffset(Limits limits) {
    return ((VkDeviceSize(limits.workCapacity) + 4) / 5) * 20;
  }
  RegionalDraw(VkPhysicalDevice, VkDevice);
  ~RegionalDraw();
  RegionalDraw(const RegionalDraw &) = delete;
  RegionalDraw &operator=(const RegionalDraw &) = delete;
  // Retired slots only. Storage buffers must not alias writable ranges.
  // SelectionControl/Bins need TRANSFER_DST and INDIRECT usage; Indices needs
  // INDEX usage; Offsets also needs INDIRECT usage for original fallback draws.
  // Keep every bound resource alive through GPU retirement.
  // SelectedWork binds RegionalWork's entire raw+compact buffer, unchanged.
  // For visibility rasterization, put Bins and Offsets in disjoint ranges of
  // the same buffer, Offsets after Bins. Bind their combined range to the
  // raster pass. Separate buffers remain supported for forward-only drawing.
  // Clusters contain published absolute triangle-word offsets; Request bounds
  // restrict each geometry to its own span in the TriangleWords descriptor.
  // SelectionControl is modified: consume fallback flags after record().
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount> &,
               Limits);
  // Must follow RegionalWork on the same queue, or external semaphore/ownership
  // synchronization. Final outputs are visible to index/indirect/shader reads.
  void record(VkCommandBuffer, unsigned slot) const;

private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo control{}, bins{};
    Limits limits{};
    uint32_t offsetBase{UINT32_MAX};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
