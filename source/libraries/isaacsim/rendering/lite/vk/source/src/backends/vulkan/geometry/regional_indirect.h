// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_draw.h"
#include <memory>
#include <span>
#include <vector>
namespace ovr::detail {
// Compacts adjacent selected clusters into ordinary indexed draws against
// immutable source-index pages. CPU-known bin slices make indirect count
// offsets stable. A failed bin suppresses all its commands and retains ordinary
// camera culling.
class RegionalIndirect {
public:
  struct Bin {
    uint32_t first{}, capacity{}, firstCount{}, countCount{};
  };
  struct Limits {
    uint32_t requests{}, workCapacity{}, bins{}, commands{}, counts{},
        maxDraws{}, maskWords{};
    bool transformClasses{};
    bool selectionMasks{};
    bool gpuRequestCount{};
  };
  // GPU admission compacts requests without compacting the retained material/
  // raster-state bin inventory. That inventory is bounded by source candidates,
  // not by the (possibly much smaller) active request allocation.
  static constexpr uint32_t maxSourceRecords = 1u << 20;
  enum Binding {
    Clusters,
    Requests,
    Control,
    Work,
    Specifications,
    Statistics,
    Commands,
    Counts,
    BindingCount
  };
  // Specifications contains bins followed by one uvec4 per request:
  // first cluster, cluster count, selection-mask word offset, bin variants.
  // Classified mode requires variants=1 (no culling) or3 (normal, reflected,
  // uncertain). Request.bin is the first variant; legacy ignores variants.
  // Statistics: requested commands, failure flags, emitted commands, indices.
  // Mask mode reads the request masks from Control after status/class planes;
  // Work is unused and Statistics contains only the per-bin words. Header
  // counters report all selected mask bits, then successful traversal bits,
  // before any command-bin failure. No selected-pair capacity limits this mode.
  // GPU-count mode requires masks and uses RegionalWork's header[14] count and
  // header[8..10] indirect request dispatch. requests still fixes plane offsets
  // and buffer capacities; the producer must publish both header fields before
  // record(), including a zero dispatch when no requests were admitted.
  static constexpr uint32_t binWords = 4;
  static std::vector<Bin> partition(std::span<const uint64_t> potential,
                                    uint32_t capacity, uint32_t maxDraws);
  static std::array<VkDeviceSize, 3> scratchBytes(Limits);
  RegionalIndirect(VkPhysicalDevice, VkDevice);
  // Specifications must be the partition output followed by disjoint, bounded
  // request mask spans. The renderer retains these immutable CPU-built records.
  void prepare(unsigned,
               const std::array<VkDescriptorBufferInfo, BindingCount> &, Limits,
               uint32_t arenaIndices);
  // Post-occlusion regeneration retains first-selection counters and all
  // pre-seed failures. Original-only seed depth permits later new failures to
  // fall back to originals that did not supply that depth.
  void record(VkCommandBuffer, unsigned, bool preserveSelectionCounts = false) const;

private:
  VkDevice device_{};
  VkPhysicalDevice physical_{};
  ComputeProgram program_;
  std::unique_ptr<ComputeProgram> maskProgram_;
  struct Slot {
    VkDescriptorBufferInfo control{}, statistics{};
    Limits limits{};
    uint32_t arenaIndices{};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
