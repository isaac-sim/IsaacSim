// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../../compute/program.h"
#include <array>
#include <span>
#include <vector>

namespace ovr::detail {
// Converts final RegionalIndirect masks to bounded mesh-only dispatches.
// Indexed command generation MUST run first on every regeneration. This class
// clears indexed counts only for complete mesh bins; failures retain the
// existing indexed cut. It never changes RegionalWork's original-fallback
// flags.
class RegionalMeshWork {
public:
  struct Bin {
    uint32_t firstPair{}, pairCapacity{}, firstDispatch{}, dispatchCapacity{};
  };
  static_assert(sizeof(Bin) == 16);
  struct Limits {
    uint32_t requests{}, bins{}, maskWords{}, pairCapacity{},
        dispatchCapacity{}, indexedCountCapacity{}, maxGroups{};
    bool transformClasses{}, gpuRequestCount{};
  };
  enum Binding {
    Requests,
    Control,
    Specifications,
    MeshBins,
    Statistics,
    Pairs,
    Dispatches,
    IndexedCounts,
    BindingCount
  };
  enum Failure : uint32_t { Overflow = 1, InvalidInput = 2, SourceFailure = 4 };
  static constexpr uint32_t headerWords = 4, binWords = 4;
  // Zero potential disables a bin. Output spans are disjoint; dispatch chunks
  // never exceed maxGroups. A draw's push firstWork is firstPair+j*maxGroups;
  // its workCount is min(maxGroups,pairCapacity-j*maxGroups). Submit one
  // indirect record per chunk, including zero-group chunks, without a count
  // readback.
  static std::vector<Bin> partition(std::span<const uint64_t> potential,
                                    uint32_t capacity, uint32_t maxGroups);
  // Statistics header then (reserved pairs, failure bits, emitted pairs,
  // nonempty dispatches) per bin; Pairs are (instance, global cluster).
  static std::array<VkDeviceSize, 3> scratchBytes(Limits);
  RegionalMeshWork(VkPhysicalDevice, VkDevice);
  // Retired slots only. Bind the exact immutable CPU-generated bin table;
  // request mask spans must be disjoint as produced by RegionalAdmission.
  // Control/Specifications/Requests are the final indexed producer's buffers.
  // Stats and Dispatches need TRANSFER_DST; Control/Dispatches/IndexedCounts
  // INDIRECT; all buffers STORAGE. Writable ranges must not alias any other
  // binding.
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount> &, Limits,
               std::span<const Bin>);
  // Same queue after RegionalIndirect, or externally synchronized. Reusing
  // retained final work means skipping BOTH producers, never rerunning this
  // stage against the indexed counts it already suppressed.
  void record(VkCommandBuffer, unsigned slot) const;

private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {
    VkDescriptorBufferInfo control{}, statistics{}, dispatches{};
    Limits limits{};
    bool ready{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
