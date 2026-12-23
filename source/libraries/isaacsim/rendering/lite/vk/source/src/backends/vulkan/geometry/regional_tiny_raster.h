// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_indirect.h"
#include "regional_residency.h"
#include "regional_triangle_profile.h"
#include <memory>

namespace ovr::detail {
// Diagnostic only: two private geometry-depth targets. No material/alpha
// evaluation, no production visibility change, no primitive identity output.
// Device must enable dynamic rendering, drawIndirectCount and firstInstance.
// All inputs/this object must outlive submission; prepare/result require the
// slot's fence. Images are per slot, so another slot may remain outstanding.
class RegionalTinyRaster {
public:
  using Allocation = RegionalResidency::Allocation;
  using Allocate = RegionalResidency::Allocate;
  struct Inputs {
    VkDescriptorBufferInfo arena{}, source{}, instances{}, drawRequests{}, control{},
        specifications{}, commands{}, counts{};
  };
  struct Bin {
    RegionalIndirect::Bin slice;
    uint32_t flags{}; // RegionalTriangleProfile::RasterFlag; coverage is ignored.
  };
  enum Counter : uint32_t {
    SelectedClusters, SelectedTriangles, ComputeClusters, ComputeTriangles,
    HardwareClusters, AmbiguousClusters, InvalidInputs, QueueOverflow,
    PixelWrites, ReferencePixels, HybridPixels, ClearMaskMismatch,
    DepthMismatch, DepthBitMismatch, MaxAbsDepthBits, MaxDepthUlp,
    InvalidBins, CounterCount
  };
  enum Timing : uint32_t { HardwareReference, HybridTotal, Routing, Commands,
                          Resolve, RemainingHardware, Comparison, TimingCount };
  struct Result {
    std::array<uint64_t,CounterCount> counters{};
    std::array<double,TimingCount> milliseconds{};
    bool timingValid{}, valid{}, referenceFirst{};
    float maxAbsDepth{};
  };
  static constexpr uint32_t maxJobs = 4u << 20;
  static constexpr float depthTolerance = 2e-6f;
  // Internal diagnostic memory bound; no renderer setting. A smaller bound
  // also permits a real queue-overflow oracle without millions of test jobs.
  RegionalTinyRaster(VkPhysicalDevice, VkDevice, Allocate, uint32_t jobCapacity=maxJobs);
  ~RegionalTinyRaster();
  RegionalTinyRaster(const RegionalTinyRaster&) = delete;
  RegionalTinyRaster& operator=(const RegionalTinyRaster&) = delete;
  // Optional unsupported/host/device allocation returns false. Invalid inputs
  // or device loss remain errors. Allocation is bounded by maxJobs and4096².
  bool prepare(unsigned slot, const Inputs&, RegionalIndirect::Limits,
               std::span<const Bin>, uint32_t vertexCount, uint32_t positionStrideWords,
               uint32_t width, uint32_t height);
  // Final source masks/commands must already be visible. Runs late after normal
  // rendering/statistics. Includes copy/clear, selected-job compaction, compute,
  // private HW regeneration, resolve and remaining HW in HybridTotal.
  void record(VkCommandBuffer, unsigned slot, const RegionalWork::Camera&);
  Result result(unsigned slot) const;
  // Fence-only independent readback: TRANSFER_SRC usage; record leaves both in
  // DEPTH_STENCIL_READ_ONLY_OPTIMAL. Restore that layout after external copies.
  VkImage referenceDepth(unsigned slot) const;
  VkImage hybridDepth(unsigned slot) const;
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace ovr::detail
