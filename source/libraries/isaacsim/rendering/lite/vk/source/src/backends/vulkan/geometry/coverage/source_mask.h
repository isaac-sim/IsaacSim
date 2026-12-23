// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../regional_admission.h"

namespace ovr::detail {
// Joins per-camera proxy acceptance with regional admission, entirely on the
// GPU. Neither cache readiness alone nor a previous camera's acceptance can
// remove source work. The accepted buffer must come from this frame's
// CoverageDrawWork or CoverageFootprintWork, with every replacement consumer
// prepared. FootprintWork must finish recovery before publishing acceptance.
class CoverageSourceMask {
public:
  // Bind the complete admission scratch buffer: its flags begin at word16,
  // which need not satisfy the device's storage-descriptor offset alignment.
  struct Limits {
    uint32_t sources{}, regional{}, regionalFlagsFirst{};
    uint32_t requests{}, requestSourcesFirst{};
    // Hierarchy candidates use 16-byte records; their Enabled mode remains
    // excluded from retained seeds even while directional records are missing.
    bool hierarchyCandidates{};
  };
  enum Binding { Accepted, RegionalMap, Candidates, RegionalFlags,
                 MaskedCandidates, SourceFlags, ViewRequests, SelectionControl, BindingCount };
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  // Publication-time check, not a per-frame scan. The original -> regional
  // map must cover each regional candidate exactly once; UINT32_MAX denotes
  // an original with no regional replacement. RegionalPlan owns this mapping.
  static void validateMapping(std::span<const uint32_t>, uint32_t regional);
  CoverageSourceMask(VkPhysicalDevice, VkDevice, VkPipelineCache = VK_NULL_HANDLE);
  // Retired slots only. All bindings need STORAGE; SourceFlags additionally
  // needs TRANSFER_SRC for CameraWork. Both outputs must be disjoint from all
  // other ranges. Immutable mapping/source buffers live through retirement.
  void prepare(unsigned slot,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  // After proxy acceptance, before regional admission. Writes a private copy
  // of the candidate table, suppressing accepted sources before any request,
  // hierarchy traversal, mesh/indexed commands or source seed can be emitted.
  void recordRegional(VkCommandBuffer,unsigned slot) const;
  // After regional seed exclusion or final status publication, before each
  // corresponding CameraWork cull. Zero removes the original, nonzero retains
  // it. Absent regional work and unaccepted proxies always retain originals.
  void recordFlags(VkCommandBuffer,unsigned slot) const;
  // Conservative seed for a selection that may outlive current acceptance:
  // exclude every eligible proxy request, including currently missing views.
  void recordSeedFlags(VkCommandBuffer,unsigned slot) const;
  // After restoring an unmasked regional selection, suppress accepted requests
  // in its mutable status prefix. Cluster masks and the saved prefix stay intact.
  void recordSelection(VkCommandBuffer,unsigned slot) const;
private:
  void record(VkCommandBuffer,unsigned slot,unsigned phase) const;
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot { Limits limits{}; bool ready{}; };
  std::array<Slot,3> slots_{};
};
} // namespace ovr::detail
