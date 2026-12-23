// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_requests.h"
#include "moment_table.h"
#include <ovr/geometry_coverage.h>

namespace ovr::detail {
// A complete source/aggregate cut, chosen before this frame's preparation.
// Ready ancestors terminate traversal. Missing views request bounded preparation
// while source ranges remain selected; later publication cannot alter this cut.
class CoverageHierarchyWork {
public:
  // Priority caps the per-instance preparation benefit (UINT_MAX-priority).
  // Within that cap, larger source ranges are prepared before smaller ones.
  // Bypass leaves the ordinary renderer responsible for this source. It may
  // have no published hierarchy at all; neither selection nor recovery may
  // dereference its root. SourceOnly retains the existing exact-cut behavior.
  enum CandidateMode : uint32_t { SourceOnly=0, Enabled=1, Bypass=2 };
  struct Candidate { uint32_t instance{}, root{}, priority{}, enabled{Enabled}; };
  struct alignas(16) Cut {
    // Candidate, hierarchy node, kind (Source/Aggregate), reserved.
    std::array<uint32_t,4> identity{}, views{};
    std::array<float,4> weights{};
    // Area-weighted material/depth/normal moments, copied before this frame's
    // publication. Never look a selected value up again in the mutable table.
    // Source cuts do not initialize/use this payload.
    std::array<std::array<float,4>,7> moments{};
  };
  enum Kind : uint32_t { Source, Aggregate };
  enum Flag : uint32_t { CutOverflow=1, RequestOverflow=2, FrontierOverflow=4 };
  // State: bounded cut count, bounded request count, flags, complete candidates.
  // Overflow is local to its candidate. Outcomes is authoritative: a cut may
  // suppress source work only when its candidate completed selection. Missing
  // views retain ordinary LOD, even if preparation finishes later this frame.
  struct Limits { uint32_t candidates{}, nodes{}, instances{}, directions{}, records{}, cuts{}, requests{}, ways{}, epoch{}; };
  struct Camera : CoverageViewRequests::Camera { float maxNodePixels{4}; };
  enum Binding { Candidates, Nodes, Instances, Directions, Ranges, Resident,
                 Cuts, Requests, State, Usage, Outcomes, BindingCount };
  static_assert(sizeof(Candidate)==16 && sizeof(Cut)==160);
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageHierarchyWork(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Caller publishes immutable, validated spatial trees (geometry_coverage),
  // candidate identities and finite unit directions. Nodes use global index and
  // escape offsets; each node is also its capture prototype / moment-range ID.
  // Trees have <=32 levels and <=8 children. Read-only buffers may alias.
  // All outputs must be disjoint STORAGE|TRANSFER_DST buffers, with three
  // retired descriptor slots. Instance storage uses the normal packed ABI.
  // Sparse Usage belongs to the residency owner, not the retired work slot.
  // Selection marks recency and copies every accepted blend into its cut before
  // publication. The resulting work uses no mutable-table references.
  void prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  // Inside CoverageResidency::recordMoments' request callback, after new-table
  // reset and before capture. No host counts, queue wait or CPU world reads.
  // Camera projection is perspective; invalid/near-plane geometry retains source.
  void record(VkCommandBuffer,unsigned frame,const Camera&);
private:
  struct Frame {
    std::array<VkDescriptorBufferInfo,BindingCount> buffers{};
    Limits limits{};bool ready{};
  };
  VkDevice device_{};ComputeProgram program_;
  std::array<Frame,3> frames_{};
};
} // namespace ovr::detail
