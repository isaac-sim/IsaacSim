// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace ovr::detail {
// Relaxed raster arithmetic. This primitive does not implement the strict
// CPU-double construction/error contract; callers retain that separate path.
// Native Float32/Half input, FP32 affine composition, no Float64/Int64/CUDA.
class PackedPoseTransforms {
public:
  static constexpr uint32_t absent=UINT32_MAX;
  enum Orientation : uint32_t { None=0,Half=1,Float=2 };
  // Word offsets address PackedWords. Rows occupy contiguous xyz or xyzw
  // arrays; half xyzw occupies two words, low half first. None ignores q offset.
  // Empty sources are legal metadata but cannot receive a nonempty dispatch.
  struct Source {
    uint32_t positionWord{},scaleWord{absent},orientationWord{absent},orientation{None};
    uint32_t firstRow{},rowCount{},reserved0{},reserved1{};
  };
  struct alignas(16) Row {
    // Rejected rows remain distinct from uninitialized/structurally invalid
    // records, including when a later parent edit reuses the prepared source.
    std::array<float,3> position{};uint32_t valid{};
    std::array<float,3> scale{};uint32_t flags{};
    std::array<float,4> quaternion{};
  };
  struct Placement { uint32_t row{},prototype{},parent{},reserved{}; };
  using Matrix=std::array<float,16>; // CPU row-major row-vector affine matrix.
  enum Binding { PackedWords,Sources,Rows,Placements,Matrices,Worlds,Classes,Status,BindingCount };
  enum Class : uint32_t { Valid=1,Collapsed=2,Reversed=4,UncertainWinding=8 };
  enum RowState : uint32_t { Uninitialized=0,Ready=1,Rejected=2 };
  enum Failure : uint32_t { InvalidSource=1,InvalidPayload=2,InvalidBinding=4,InvalidMatrix=8,ArithmeticOverflow=16 };
  struct Diagnostics {
    uint32_t reasonFlags{},invalidRows{},invalidPlacements{},overflowPlacements{};
  };
  struct Counts { uint32_t words{},sources{},rows{},placements{},prototypes{},parents{}; };
  struct Range { uint32_t first{},count{}; };
  // first/count are GLOBAL row IDs, source identifies their descriptor. This
  // makes output ownership disjoint even if malformed descriptors overlap.
  struct SourceRange { uint32_t first{},count{},source{}; };
  static bool supported(VkPhysicalDevice);
  PackedPoseTransforms(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Exact used descriptor ranges; Status may contain >=sizeof(Diagnostics)
  // bytes. Matrices hold
  // prototypes first, then parents. Native memcpy transport assumes little
  // endian; other hosts must explicitly pack the declared words. All buffers
  // remain caller-owned; only a retired one of the three slots may be prepared.
  // Writable descriptors may not alias any other descriptor.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,Counts);
  // Sorted disjoint ranges in each output space. Normalization and expansion
  // are independent: parent/prototype-only updates pass no SourceRanges.
  // Input/source rows must be initialized before any placement references them.
  // The caller schedules every placement affected by changed rows/matrices
  // before consumption; a row-only dispatch is an intermediate preparation.
  // Each call with work clears Status; no-work calls preserve it. Invalid row
  // preparation writes Rejected for numerical data or Uninitialized for a
  // structural failure. Invalid expansion writes Classes=0 and leaves
  // its world untouched. Valid rows/placements in the batch may still publish.
  // Every downstream consumer MUST gate on Valid; stale world bytes are never
  // authoritative after failure. Late status reads are diagnostics, not repair.
  // Raw sources may define numerical failures as nonrenderable rows; validated
  // sources must treat them as violated preflight guarantees. Structural
  // descriptor/binding/matrix errors are always fatal. Counts describe only
  // evaluations in this dispatch, not all retained invalid instances.
  bool record(VkCommandBuffer,unsigned,std::span<const SourceRange>,std::span<const Range>) const;
private:
  VkDevice device_{};
  ComputeProgram program_;
  struct Slot {VkDescriptorBufferInfo status{};Counts counts{};bool ready{};};
  std::array<Slot,3> slots_{};
};
static_assert(sizeof(PackedPoseTransforms::Source)==32 && sizeof(PackedPoseTransforms::Row)==48 &&
              offsetof(PackedPoseTransforms::Row,valid)==12 && offsetof(PackedPoseTransforms::Row,flags)==28 &&
              sizeof(PackedPoseTransforms::Placement)==16 && sizeof(PackedPoseTransforms::Matrix)==64 &&
              sizeof(PackedPoseTransforms::Diagnostics)==16);
} // namespace ovr::detail
