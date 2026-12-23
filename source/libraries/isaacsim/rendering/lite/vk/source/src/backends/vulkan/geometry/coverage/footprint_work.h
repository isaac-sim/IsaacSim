// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "hierarchy_work.h"
#include <algorithm>
#include <functional>

namespace ovr::detail {
// Converts immutable selected cuts to indexed source draws and screen-space
// material footprints. It never reads the mutable residency table. Call before
// either consumer draws; failure restores the ordinary renderer's LOD ownership.
class CoverageFootprintWork {
public:
  struct SourceDraw {
    uint32_t indexCount{},instanceCount{},firstIndex{};
    int32_t vertexOffset{};
    uint32_t firstInstance{},node{};
  };
  struct alignas(16) Footprint {
    // Pixel center, xx/xy covariance; yy, amplitude, determinant, mean NDC depth.
    std::array<float,4> shape{}, more{}, depth{}, bounds{};
    // Instance, node, selected cut, reserved. The cut retains normal moments.
    std::array<uint32_t,4> owner{};
    std::array<float,4> albedo{};
  };
  struct Control {
    uint32_t sourceCount{}, footprintCount{}, flags{}, reserved{};
    VkDispatchIndirectCommand dispatch{}; uint32_t recovery{};
    VkDispatchIndirectCommand recoveryDispatch{}; uint32_t padding{};
  };
  enum Flag : uint32_t {
    SelectionFailure=1, SourceOverflow=2, FootprintOverflow=4,
    // Malformed immutable identities cannot be recovered from this inventory.
    // The enclosing renderer must retain its original scene draw path.
    OriginalRequired=8, PixelListOverflow=16, LightingFailure=32
  };
  struct Limits {
    uint32_t candidates{},nodes{},instances{},cuts{},sources{},footprints{};
    uint32_t drawsPerBatch{65535};
  };
  struct Camera {
    std::array<float,16> viewProjection{};
    float width{},height{};
    // Negative Vulkan viewport height maps NDC +Y upward on the image.
    float ySign{-1}, sampleVariance{.25f/16};
  };
  enum Binding { Candidates,Nodes,Instances,Cuts,Selection,Commands,Footprints,ControlBuffer,Accepted,Outcomes,BindingCount };
  static_assert(sizeof(Footprint)==96 && sizeof(Control)==48 && sizeof(SourceDraw)==24 &&
                offsetof(SourceDraw,node)==sizeof(VkDrawIndexedIndirectCommand));
  // Control is followed by one uint32 indirect draw count per source batch.
  static uint32_t sourceBatches(Limits);
  static VkDeviceSize controlBytes(Limits);
  static std::array<VkDeviceSize,BindingCount> bufferBytes(Limits);
  CoverageFootprintWork(VkPhysicalDevice,VkDevice,VkPipelineCache=VK_NULL_HANDLE);
  // Three retired slots. Outputs are disjoint STORAGE buffers; Commands and
  // Control also need INDIRECT usage. Draws use the hierarchy's reordered index buffer, globally
  // rebased node ranges and vertexOffset zero, not the original index ordering.
  // Immutable candidate roots/instance IDs and hierarchy ranges are validated
  // at publication. Inputs must match the selection camera/scene snapshot.
  void prepare(unsigned,const std::array<VkDescriptorBufferInfo,BindingCount>&,Limits);
  // Records initialization, GPU-sized cut processing, finalization and recovery.
  // Afterward Control dispatch covers footprints in 64-thread workgroups, with
  // row width dispatchWidth(). Counts never cross the host boundary.
  // Optional list/lighting producer runs after projection and may OR a failure
  // into Control.flags. Ordinary ownership is restored before any draw is issued.
  // Accepted is one uint32 per ordinary candidate: one only when this complete
  // transaction owns its replacement. Feed it to CoverageSourceMask after
  // record returns. Unselected/Bypass candidates and unrecoverable identities
  // remain zero, preserving the ordinary renderer's existing LOD/visibility.
  using ListRecorder=std::function<void(VkCommandBuffer)>;
  void record(VkCommandBuffer,unsigned,const Camera&,const ListRecorder& = {});
  uint32_t dispatchWidth() const {return std::min(65535u,program_.limits.maxComputeWorkGroupCount[0]);}
private:
  struct Frame {std::array<VkDescriptorBufferInfo,BindingCount> buffers{};Limits limits{};bool ready{};};
  VkDevice device_{};ComputeProgram program_;std::array<Frame,3> frames_{};
};
} // namespace ovr::detail
