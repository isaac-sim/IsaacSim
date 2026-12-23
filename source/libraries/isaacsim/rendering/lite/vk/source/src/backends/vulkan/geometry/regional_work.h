// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "../compute/program.h"
#include "../gpu_transform_classes.h"
#include <memory>
#include <array>
#include <cstdint>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// GPU-only regional selection. Callers own publication, storage and retirement;
// prepare() may update descriptors only after the corresponding slot retires.
// Inputs must be visible to compute reads before record(). All buffers need
// STORAGE usage; Control additionally needs TRANSFER_DST and INDIRECT usage.
// Writable scratch must not alias input or other scratch memory, including
// through different VkBuffers. Same-buffer overlapping ranges are rejected.
// record() supports a compute queue; cross-queue consumers must arrange their
// own semaphore synchronization and ownership transfers. All resources and
// this object must outlive submitted work.
// Output pairs are (request index, global cluster index), in unspecified order.
// A nonzero per-request status REQUIRES its complete original-geometry
// fallback; no output from that request survives final compaction. Status zero
// can mean fully culled. Consumers must not treat raw intermediate pairs as
// draw work.
class RegionalWork {
public:
  struct Request {
    uint32_t firstNode{}, rootCount{}, firstGroup{}, firstCluster{};
    uint32_t instance{}, nodeCount{}, groupCount{}, clusterCount{};
  };
  static_assert(sizeof(Request) == 32);
  struct Limits {
    uint32_t requests{}, frontierCapacity{}, clusterCapacity{}, rounds{};
    bool transformClasses{};
    bool selectionMasks{};
    uint32_t maskWords{}, maskSpecificationFirst{};
    bool gpuRequestCount{};
  };
  struct Camera {
    std::array<float, 16> viewProjection{};
    float width{}, height{}, pixelError{};
  };
  enum Binding {
    Nodes,
    Groups,
    Clusters,
    Requests,
    Instances,
    Frontiers,
    Control,
    Work,
    BindingCount
  };
  enum Status : uint32_t {
    FrontierOverflow = 1,
    ClusterOverflow = 2,
    TraversalLimit = 4,
    InvalidInput = 8
  };
  static constexpr uint32_t headerWords = 16, finalCountWord = 3,
                            nodeOccludedWord = 7, finalDispatchWord = 8,
                            actualRequestCountWord = 14;
  // Control: header then one status word/request. Work: raw then compact pairs,
  // each partition clusterCapacity entries. Frontiers: two bounded partitions.
  // Classified mode appends one class word/request after the status plane.
  // Mask mode appends maskWords to Control instead of producing pairs. Work
  // binds immutable uvec4 specifications: first cluster, cluster count, mask
  // word offset, unused; request records start at maskSpecificationFirst.
  // scratchBytes()[2] then describes this metadata input, not writable scratch.
  // Failed requests can leave mask bits; consumers MUST gate their final status.
  // GPU-count mode requires masks. requests remains the allocated capacity and
  // fixes all plane offsets. The producer clears Control, supplies compact
  // inputs, and publishes header[14] plus header[8..10]={min(actual requests,
  // maxComputeWorkGroupCount.x),1,1}. record() preserves this initialization;
  // all inputs must already be visible to compute and indirect-command reads.
  static std::array<VkDeviceSize, 3> scratchBytes(Limits);
  static uint32_t maskFirstWord(Limits l) {
    return headerWords + l.requests * (l.transformClasses ? 2u : 1u);
  }
  RegionalWork(VkPhysicalDevice, VkDevice);
  ~RegionalWork();
  RegionalWork(const RegionalWork &) = delete;
  RegionalWork &operator=(const RegionalWork &) = delete;
  void prepare(unsigned slot,
               const std::array<VkDescriptorBufferInfo, BindingCount> &,
               Limits, const GpuTransformClasses& = {});
  // Optional mask traversal against this frame's conservative depth hierarchy.
  // prepare() resets readiness; unsupported devices or allocation failure leave
  // ordinary traversal available. The hierarchy layout is stable for this object.
  // Header[nodeOccludedWord] counts rejected node visits, not selected clusters.
  bool prepareOcclusion(unsigned slot, VkDescriptorSetLayout hierarchyLayout);
  void record(VkCommandBuffer, unsigned slot, const Camera &,
              VkDescriptorSet hierarchy = VK_NULL_HANDLE) const;

private:
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  ComputeProgram program_;
  std::unique_ptr<ComputeProgram> classifiedProgram_;
  std::unique_ptr<ComputeProgram> maskProgram_, classifiedMaskProgram_;
  std::unique_ptr<ComputeProgram> maskHizProgram_, classifiedMaskHizProgram_;
  VkDescriptorSetLayout hierarchyLayout_{};
  std::array<bool, 2> hizUnavailable_{};
  struct Slot {
    std::array<VkDescriptorBufferInfo, BindingCount> buffers{};
    VkDescriptorBufferInfo control{};
    Limits limits{};
    GpuTransformClasses transformClasses{};
    bool ready{}, occlusionReady{};
  };
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
