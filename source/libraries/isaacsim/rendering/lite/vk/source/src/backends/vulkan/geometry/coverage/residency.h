// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "view_requests.h"
#include "moment_table.h"
#include "../allocation.h"
#include <optional>

namespace ovr::detail {
// Owns the bounded capture/cache transaction on the renderer's graphics queue.
// Three retired descriptor slots; old representation generations and snapshots
// remain alive until the referencing frames retire. No queue/device waits.
class CoverageResidency {
public:
  enum class Representation { LayeredViews, Moments };
  // firstMip changes resident resolution only; source admission must establish
  // its sampling/quality limit. Defaults retain the full 128² chain.
  struct Limits {
    uint32_t slots{128}, budget{8}, buckets{4096}, firstMip{}, surfaceMipOffset{};
    VkDeviceSize momentBytes{64u * 1024u * 1024u};
  };
  struct MomentSource {
    // Stable identity for the hierarchy's immutable node mapping and direction
    // namespace. Validate once with MomentTable::validateLayout, including ways.
    // Revision fields may change without changing this identity. A changed
    // mapping/namespace automatically creates a new retained table generation.
    // ways=0 uses dense rows; ways=4/8 uses bounded sparse buckets. Sparse node
    // ranges contain {geometryRevision,materialRevision,0,directionCount} and
    // records is cache capacity, independent of nodes * directions.
    std::shared_ptr<const void> layout;
    VkDescriptorBufferInfo ranges{}, requests{};
    uint32_t records{}, ways{};
  };
  struct Source {
    // Immutable ownership for source geometry, candidate/prototype/direction
    // buffers, instance table and material/texture snapshot through retirement.
    std::shared_ptr<const void> owner;
    VkDescriptorBufferInfo candidates{}, prototypes{}, directions{}, instances{};
    VkDescriptorSet materials{};
    CoverageCapture::Geometry geometry{};
    uint32_t candidateCount{}, prototypeCount{}, directionCount{}, instanceCount{}, indexCount{};
    // Moments use caller-generated requests (candidateCount is their capacity).
    // Every record must be initialized, including disabled unused capacity.
    // owner pins these buffers too; no SDK or temporary read-group pointers.
    std::optional<MomentSource> moments;
  };
  struct Output {
    VkDescriptorBufferInfo entries{}, metadata{}, results{}, requests{};
    VkDescriptorImageInfo coverage{}, albedo{}, normals{};
    uint64_t generation{};
    uint32_t requestCount{}, slots{}, firstMip{};
    // Identity of the per-slot request allocation, retained across retirement.
    std::shared_ptr<const void> requestIdentity;
    // Profiling copy only: jobs, grouped miss keys, exhausted probes, reserved.
    VkDescriptorBufferInfo cacheCounts{};
    VkDescriptorBufferInfo moments{};
    uint32_t momentCount{}, momentWays{}, momentEpoch{};
    VkDescriptorBufferInfo momentUsage{};
  };
  CoverageResidency(VkPhysicalDevice, VkDevice, VkPipelineCache, VkDescriptorSetLayout materials,
                    bool splitVertices, bool commonMaterials, AllocateGeometry,
                    AllocateGeometryImage, Limits,
                    CoverageCapture::Output = CoverageCapture::Output::Depth,
                    Representation = Representation::LayeredViews);
  ~CoverageResidency();
  CoverageResidency(const CoverageResidency&) = delete;
  // Requires a retired/aborted slot. False means optional allocation failure;
  // caller retains all source work. Invalid input and device loss remain errors.
  bool prepare(unsigned frame, Source);
  // Layered views: record once, then submitted() after successful submission.
  // Consume output on that queue after record, within the same frame; check
  // Ready/key/generation before using a slot. No host publication/readback.
  // reuseRequests requires the same request allocation and unchanged complete
  // scene/camera dependencies since its last submitted request generation.
  // Cache acquisition, capture and resolution always advance independently.
  // Optional six consecutive timestamps: initialized, requests, acquire,
  // capture, layers, resolve. Caller resets/owns the pool through retirement.
  void record(VkCommandBuffer, unsigned frame, const CoverageViewRequests::Camera&,
              VkQueryPool=VK_NULL_HANDLE,uint32_t queryBase=0,bool reuseRequests=false);
  // Moments only: initialize a new table before the GPU hierarchy reads it,
  // then generate missing-view requests, capture at most budget jobs and publish
  // records. The callback records GPU work only; no readback/wait is needed.
  // It may skip records already matching the table's geometry/material/view key.
  // Consumers retain source geometry until every required view is available.
  // For sparse storage the callback must copy selected blends into frame-owned
  // work before returning; subsequent publication can evict any retained row.
  using RequestRecorder = std::function<void(VkCommandBuffer, const Output&)>;
  void recordMoments(VkCommandBuffer, unsigned frame, const RequestRecorder&,
                     VkQueryPool=VK_NULL_HANDLE,uint32_t queryBase=0);
  void submitted(unsigned frame);
  // Discard the unsubmitted command buffer before abort. retire follows the
  // renderer's ordinary frame completion; neither function waits internally.
  void abort(unsigned frame);
  void retire(unsigned frame);
  // Scene/direction-table reset creates fresh resident storage lazily. Old
  // frames retain their storage. Existing geometry/material key revisions alone
  // do not require reset. Cannot reset an outstanding recorded transaction.
  void reset();
  std::optional<Output> output(unsigned frame) const;
  // Requested buffer bytes plus actual allocator-reported image bytes, including
  // old generations retained by frames. Excludes pipelines and source resources.
  VkDeviceSize residentBytes() const;
private:
  struct Atlas;
  struct Scratch;
  struct Frame;
  std::shared_ptr<Atlas> makeAtlas(const Source&);
  void recordTransaction(VkCommandBuffer, unsigned, const RequestRecorder&, VkQueryPool, uint32_t);
  void ensure(GeometryAllocation&, VkDeviceSize, VkBufferUsageFlags);
  GeometryImageAllocation image(VkFormat, VkImageUsageFlags, uint32_t side,
                                uint32_t layers, uint32_t mips, bool mutableFormat);
  VkDevice device_{};
  AllocateGeometry allocate_;
  AllocateGeometryImage allocateImage_;
  Limits limits_{};
  CoverageCapture::Output output_{};
  std::unique_ptr<CoverageViewRequests> requests_;
  CoverageViewCache cache_;
  std::unique_ptr<CoverageLayerPreparation> layers_;
  std::unique_ptr<CoverageMomentPreparation> momentPreparation_;
  std::unique_ptr<CoverageMomentTable> momentTable_;
  CoverageCapture capture_;
  // Queue-ordered intermediates are consumed before the next transaction.
  // Frame-visible requests/results and source leases remain per retired slot.
  std::unique_ptr<Scratch> scratch_;
  std::shared_ptr<Atlas> current_;
  std::array<std::unique_ptr<Frame>, 3> frames_;
  std::optional<unsigned> recorded_;
  uint64_t generation_{1};
  uint32_t epoch_{1};
};
} // namespace ovr::detail
