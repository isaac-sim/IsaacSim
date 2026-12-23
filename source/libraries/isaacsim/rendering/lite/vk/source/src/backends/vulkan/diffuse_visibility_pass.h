// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include "prepared_compute_pipelines.h"
#include <array>
#include <ovr/gi_visibility_reuse.h>
#include <span>
#include <vector>
#include <vulkan/vulkan.h>
namespace ovr::detail {
// Current-frame connectivity, optionally retaining bounded world-space anchors
// and compacting fresh evaluations on the ordered render queue.
// Only the fenced slot's descriptor changes; replaced buffers retire by slot.
class DiffuseVisibilityPass {
public:
  DiffuseVisibilityPass(VkPhysicalDevice, VkDevice, VkPipelineCache,
                        std::span<const VkDescriptorSetLayout>, uint32_t slots,
                        bool profile, bool hierarchy, bool reuse, bool timing,
                        float timestampPeriod, uint32_t timestampBits,
                        VkDescriptorSetLayout rayScene = VK_NULL_HANDLE);
  ~DiffuseVisibilityPass();
  DiffuseVisibilityPass(const DiffuseVisibilityPass &) = delete;
  DiffuseVisibilityPass &operator=(const DiffuseVisibilityPass &) = delete;
  bool prepareMaterials(bool common, bool provisional);
  void bind(uint32_t slot, VkDescriptorSet);
  void prepare(uint32_t slot, VkDescriptorSet, uint32_t width, uint32_t height);
  void record(VkCommandBuffer, std::span<const VkDescriptorSet>,
              const std::array<float, 16> &camera, uint32_t vertices,
              bool split, uint32_t slot, bool resetConnectivity,
              bool dependencyUpdate, const GiVisibilityReuseEvaluation&, uint64_t outputPixels,
              uint32_t probes = 0, uint64_t fieldUpdate = 0,
              VkDescriptorSet rayScene = VK_NULL_HANDLE, bool geometryAnimated = false);
  void submitted(const std::array<float,16>& camera,const GiVisibilityReuseEvaluation&);
  void invalidate() { historyInitialized_=false; }
  void capture(VkCommandBuffer,uint32_t slot);
  bool profiling() const { return profileReuse_; }
  bool timing() const { return timingQueries_!=VK_NULL_HANDLE; }
  std::array<double,2> timings(uint32_t slot) const;
  bool queued() const { return reuse_; }
  std::array<uint32_t,4> statistics(uint32_t slot) const;

private:
  struct Buffer {
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void* mapped{};
  };
  struct Retired {
    Buffer buffer;
    uint32_t slots;
  };
  Buffer allocate(VkDeviceSize, bool mapped = false,
                  VkBufferUsageFlags = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
  static VkBufferUsageFlags maskUsage() {
    return VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
           VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
  }
  void release(Buffer &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkPipelineLayout layout_{};
  // OVR_GI_RAY_QUERY: the drain's layout adds the ray scene at set 5.
  VkPipelineLayout traceLayout_{};
  bool rayQuery_{};
  using PipelinePreparation = PreparedComputePipelines<5>;
  PipelinePreparation::Handles createPipelines(bool common) const;
  VkPipelineCache cache_{};
  std::array<PipelinePreparation, 2> pipelines_;
  bool commonMaterials_{};
  const bool profile_, hierarchy_;
  // Per-probe connectivity maps (OVR_GI_CONNECTIVITY_MAPS, default on).
  bool maps_{true};
  uint32_t mapMode_{1};
  // Field update the maps were last checked after (none yet: all ones).
  uint64_t mappedUpdate_{UINT64_MAX};
  // A retrace deferred while geometry moved (stale maps trace by ray).
  bool mapsDeferred_{};
  // Per slot: maps retraced by the slot's last map pass (host-visible), and
  // the most recent count read back.
  std::vector<Buffer> mapCounts_;
  uint32_t mapCountsValid_{};
  uint32_t lastRetraced_{};
  // Per slot: GPU time of the slot's last map pass (two timestamps).
  VkQueryPool mapQueries_{};
  // OVR_PROFILE_GI_VISIBILITY=1: per-phase timestamps (8 per slot).
  VkQueryPool phaseQueries_{};
  uint32_t phaseTimed_{};
  uint32_t mapTimed_{};
  double lastMapMs_{};
  VkQueryPool timingQueries_{};
  float timestampPeriod_{};
  uint64_t timestampMask_{};
  Buffer masks_;
  // OVR_GI_RAY_QUEUE (default on without history reuse): undecided
  // connections are queued after the masks and traced densely per phase.
  bool rayQueue_{};
  // Per slot: the queue headers of the slot's last frame (host-visible), for
  // queueing a shared view only when it has many undecided connections.
  std::vector<Buffer> rayCounts_;
  uint32_t rayCountsValid_{};
  static VkDeviceSize rayQueueBytes(uint64_t pixels) {
    const uint64_t capacity = std::max<uint64_t>(65536, pixels / 2);
    return 64 + capacity * 32;
  }
  static VkDeviceSize rayQueueOffset(uint64_t pixels) { return ((pixels + 3) & ~uint64_t(3)) * 4; }
  std::vector<Retired> retired_;
  VkDeviceSize bytes_{4};
  const bool reuse_;
  bool profileReuse_{},historyInitialized_{};
  GiVisibilityReuseEvaluation previousEvaluation_{};
  uint32_t historyIndex_{};
  std::array<float,16> previousCamera_{};
  VkDescriptorSetLayout historyLayout_{};
  VkDescriptorPool historyPool_{};
  std::array<Buffer,2> history_;
  Buffer queue_;
  std::vector<Buffer> parameters_,snapshots_;
  std::vector<VkDescriptorSet> historySets_;
  uint32_t slotCount_{}, boundSlots_{}, rebindSlots_{}, width_{}, height_{};
};
} // namespace ovr::detail
