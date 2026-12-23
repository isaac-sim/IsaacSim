// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once
#include <ovr/instance_view.h>
#include <ovr/scene.h>
#include <ovr/geometry.h>
#include <ovr/retained_records.h>
#include <ovr/detail/immutable_span.h>
#include "draw_metadata.h"
#include "gpu_transform_classes.h"
#include "raster_indices.h"
#include <algorithm>
#include <array>
#include <stdexcept>
#include <vector>
#include <vulkan/vulkan.h>

namespace ovr::detail {
// Stable, state-compatible blocks. GPU visibility determines both command
// contents and draw counts; the CPU never reads the visibility results.
// prepare() may touch only a retired frame slot. Immutable input plans can be
// shared by outstanding slots; command outputs and history stay per slot.
// After a failed prepare, retry successfully before recording that slot.
// The consumer accepts ordinary spans and does not own scene interpretation.
class CameraWork {
public:
  // Construction may retry without optional occlusion after resource failure.
  // Live preparation keeps its existing fail/retry contract; device loss and
  // other Vulkan errors are not recoverable capability failures.
  class Unavailable : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
  };
  using GpuTransformClasses = ovr::detail::GpuTransformClasses;
  static constexpr uint32_t blockSize = 64;
  enum class Mode { Indexed, Wireframe, MeshEdges };
  struct Batch {
    bool opacity{}, cull{}, clockwise{};
    uint32_t firstCommand{}, maxCommands{};
    uint32_t materialClass{};
    uint32_t countIndex{};
    bool rebasedIndices{};
  };
  CameraWork(VkPhysicalDevice, VkDevice, VkDescriptorSetLayout textures, bool profile, bool meshlets = false, Mode mode = Mode::Indexed, VkDescriptorSetLayout occlusion = VK_NULL_HANDLE, uint32_t occluderIndices = 0, bool lod = false, bool largeScene = false);
  ~CameraWork();
  CameraWork(const CameraWork &) = delete;
  CameraWork &operator=(const CameraWork &) = delete;
  // Geometry replacement is permitted only after all frame slots retire.
  void upload(std::span<const GeometryChunk>, uint32_t indexCapacity = 0,
              std::shared_ptr<const RasterIndexTable> rasterIndices = {});
  uint32_t indexCapacity(uint32_t originalCount) const;
  void recordUploads(VkCommandBuffer, unsigned slot, VkBuffer indices);
  // Conservative capacity check for the optional wireframe optimization.
  bool supportsWireframe(std::span<const Draw>, size_t instances) const;
  bool supportsGpuTransformClasses() const noexcept { return gpuClassesSupported_; }
  // MeshEdges mode reads GPU-selected counts at each supplied dense edge-count index. Other
  // modes bind an unused valid descriptor and keep ordinary draw counts.
  void prepare(unsigned slot, std::span<const Draw>, InstanceView,
               VkBuffer instances, VkBuffer edgeCounts = VK_NULL_HANDLE,
               VkDeviceSize edgeCountBytes = 0,
               std::span<const uint32_t> edgeCountIndices = {},
               std::span<const uint32_t> materialClasses = {},
               std::span<const uint8_t> materialCoverage = {}, bool allowLod = true,
               std::span<const uint32_t> conditions = {},
               VkDescriptorBufferInfo conditionFlags = {},
               const DrawMetadataOwners& metadata = {},
               const GpuTransformClasses& transformClasses = {});
  void prepare(unsigned slot, std::span<const Draw> draws,
               std::span<const Instance> instances, VkBuffer instanceBuffer,
               VkBuffer edgeCounts = VK_NULL_HANDLE, VkDeviceSize edgeCountBytes = 0,
               std::span<const uint32_t> edgeCountIndices = {},
               std::span<const uint32_t> materialClasses = {},
               std::span<const uint8_t> materialCoverage = {}, bool allowLod = true,
               std::span<const uint32_t> conditions = {},
               VkDescriptorBufferInfo conditionFlags = {},
               const RetainedRecords<Instance>* retained = nullptr,
               const GpuTransformClasses& transformClasses = {}) {
    prepare(slot, draws, InstanceView(instances, retained), instanceBuffer,
            edgeCounts, edgeCountBytes, edgeCountIndices, materialClasses,
            materialCoverage, allowLod, conditions, conditionFlags, {}, transformClasses);
  }
  // Optional caller-owned timestamp range contains three consecutive queries:
  // before culling, after culling, after compaction (including its dependency).
  // The caller resets/reads them with its ordinary retired-frame query range.
  void record(VkCommandBuffer, unsigned slot, const std::array<float, 16> &matrix,
              bool occluders = false, VkDescriptorSet hierarchy = VK_NULL_HANDLE,
              uint32_t width = 0, uint32_t height = 0,
              VkQueryPool timestamps = VK_NULL_HANDLE, uint32_t firstTimestamp = 0);
  // Publish GPU seed-history readiness only after successful queue submission.
  void submitted(unsigned slot);
  void report(unsigned slot) const; // Only after its submission fence.
  VkPipelineLayout graphicsLayout() const { return graphicsLayout_; }
  VkDescriptorSetLayout descriptorLayout() const { return layout_; }
  VkDescriptorSet set(unsigned slot) const { return slots_.at(slot).set; }
  VkBuffer commands(unsigned slot) const { return slots_.at(slot).commands.handle; }
  VkBuffer counts(unsigned slot) const { return slots_.at(slot).counts.handle; }
  bool parallelCompaction(unsigned slot) const { return slots_.at(slot).parallelCompact; }
  std::span<const Batch> batches(unsigned slot) const {
    const auto& plan=slots_.at(slot).plan;
    return plan?std::span<const Batch>(plan->batches):std::span<const Batch>{};
  }
  size_t coverageChecks(unsigned slot) const { return slots_.at(slot).coverageChecks; }
  size_t metadataScans(unsigned slot) const { return slots_.at(slot).metadataScans; }
  struct PlanStats { uint64_t builds{}, adoptions{}, recordUploads{}; };
  PlanStats planStats() const noexcept { return planStats_; }
  // Source work before GPU visibility, LOD or conditional replacement. Counts
  // include each draw instance once and exclude padded dispatch records.
  // Seed estimates require the configured per-draw index cap; the opaque
  // subset also excludes material coverage evaluation (required by 4x seeds).
  // Non-indexed modes report no seed candidates. Totals saturate at UINT64_MAX.
  struct WorkEstimate {
    uint64_t candidateIndices{}, candidateRecords{};
    uint64_t seedIndices{}, seedRecords{};
    uint64_t opaqueSeedIndices{}, opaqueSeedRecords{};
    uint64_t rebasedIndices{}, rebasedRecords{};
  };
  WorkEstimate workEstimate(unsigned slot) const {
    const auto& state=slots_.at(slot);
    return state.planValid && state.plan ? state.plan->inputs->workEstimate
                                         : WorkEstimate{};
  }
  uint64_t planGeneration(unsigned slot) const {
    const auto& plan=slots_.at(slot).plan;
    return plan?plan->generation:0;
  }
  // Describes the prepared inputs and retained final command allocation, not
  // visibility results. A caller may reuse those results only when its camera,
  // geometry, material and instance dependencies are also unchanged.
  struct OutputState {
    uint64_t plan{}, lod{};
    VkBuffer commands{}, counts{};
    uint32_t firstGpuInstance{};
    bool lodAllowed{}, parallelCompact{}, classified{}, cullCollapsed{};
    bool operator==(const OutputState&) const = default;
  };
  std::optional<OutputState> outputState(unsigned index) const {
    const auto& s = slots_.at(index);
    if (!s.planValid || !s.plan || !s.lodProgress.empty())
      return std::nullopt;
    return OutputState{s.plan->generation, s.lodRevision, s.commands.handle,
        s.counts.handle, s.transformClasses.firstGpuInstance, s.lodAllowed,
        s.parallelCompact, s.transformClasses.flags.buffer != VK_NULL_HANDLE,
        s.transformClasses.cullCollapsed};
  }
private:
  struct Buffer { VkBuffer handle{}; VkDeviceMemory memory{}; void *mapped{}; };
  struct Record {
    // xyz bounds; w carries optional condition index+1 and flag count. Exact
    // small integers, ignored by spatial tests. Zero index means unconditional.
    std::array<float, 4> lower{}, upper{};
    std::array<uint32_t, 4> draw{}; // firstIndex, indexCount, instance, geometry root / edge count index
  };
  static_assert(sizeof(Record) == 48);
  // Low bit of rootAndHistory is hysteresis; remaining bits name the matching
  // derived hierarchy. Keep the per-instance record at sixteen bytes. A chain
  // record sets lodChainBit in count (low bits: level count), points first at
  // its level table entries (same layout: first, count, error) and keeps the
  // selected level + 1 in the low three bits of rootAndHistory.
  struct LodRecord { uint32_t first{}, count{}, error{}, rootAndHistory{}; };
  static constexpr uint32_t lodChainBit = 0x80000000u;
  struct LodTarget { uint64_t key{}; uint32_t first{}, count{}; };
  static_assert(sizeof(LodRecord) == 16);
  // Input records do not depend on GPU versus CPU winding classification.
  // Keep canonical blocks unscaled; each output plan derives its command runs.
  struct Inputs {
    explicit Inputs(VkDevice owner) : device(owner) {}
    ~Inputs();
    Inputs(const Inputs&)=delete;
    Inputs& operator=(const Inputs&)=delete;
    VkDevice device{};
    // Device-local records plus their host staging copy when deviceInputs_.
    Buffer records, recordStaging;
    // Set after the submission that carries the staging copy.
    mutable bool recordsUploaded{};
    size_t instanceCount{};
    uint32_t cullBlocks{};
    WorkEstimate workEstimate;
    std::vector<Record> scratch;
    std::vector<int32_t> vertexOffsets;
    bool rebaseAllowed{};
    std::vector<Batch> blocks;
    std::vector<LodTarget> lodTargets;
    VkDeviceSize conditionBytes{}, edgeCountBytes{};
    std::vector<Draw> plannedDraws;
    std::vector<uint32_t> plannedClasses, plannedConditions, plannedEdgeIndices;
    std::vector<uint8_t> plannedCoverage, plannedMaterialCoverage;
  };
  // Published plans and inputs are immutable. Slots retain both through GPU
  // completion. A winding-mode change creates only a small output-layout plan.
  struct Plan {
    std::shared_ptr<const Inputs> inputs;
    uint64_t generation{};
    bool classified{};
    uint32_t commandRuns{1}, cullBlocks{}, outputBlocks{};
    std::vector<Batch> blocks, batches;
    std::vector<std::array<uint32_t,4>> batchGroups;
    // Compacted groups first, then singleton groups. The latter need only a
    // destination prefix when the culler writes a separate command arena.
    std::vector<std::array<uint32_t,4>> prefixGroups;
    uint32_t groupOffsetWords{}, classStateOffsetWords{}, vertexOffsetWords{};
    VkDeviceSize auxiliaryBytes{};
  };
  // Validation watermarks may advance without changing the immutable plan.
  // Weak ownership identities are only fast equality checks; borrowed inputs
  // still use value comparisons and current material-history validation.
  struct PlanObservation {
    ImmutableSpanIdentity drawIdentity, classIdentity, coverageIdentity, conditionIdentity;
    InstanceView::Version instanceVersion{};
  };
  struct Slot {
    Buffer commands, counts, scratchBuffer, seedHistory, compactCommands;
    Buffer lodRecords, lodStaging;
    // Host staging for device-local LOD records and auxiliary metadata, with
    // the ranges the CPU wrote (in LodRecord units and 32-bit words). Ranges
    // stay pending until the submission that copies them succeeds.
    Buffer lodRecordStaging, scratchStaging;
    std::vector<std::array<uint32_t,2>> lodDirty, scratchDirty;
    const Inputs* recordsPending{};
    // Uploads for the current prepare() were recorded into a command buffer.
    bool inputUploadsRecorded{};
    std::shared_ptr<const Plan> plan;
    PlanObservation observation;
    uint64_t lodRevision{};
    // LOD candidate uploads staged for this slot's next submission: copies
    // from lodStaging, and each touched upload's offsets after it (FIFO
    // prefix; only the last may be unfinished).
    struct LodProgress { size_t upload{}, offset{}, nodeOffset{}; bool final{}; };
    std::vector<VkBufferCopy> lodCopies;
    std::vector<LodProgress> lodProgress;
    bool lodAllowed{};
    bool lodFinishing() const {
      return std::any_of(lodProgress.begin(), lodProgress.end(), [](const auto& p) { return p.final; });
    }
    bool seedHistoryReady{}, seedHistoryWritten{};
    VkDescriptorSet set{}, cullSet{}, compactSet{};
    size_t commandCapacity{}, countCapacity{}, historyCapacity{}, lodCapacity{};
    size_t compactCapacity{};
    bool parallelCompact{}, parallelUnavailable{};
    VkDeviceSize auxiliaryCapacity{};
    VkDescriptorBufferInfo conditionFlags{};
    GpuTransformClasses transformClasses{};
    // Indexed work depends on draw topology and material classification, not
    // transforms, camera matrices or material values used by shading.
    bool planValid{};
    std::vector<RetainedRecords<Instance>::Range> changedInstances;
    size_t coverageChecks{};
    size_t metadataScans{};
  };
  uint32_t geometryRoot(const Draw &) const;
  void prepareBatches(Plan &);
  void prepareClassPipelines();
  void prepareParallelCompaction();
  void destroyParallelCompaction();
  void recordCompaction(VkCommandBuffer, const Slot &);
  struct LodState;
  std::unique_ptr<LodState> lod_;
  void resetLods(std::span<const GeometryChunk>, uint32_t capacity);
  void registerLod(const Draw &);
  void prepareLodUpload(unsigned slot);
  void prepareLodRecords(unsigned slot, bool rebuilt, const Plan&);
  uint32_t lodTableCapacity() const;
  void submitLodUpload(unsigned slot);
  // staging selects host memory that is not device-local, keeping the small
  // BAR heap for buffers the GPU reads directly.
  Buffer allocate(VkDeviceSize, VkBufferUsageFlags, bool mapped, bool staging = false);
  void recordInputUploads(VkCommandBuffer, Slot &);
  uint32_t *scratchHost(Slot &s) const {
    return static_cast<uint32_t *>(deviceInputs_ ? s.scratchStaging.mapped : s.scratchBuffer.mapped);
  }
  void release(Buffer &);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout layout_{};
  VkDescriptorPool pool_{};
  VkPipelineLayout computeLayout_{}, graphicsLayout_{};
  VkPipeline pipeline_{}, compactPipeline_{};
  VkDescriptorSetLayout compactLayout_{};
  VkDescriptorPool compactPool_{};
  VkPipelineLayout compactComputeLayout_{};
  VkPipeline compactPrefixPipeline_{}, compactScatterPipeline_{};
  VkPipeline classPipeline_{}, classOccluderPipeline_{}, classOcclusionPipeline_{};
  VkPipeline occluderPipeline_{}, occlusionPipeline_{};
  VkPipelineLayout occlusionLayout_{};
  Buffer geometryBuffer_;
  // Preorder tree: draw = first index, index count, escape node, leaf flag.
  std::vector<geometry::HierarchyNode> geometryNodes_;
  std::shared_ptr<const RasterIndexTable> rasterIndices_;
  uint32_t geometryNodeCapacity_{};
  VkDeviceSize maxRange_{};
  uint32_t maxGroups_{}, maxDraws_{};
  uint32_t storageBindings_{}, occluderIndices_{};
  VkDeviceSize storageAlignment_{};
  bool gpuClassesSupported_{};
  bool profile_{}, meshletMode_{}, lodMode_{};
  // Per-record cull inputs live in device-local memory and are uploaded from
  // host staging. Without resizable BAR, host-visible buffers of this size
  // fall back to system memory and the cull reads them over PCIe every frame.
  // Diagnostic builds keep them mapped for report(); OVR_CAMERA_DEVICE_INPUTS=0
  // restores the mapped path.
  bool deviceInputs_{};
  // Large-scene policy defaults (RendererOptions::largeScene); environment
  // settings still override each of them.
  bool largeScene_{};
  Mode mode_{};
  std::shared_ptr<const Plan> latestPlan_;
  PlanObservation latestObservation_;
  PlanStats planStats_;
  std::array<Slot, 3> slots_{};
};
} // namespace ovr::detail
