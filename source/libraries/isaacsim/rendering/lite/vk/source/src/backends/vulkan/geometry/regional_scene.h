// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "regional_indirect.h"
#include "regional_admission.h"
#include "regional_occlusion.h"
#include "regional_plan.h"
#include "regional_triangle_profile.h"
#include "regional_tiny_raster.h"

namespace ovr::detail {
// Frame-slot GPU ownership and recording for the regional camera path. All
// preparation is renderer-thread work after slot retirement. Immutable geometry
// publication and every consumer share the renderer's ordered graphics queue.
class RegionalScene {
public:
  using Allocation = RegionalResidency::Allocation;
  using Allocate = RegionalResidency::Allocate;
  RegionalScene(VkPhysicalDevice, VkDevice, Allocate, bool profile = false,
                geometry::RegionalLodOptions preparation = {}, bool profileTriangles = false,
                uint64_t firstTriangleSerial = 0, bool profileTinyRaster = false,
                uint64_t firstTinyRasterSerial = 0, bool provokingIndices = false);
  void reset(std::span<const GeometryChunk>);
  std::shared_ptr<const GeometrySources> sources() const { return residency_.sources(); }
  bool prepare(unsigned slot, std::span<const Draw>, InstanceView,
               VkDescriptorBufferInfo instances,
               std::span<const uint32_t> classes,
               std::span<const uint8_t> coverage, bool enabled,
               const DrawMetadataOwners& metadata = {},
               const GpuTransformClasses& transformClasses = {});
  bool prepare(unsigned slot, std::span<const Draw> draws,
               std::span<const Instance> instances, VkDescriptorBufferInfo buffer,
               std::span<const uint32_t> classes,
               std::span<const uint8_t> coverage, bool enabled,
               const RetainedRecords<Instance>* retained = nullptr) {
    return prepare(slot, draws, InstanceView(instances, retained), buffer,
                   classes, coverage, enabled);
  }
  void recordUploads(VkCommandBuffer, unsigned slot) const;
  // Exclude every prospective replacement before current-frame source depth.
  // A later failure may restore an original that never supplied seed depth.
  void recordSeedExclusion(VkCommandBuffer, unsigned slot);
  // Final work can remain in a retired slot when the renderer proves all
  // dependencies unchanged. Does not run admission or alter GPU buffers.
  void retainFinalWork(unsigned slot);
  uint32_t occlusionMode(unsigned index) const {
    const auto& s = slots_.at(index);
    return uint32_t(s.occlusionReady) | (uint32_t(s.workOcclusionReady) << 1);
  }
  // Finalize once, after optional original-only seed depth is available.
  // Five consecutive queries delimit admission, traversal, filtering and
  // command generation/status publication. A null pool disables these stamps.
  void record(VkCommandBuffer, unsigned slot, const RegionalWork::Camera &,
              VkDescriptorSet hierarchy = VK_NULL_HANDLE,
              VkQueryPool queries = VK_NULL_HANDLE, uint32_t firstTimestamp = 0);
  // Optional immutable selection for unchanged scene/camera dependencies.
  // The caller supplies that proof; acceptance can still change every frame.
  bool prepareSelectionRetention(unsigned slot);
  bool hasRetainedSelection(unsigned slot) const { return slots_.at(slot).selectionValid; }
  void recordSelection(VkCommandBuffer,unsigned,const RegionalWork::Camera&,VkDescriptorSet,
                       VkQueryPool,uint32_t firstTimestamp);
  void saveSelection(VkCommandBuffer,unsigned);
  void restoreSelection(VkCommandBuffer,unsigned,VkQueryPool,uint32_t firstTimestamp);
  void recordFinalWork(VkCommandBuffer,unsigned,VkQueryPool,uint32_t finalTimestamp);
  // Prepare only after the slot retires. Optional failure retains the complete
  // selected cut and does not disable ordinary source camera occlusion.
  bool prepareOcclusion(unsigned slot, VkDescriptorSetLayout hierarchyLayout);
  void recordDiagnostics(VkCommandBuffer, unsigned slot) const;
  // Diagnostic-only, retired-slot preparation. Source positions use the same
  // complete allocation as raster: stride3 for split positions, stride11 for
  // interleaved Vertex. No allocation/work when disabled; caller restricts1x.
  bool prepareTriangleProfile(unsigned slot, VkDescriptorBufferInfo source,
                              uint32_t vertexCount, uint32_t positionStrideWords);
  // Separate late hook, after all raster/output queries. Skipping a frame never
  // reuses old counters. The serial threshold avoids perturbing warmup frames.
  void recordTriangleProfile(VkCommandBuffer, unsigned slot,
                             const RegionalWork::Camera&, uint64_t serial);
  // Independent private depth comparison; never substitutes production draws.
  bool prepareTinyRaster(unsigned slot, VkDescriptorBufferInfo source,
                         uint32_t vertexCount, uint32_t positionStrideWords,
                         uint32_t width, uint32_t height);
  void recordTinyRaster(VkCommandBuffer, unsigned slot,
                        const RegionalWork::Camera&, uint64_t serial);
  // Sampled final-command attribution. Preparation touches only a retired slot;
  // recording follows normal raster queries, reporting follows its frame fence.
  void preparePrototypeProfile(unsigned slot, uint64_t serial, size_t instanceCount);
  void recordPrototypeProfile(VkCommandBuffer, unsigned slot, uint64_t serial);
  void submitted(unsigned slot);
  void abort(unsigned slot);
  // Optional diagnostics, read only after the ordinary frame fence.
  bool profiling() const { return profile_ || profileTriangles_ || profileTinyRaster_ || profilePrototypes_; }
  void report(unsigned slot, uint64_t serial) const;
  std::span<const RegionalPlan::Batch> batches(unsigned slot) const {
    return slots_.at(slot).batches;
  }
  VkBuffer indices() const { return residency_.arena().buffer; }
  // All arena addresses are relocated at publication. Frame-local commands
  // provide merged draw starts; the immutable decoder does not use work IDs.
  std::array<VkDescriptorBufferInfo, 7> geometryBindings(unsigned slot) const {
    const auto arena = residency_.arena();
    const auto &s = slots_.at(slot);
    // The immutable decoder does not consume a transient selected-pair table;
    // retain a valid read-only descriptor in that legacy layout binding.
    return {arena, arena, arena, arena, s.requests.buffer, s.specifications.buffer,
            s.commands.buffer};
  }
  VkBuffer commands(unsigned slot) const {
    return slots_.at(slot).commands.buffer.buffer;
  }
  VkBuffer counts(unsigned slot) const {
    return slots_.at(slot).counts.buffer.buffer;
  }
  std::span<const RegionalIndirect::Bin> slices(unsigned slot) const {
    return slots_.at(slot).slices;
  }
  uint32_t maxDraws() const { return maxDraws_; }
  size_t sourceCount() const { return plan_.candidates().size(); }
  uint32_t requestCapacity(unsigned slot) const { return slots_.at(slot).work.requests; }
  size_t residentBytes() const { return residency_.usedBytes(); }
  bool preparationIdle() const { return residency_.idle(); }
  size_t coverageChecks() const { return plan_.coverageChecks(); }
  size_t metadataScans() const { return plan_.metadataScans(); }
  std::shared_ptr<const void> identity() const { return plan_.identity(); }
  std::span<const uint32_t> conditions() const { return plan_.conditions(); }
  VkDescriptorBufferInfo conditionFlags(unsigned index) const {
    const auto& slot = slots_.at(index);
    return {slot.admissionScratch.buffer.buffer,
            VkDeviceSize(RegionalAdmission::layout(slot.admission).sourceFlagsFirst) * sizeof(uint32_t),
            VkDeviceSize(slot.admission.sources) * sizeof(uint32_t)};
  }
  VkDescriptorBufferInfo selectionControl(unsigned slot) const {return slots_.at(slot).control.buffer;}
  RegionalAdmission::Layout admissionLayout(unsigned slot) const {return RegionalAdmission::layout(slots_.at(slot).admission);}
  VkDescriptorBufferInfo admissionCandidates(unsigned slot) const {return slots_.at(slot).candidates.buffer;}
  VkDescriptorBufferInfo admissionScratch(unsigned slot) const {return slots_.at(slot).admissionScratch.buffer;}
  // Retired-slot rebind after prepare, before any seed/admission recording.
  // A GPU producer may suppress externally replaced sources in this private
  // candidate table. The caller must invalidate retained camera work while
  // that external acceptance can change. Next prepare restores ordinary input.
  void overrideAdmissionCandidates(unsigned,VkDescriptorBufferInfo);

private:
  friend class RegionalMeshScene;
  struct PrototypeRange {
    uint32_t first{}, count{}, originalFirst{}, originalCount{};
  };
  struct Slot {
    Allocation prototypes, candidates, admissionScratch, requests, drawRequests, frontier, control, bins,
        commands, counts, specifications, statistics, selectionPrefix;
    Allocation triangleBinFlags, triangleCounters, triangleStatistics;
    VkDescriptorBufferInfo diagnosticInstances{};
    std::vector<RegionalTinyRaster::Bin> tinyBins;
    std::vector<RegionalIndirect::Bin> slices;
    std::vector<RegionalPlan::Batch> batches;
    std::vector<RegionalAdmission::Candidate> candidateRecords;
    uint32_t maskWords{};
    uint64_t revision{}, failedRevision{};
    RegionalWork::Limits work{};
    RegionalIndirect::Limits draw{};
    RegionalAdmission::Limits admission{};
    std::array<VkDescriptorBufferInfo, RegionalOcclusion::BindingCount> occlusionBuffers{};
    uint32_t commandGenerations{};
    bool active{}, classified{}, failedClassified{}, occlusionReady{}, workOcclusionReady{};
    bool seedExcluded{}, finalized{}, nodeOcclusionUsed{}, reused{};
    bool selected{}, selectionValid{}, selectionPrepared{}, selectionRecorded{};
    bool trianglePrepared{}, triangleRecorded{}, triangleClassified{};
    uint64_t triangleRevision{}, triangleSerial{};
    bool tinyPrepared{}, tinyRecorded{}, tinyClassified{};
    uint64_t tinyRevision{}, tinySerial{};
    Allocation prototypeStatistics;
    std::vector<PrototypeRange> prototypeRanges;
    uint64_t prototypeSerial{};
    size_t prototypeInstanceCount{};
    bool prototypePrepared{}, prototypeRecorded{};
  };
  void configurePrototypeProfile();
  bool prototypeSample(uint64_t serial) const;
  void reportPrototypeProfile(unsigned slot, uint64_t serial) const;
  void reportTinyRaster(unsigned slot, uint64_t serial) const;
  bool ensure(Allocation &, VkDeviceSize, VkBufferUsageFlags, bool mapped);
  Allocate allocate_;
  bool profile_{};
  RegionalResidency residency_;
  RegionalPlan plan_;
  RegionalWork work_;
  RegionalIndirect draw_;
  std::unique_ptr<RegionalAdmission> admission_;
  bool admissionUnavailable_{};
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  std::unique_ptr<RegionalOcclusion> occlusion_;
  VkDescriptorSetLayout hierarchyLayout_{};
  bool occlusionUnavailable_{};
  bool profileTriangles_{}, triangleUnavailable_{};
  uint64_t firstTriangleSerial_{};
  std::unique_ptr<RegionalTriangleProfile> triangleProfile_;
  bool profileTinyRaster_{}, tinyRasterUnavailable_{};
  uint64_t firstTinyRasterSerial_{};
  std::unique_ptr<RegionalTinyRaster> tinyRaster_;
  bool profilePrototypes_{}, prototypeUnavailable_{};
  uint64_t firstPrototypeSerial_{1}, prototypeInterval_{1}, prototypeCount_{1};
  VkDeviceSize maxRange_{};
  uint32_t maxGroups_{}, maxDraws_{};
  std::array<Slot, 3> slots_;
};
} // namespace ovr::detail
