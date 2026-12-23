// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_scene.h"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <stdexcept>
namespace ovr::detail {
RegionalScene::RegionalScene(VkPhysicalDevice physical, VkDevice device,
                             Allocate allocate, bool profile,
                             geometry::RegionalLodOptions preparation, bool profileTriangles,
                             uint64_t firstTriangleSerial, bool profileTinyRaster,
                             uint64_t firstTinyRasterSerial, bool provokingIndices)
    : allocate_(std::move(allocate)), profile_(profile),
      residency_(physical, allocate_,
                 [physical, preparation, provokingIndices] {
                   RegionalResidency::Limits limits;
                   // Immutable source indices replace up to three 256 MiB
                   // expanded per-frame index buffers. Bound the shared
                   // representation at 128 MiB.
                   limits.arenaBytes = 128u << 20;
                   limits.sourceIndices = true;
                   limits.packedIndices = true;
                   limits.provokingIndices = provokingIndices;
                   limits.preparation = preparation;
                   VkPhysicalDeviceProperties properties;
                   vkGetPhysicalDeviceProperties(physical, &properties);
                   limits.maxRasterIndex = properties.limits.maxDrawIndexedIndexValue;
                   return limits;
                 }()),
      work_(physical, device), draw_(physical, device), physical_(physical), device_(device),
      profileTriangles_(profileTriangles), firstTriangleSerial_(firstTriangleSerial),
      profileTinyRaster_(profileTinyRaster), firstTinyRasterSerial_(firstTinyRasterSerial) {
  // The separate experimental depth renderer still decodes seven-bit pages.
  // Reject the combination instead of producing misleading depth/perf results.
  if (provokingIndices && profileTinyRaster)
    throw std::invalid_argument("Regional tiny-raster diagnostic requires original raster indices");
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  maxRange_ = properties.limits.maxStorageBufferRange;
  maxDraws_ = properties.limits.maxDrawIndirectCount;
  maxGroups_ = properties.limits.maxComputeWorkGroupCount[0];
  configurePrototypeProfile();
}
void RegionalScene::reset(std::span<const GeometryChunk> chunks) {
  residency_.reset(chunks);
  for (auto &slot : slots_) {
    slot.active = false;
    slot.selectionValid = false;
    slot.trianglePrepared = slot.triangleRecorded = false;
    slot.triangleRevision = 0;
    slot.tinyPrepared = slot.tinyRecorded = false;
    slot.tinyRevision = 0;
    slot.prototypePrepared = slot.prototypeRecorded = false;
    slot.revision = slot.failedRevision = 0;
  }
}
bool RegionalScene::ensure(Allocation &buffer, VkDeviceSize bytes,
                           VkBufferUsageFlags usage, bool mapped) {
  if (buffer.owner && buffer.buffer.range >= bytes)
    return true;
  Allocation next;
  try {
    next = allocate_(bytes, usage | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, mapped);
  } catch (const std::bad_alloc &) {
    return false;
  }
  if (!next.owner)
    return false;
  if (!next.buffer.buffer || next.buffer.offset || next.buffer.range != bytes ||
      (mapped && !next.mapped))
    throw std::invalid_argument("Invalid regional frame allocation");
  buffer = std::move(next);
  return true;
}
bool RegionalScene::prepare(unsigned index, std::span<const Draw> source,
                            InstanceView instances,
                            VkDescriptorBufferInfo instanceBuffer,
                            std::span<const uint32_t> classes,
                            std::span<const uint8_t> coverage, bool enabled,
                            const DrawMetadataOwners& metadata,
                            const GpuTransformClasses& transformClasses) {
  auto &slot = slots_.at(index);
  slot.active = false;
  slot.trianglePrepared = slot.triangleRecorded = false;
  slot.tinyPrepared = slot.tinyRecorded = false;
  slot.prototypePrepared = slot.prototypeRecorded = false;
  slot.occlusionReady = false;
  slot.workOcclusionReady = false;
  slot.seedExcluded = slot.finalized = slot.nodeOcclusionUsed = false;
  slot.reused = false;
  slot.selected = slot.selectionPrepared = slot.selectionRecorded = false;
  slot.commandGenerations = 0;
  residency_.prepare(index);
  plan_.prepare(residency_, source, instances, classes, coverage, enabled, metadata);
  const bool classified = transformClasses.flags.buffer != VK_NULL_HANDLE;
  if (plan_.candidates().empty() || admissionUnavailable_ ||
      (slot.failedRevision == plan_.revision() && slot.failedClassified == classified))
    return false;
  try {
    if (!admission_) admission_ = std::make_unique<RegionalAdmission>(physical_, device_);
  } catch (const ComputeProgram::Unavailable&) {
    admissionUnavailable_ = true;
    return false;
  } catch (const std::bad_alloc&) {
    return false;
  }
  // Retain every eligible source occurrence. Only GPU-visible candidates
  // consume these transient request/mask budgets; no visibility readback sizes
  // allocations or changes CPU plans during camera/world motion.
  // Every retained source can become visible. RegionalPlan bounds that
  // inventory at one million records; a smaller arbitrary request limit would
  // restore full-detail draws based on material/source ordering. Reserve the
  // bounded inventory, while admission dispatches only the visible prefix.
  const uint32_t requestCapacity = uint32_t(plan_.candidates().size());
  const uint32_t capacity = uint32_t(std::min({plan_.fullIndexCount() / 3,
      uint64_t(1u << 20), uint64_t(maxRange_ / 16), uint64_t(maxGroups_) * 64}));
  const bool changed = slot.revision != plan_.revision() || slot.classified != classified;
  slot.failedRevision = plan_.revision();
  slot.failedClassified = classified;
  if (changed) {
    slot.selectionValid = false;
    slot.batches.clear();
    std::vector<uint32_t> firstBin;
    for (auto batch : plan_.batches()) {
      firstBin.push_back(uint32_t(slot.batches.size()));
      slot.batches.push_back(batch);
      if (classified && batch.cull) {
        batch.clockwise = !batch.clockwise;
        slot.batches.push_back(batch);
        batch.cull = false;
        batch.clockwise = !batch.clockwise;
        slot.batches.push_back(batch);
      }
    }
    slot.candidateRecords.assign(plan_.candidates().begin(), plan_.candidates().end());
    uint64_t words = 0;
    std::vector<uint64_t> potential(slot.batches.size());
    for (auto& candidate : slot.candidateRecords) {
      const auto& prototype = plan_.prototypes()[candidate.prototype];
      candidate.variants = classified && plan_.batches()[candidate.bin].cull ? 3 : 1;
      candidate.bin = firstBin.at(candidate.bin);
      words += (uint64_t(prototype.work.clusterCount) + 31) / 32;
      for (uint32_t variant = 0; variant < candidate.variants; ++variant)
        potential[candidate.bin + variant] += prototype.work.clusterCount;
    }
    slot.maskWords = uint32_t(std::min<uint64_t>(words, 4u << 20));
    const uint32_t commandCapacity = uint32_t(std::min({uint64_t(4u << 20),
        uint64_t(maxRange_ / 20), uint64_t(maxDraws_) * 4096}));
    for (auto &n : potential)
      n = std::min({n, uint64_t(capacity), uint64_t(commandCapacity)});
    if (!capacity || !slot.maskWords || potential.size() > commandCapacity)
      return false;
    slot.slices = RegionalIndirect::partition(potential, commandCapacity, maxDraws_);
  }
  slot.work = {requestCapacity, capacity, capacity, plan_.traversalRounds(), classified, true,
               slot.maskWords, uint32_t(slot.batches.size()), true};
  const auto &last = slot.slices.back();
  slot.draw = {requestCapacity, capacity, uint32_t(slot.batches.size()),
               last.first + last.capacity, last.firstCount + last.countCount,
               maxDraws_, slot.maskWords, classified, true, true};
  slot.admission = {uint32_t(plan_.candidates().size()), uint32_t(plan_.prototypes().size()),
                    requestCapacity, slot.maskWords, slot.draw.bins, classified};
  const auto wb = RegionalWork::scratchBytes(slot.work),
             db = RegionalIndirect::scratchBytes(slot.draw);
  const auto admissionBytes = RegionalAdmission::scratchBytes(slot.admission);
  if (wb[1] > maxRange_ || wb[2] > maxRange_ || db[0] > maxRange_ ||
      admissionBytes > maxRange_ || plan_.prototypes().size_bytes() > maxRange_ ||
      plan_.candidates().size_bytes() > maxRange_)
    return false;
  if (!ensure(slot.prototypes, plan_.prototypes().size_bytes(), 0, true) ||
      !ensure(slot.candidates, plan_.candidates().size_bytes(), 0, true) ||
      !ensure(slot.admissionScratch, admissionBytes,
              VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                  VK_BUFFER_USAGE_TRANSFER_SRC_BIT, false) ||
      !ensure(slot.requests, VkDeviceSize(requestCapacity) * sizeof(RegionalWork::Request), 0, false) ||
      !ensure(slot.drawRequests, VkDeviceSize(requestCapacity) * sizeof(RegionalDraw::Request), 0, false) ||
      !ensure(slot.frontier, wb[0], 0, false) ||
      !ensure(slot.control, wb[1], VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                  VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false) ||
      !ensure(slot.bins, db[0], VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                  VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false) ||
      !ensure(slot.commands, db[1], VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
          (profilePrototypes_ ? VK_BUFFER_USAGE_TRANSFER_SRC_BIT : 0), false) ||
      !ensure(slot.counts, db[2], VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
          VK_BUFFER_USAGE_TRANSFER_SRC_BIT, false) ||
      !ensure(slot.specifications, (VkDeviceSize(slot.slices.size()) + requestCapacity) *
                  sizeof(RegionalIndirect::Bin), 0, true))
    return false;
  if (profile_ && !ensure(slot.statistics,
      VkDeviceSize(RegionalWork::maskFirstWord(slot.work) + RegionalAdmission::HeaderWords) * 4 +
          VkDeviceSize(slot.draw.bins) * RegionalIndirect::binWords * 4,
      VK_BUFFER_USAGE_TRANSFER_DST_BIT, true))
    return false;
  if (changed) {
    std::memcpy(slot.prototypes.mapped, plan_.prototypes().data(), plan_.prototypes().size_bytes());
    std::memcpy(slot.candidates.mapped, slot.candidateRecords.data(), plan_.candidates().size_bytes());
    // GPU admission writes only the request suffix; immutable bin slices are
    // uploaded after retirement and stay unchanged while any consumer runs.
    std::memcpy(slot.specifications.mapped, slot.slices.data(),
                slot.slices.size() * sizeof(RegionalIndirect::Bin));
    slot.revision = plan_.revision();
    slot.classified = classified;
  }
  const auto arena = residency_.arena();
  slot.failedRevision = 0;
  admission_->prepare(index,
      {slot.prototypes.buffer, slot.candidates.buffer, instanceBuffer,
       slot.admissionScratch.buffer, slot.requests.buffer, slot.drawRequests.buffer,
       slot.control.buffer, slot.specifications.buffer}, slot.admission);
  work_.prepare(index,
      {arena, arena, arena, slot.requests.buffer, instanceBuffer,
       slot.frontier.buffer, slot.control.buffer, slot.specifications.buffer},
      slot.work, transformClasses);
  draw_.prepare(index,
      {arena, slot.drawRequests.buffer, slot.control.buffer, slot.specifications.buffer,
       slot.specifications.buffer, slot.bins.buffer, slot.commands.buffer, slot.counts.buffer},
      slot.draw, uint32_t(arena.range / 4));
  slot.occlusionBuffers = {arena, slot.requests.buffer, instanceBuffer,
                           slot.control.buffer, slot.specifications.buffer};
  if (profileTriangles_ || profileTinyRaster_) slot.diagnosticInstances = instanceBuffer;
  slot.active = true;
  return true;
}
void RegionalScene::recordUploads(VkCommandBuffer cmd, unsigned slot) const {
  residency_.record(cmd, slot);
}
void RegionalScene::overrideAdmissionCandidates(unsigned index,VkDescriptorBufferInfo candidates) {
  auto& s=slots_.at(index);
  if(!s.active || s.seedExcluded || s.selected || s.finalized)
    throw std::logic_error("Invalid regional candidate override order");
  admission_->prepare(index,{s.prototypes.buffer,candidates,s.occlusionBuffers[2],s.admissionScratch.buffer,
      s.requests.buffer,s.drawRequests.buffer,s.control.buffer,s.specifications.buffer},s.admission);
}
void RegionalScene::retainFinalWork(unsigned index) {
  auto& s = slots_.at(index);
  if (!s.active || s.seedExcluded || s.finalized)
    throw std::logic_error("Invalid regional work retention order");
  s.finalized = s.reused = true;
}
void RegionalScene::recordSeedExclusion(VkCommandBuffer cmd, unsigned index) {
  auto& s = slots_.at(index);
  if (!s.active || s.seedExcluded || s.finalized)
    throw std::logic_error("Invalid regional seed exclusion order");
  // Do not let a source that could change representation contribute to the
  // occlusion proof. Admission and all later failures may safely restore its
  // original, but no derived cut ever has to honor that original's depth.
  VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  barrier.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &barrier, 0, nullptr, 0, nullptr);
  const auto flags = conditionFlags(index);
  vkCmdFillBuffer(cmd, flags.buffer, flags.offset, flags.range, 0);
  barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 1, &barrier, 0, nullptr, 0, nullptr);
  s.seedExcluded = true;
}
void RegionalScene::record(VkCommandBuffer cmd, unsigned slot,
                           const RegionalWork::Camera &camera, VkDescriptorSet hierarchy,
                           VkQueryPool queries, uint32_t firstTimestamp) {
  if (!slots_.at(slot).active) return;
  recordSelection(cmd,slot,camera,hierarchy,queries,firstTimestamp);
  recordFinalWork(cmd,slot,queries,firstTimestamp+4);
}
void RegionalScene::recordSelection(VkCommandBuffer cmd,unsigned slot,
    const RegionalWork::Camera& camera,VkDescriptorSet hierarchy,VkQueryPool queries,uint32_t firstTimestamp) {
  auto& s = slots_.at(slot);
  if (!s.active || s.selected || s.finalized || (hierarchy && !s.seedExcluded))
    throw std::logic_error("Invalid regional finalization order");
  const auto stamp = [&](uint32_t offset) {
    if (queries) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                                     queries, firstTimestamp + offset);
  };
  stamp(0);
  admission_->record(cmd, slot, camera);
  stamp(1);
  s.nodeOcclusionUsed = hierarchy && s.workOcclusionReady;
  work_.record(cmd, slot, camera, s.nodeOcclusionUsed ? hierarchy : VK_NULL_HANDLE);
  stamp(2);
  // Experiment: OVR_REGIONAL_CLUSTER_OCCLUSION=0 skips the conservative
  // per-cluster occlusion filter (selected clusters are then all drawn).
  static const bool clusterOcclusion = !std::getenv("OVR_REGIONAL_CLUSTER_OCCLUSION") ||
      std::strcmp(std::getenv("OVR_REGIONAL_CLUSTER_OCCLUSION"), "0") != 0;
  if (hierarchy && s.occlusionReady && clusterOcclusion)
    occlusion_->record(cmd, slot, camera, hierarchy);
  stamp(3);
  s.selected = true;
}
void RegionalScene::recordFinalWork(VkCommandBuffer cmd,unsigned slot,VkQueryPool queries,uint32_t timestamp) {
  auto& s=slots_.at(slot);
  if(!s.active || !s.selected || s.finalized)
    throw std::logic_error("Invalid regional command generation order");
  draw_.record(cmd, slot);
  ++s.commandGenerations;
  admission_->recordStatuses(cmd, slot);
  if(queries)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,queries,timestamp);
  s.finalized = true;
}
bool RegionalScene::prepareOcclusion(unsigned index, VkDescriptorSetLayout layout) {
  auto& slot = slots_.at(index);
  slot.occlusionReady = false;
  slot.workOcclusionReady = false;
  if (!slot.active) return false;
  slot.workOcclusionReady = work_.prepareOcclusion(index, layout);
  if (occlusionUnavailable_) return slot.workOcclusionReady;
  if (occlusion_ && hierarchyLayout_ != layout)
    throw std::invalid_argument("Regional hierarchy layout changed during renderer lifetime");
  try {
    if (!occlusion_) {
      if (!RegionalOcclusion::supported(physical_)) {
        occlusionUnavailable_ = true;
        return slot.workOcclusionReady;
      }
      occlusion_ = std::make_unique<RegionalOcclusion>(physical_, device_, layout);
      hierarchyLayout_ = layout;
    }
    occlusion_->prepare(index, slot.occlusionBuffers,
        {slot.work.requests, slot.work.maskWords, slot.work.maskSpecificationFirst,
         slot.work.transformClasses, true});
  } catch (const ComputeProgram::Unavailable&) {
    occlusionUnavailable_ = true;
    return slot.workOcclusionReady;
  } catch (const std::bad_alloc&) {
    occlusionUnavailable_ = true;
    return slot.workOcclusionReady;
  }
  slot.occlusionReady = true;
  return true;
}
void RegionalScene::recordDiagnostics(VkCommandBuffer cmd, unsigned slot) const {
  if (!slots_.at(slot).active) return;
  if (profile_) {
    const auto &s = slots_[slot];
    // Masks remain device-local. Diagnostics need only the header, request
    // status, and optional transform-class planes after the ordinary fence.
    const VkDeviceSize controlBytes =
        VkDeviceSize(RegionalWork::maskFirstWord(s.work)) * sizeof(uint32_t);
    const auto binBytes =
        VkDeviceSize(s.draw.bins) * RegionalIndirect::binWords * 4;
    VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    b.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 1, &b, 0, nullptr,
                         0, nullptr);
    const VkBufferCopy control{0, 0, controlBytes},
        bins{0, controlBytes, binBytes},
        admission{0, controlBytes + binBytes, RegionalAdmission::HeaderWords * 4};
    vkCmdCopyBuffer(cmd, s.control.buffer.buffer, s.statistics.buffer.buffer, 1,
                    &control);
    vkCmdCopyBuffer(cmd, s.bins.buffer.buffer, s.statistics.buffer.buffer, 1,
                    &bins);
    vkCmdCopyBuffer(cmd, s.admissionScratch.buffer.buffer, s.statistics.buffer.buffer, 1,
                    &admission);
    b.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    b.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &b, 0, nullptr, 0,
                         nullptr);
  }
}
bool RegionalScene::prepareTriangleProfile(unsigned index, VkDescriptorBufferInfo source,
    uint32_t vertexCount, uint32_t positionStrideWords) {
  auto& s = slots_.at(index);
  s.trianglePrepared = s.triangleRecorded = false;
  if (!profileTriangles_ || triangleUnavailable_ || !s.active) return false;
  if (!source.buffer || !vertexCount || (positionStrideWords != 3 && positionStrideWords != 11) ||
      source.range > maxRange_ || source.range == VK_WHOLE_SIZE ||
      source.range < VkDeviceSize(vertexCount) * positionStrideWords * 4)
    return false;
  try {
    if (!triangleProfile_)
      triangleProfile_ = std::make_unique<RegionalTriangleProfile>(physical_, device_);
    if (!ensure(s.triangleBinFlags, VkDeviceSize(s.batches.size()) * 4, 0, true) ||
        !ensure(s.triangleCounters, RegionalTriangleProfile::counterBytes,
            VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, false) ||
        !ensure(s.triangleStatistics, RegionalTriangleProfile::counterBytes,
            VK_BUFFER_USAGE_TRANSFER_DST_BIT, true)) {
      triangleUnavailable_ = true;
      return false;
    }
    if (s.triangleRevision != s.revision || s.triangleClassified != s.classified) {
      auto* flags = static_cast<uint32_t*>(s.triangleBinFlags.mapped);
      for (size_t i = 0; i < s.batches.size(); ++i) {
        const auto& b = s.batches[i];
        flags[i] = (b.cull ? RegionalTriangleProfile::CullBack : 0u) |
            (b.clockwise ? RegionalTriangleProfile::Clockwise : 0u) |
            (b.needsCoverage ? RegionalTriangleProfile::NeedsCoverage : 0u);
      }
      s.triangleRevision = s.revision;
      s.triangleClassified = s.classified;
    }
    triangleProfile_->prepare(index,
        {residency_.arena(), source, s.diagnosticInstances, s.drawRequests.buffer,
         s.control.buffer, s.specifications.buffer, s.triangleBinFlags.buffer, s.triangleCounters.buffer},
        {s.work.requests, s.work.maskWords, s.draw.bins, vertexCount, positionStrideWords,
         s.work.transformClasses, true});
  } catch (const ComputeProgram::Unavailable&) {
    triangleUnavailable_ = true;
    return false;
  } catch (const std::bad_alloc&) {
    triangleUnavailable_ = true;
    return false;
  }
  s.trianglePrepared = true;
  return true;
}
void RegionalScene::recordTriangleProfile(VkCommandBuffer cmd, unsigned index,
    const RegionalWork::Camera& camera, uint64_t serial) {
  auto& s = slots_.at(index);
  if (!s.active || !s.trianglePrepared || serial < firstTriangleSerial_) return;
  if (!s.finalized || s.triangleRecorded)
    throw std::logic_error("Regional triangle profile must follow final raster work once");
  triangleProfile_->record(cmd, index, camera);
  const VkBufferCopy copy{s.triangleCounters.buffer.offset,
      s.triangleStatistics.buffer.offset, RegionalTriangleProfile::counterBytes};
  vkCmdCopyBuffer(cmd, s.triangleCounters.buffer.buffer, s.triangleStatistics.buffer.buffer, 1, &copy);
  VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
  barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
  vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT,
      0, 1, &barrier, 0, nullptr, 0, nullptr);
  s.triangleRecorded = true;
  s.triangleSerial = serial;
}
void RegionalScene::report(unsigned index, uint64_t serial) const {
  reportTinyRaster(index, serial);
  reportPrototypeProfile(index, serial);
  const auto &s = slots_.at(index);
  if (s.active && s.triangleRecorded && s.triangleSerial == serial) {
    const auto* data = static_cast<const uint32_t*>(s.triangleStatistics.mapped);
    const auto counter = [&](uint32_t i) {
      return uint64_t(data[i*2]) | (uint64_t(data[i*2+1]) << 32);
    };
    const uint64_t submittedTriangles = counter(RegionalTriangleProfile::RealTriangles) +
        counter(RegionalTriangleProfile::PaddingTriangles);
    bool indexCheck = false;
    uint64_t rasterIndices = 0;
    if (profile_) {
      const auto* header = static_cast<const uint32_t*>(s.statistics.mapped);
      const auto* bins = header + RegionalWork::maskFirstWord(s.work);
      // Independent finalized-command total, using the same bounded bin-sum
      // proof as OVRREGIONAL below. The shader reconstructs padding from each
      // contiguous selected run, ending at gaps and 64-cluster boundaries.
      indexCheck = uint64_t(header[3]) * 384 <= UINT32_MAX;
      if (indexCheck) for (uint32_t i = 0; i < s.draw.bins; ++i)
        if (bins[i*RegionalIndirect::binWords+2])
          rasterIndices += bins[i*RegionalIndirect::binWords+3];
    }
    const bool totalsMatch = indexCheck && rasterIndices % 3 == 0 &&
        rasterIndices / 3 == submittedTriangles;
    const bool valid = !counter(RegionalTriangleProfile::InvalidRequests) &&
        !counter(RegionalTriangleProfile::InvalidClusters) &&
        !counter(RegionalTriangleProfile::InvalidTriangles) && (!indexCheck || totalsMatch);
    const auto ms = triangleProfile_->milliseconds(index);
    std::fprintf(stderr, "OVRREGIONALTRIANGLES serial=%llu sampled=1 timing-valid=%u ms=%.6f "
        "timing-scope=reset-compute samples=1 coverage=unevaluated valid=%u "
        "index-check=%u totals-match=%u raster-indices=%llu submitted-triangles=%llu",
        static_cast<unsigned long long>(serial), unsigned(ms.has_value()), ms.value_or(0),
        unsigned(valid), unsigned(indexCheck), unsigned(totalsMatch),
        static_cast<unsigned long long>(rasterIndices), static_cast<unsigned long long>(submittedTriangles));
    for (uint32_t i = 0; i < RegionalTriangleProfile::CounterCount; ++i) {
      const auto value = counter(i);
      if (i < RegionalTriangleProfile::AreaFirst || i == RegionalTriangleProfile::ClusterVertices)
        std::fprintf(stderr, " %s=%llu", RegionalTriangleProfile::counterName(i),
            static_cast<unsigned long long>(value));
      else if (i < RegionalTriangleProfile::ClusterVertices) {
        static constexpr const char* names[]{"area", "edge", "width", "height", "centers"};
        const auto h = i - RegionalTriangleProfile::AreaFirst;
        std::fprintf(stderr, " %s-%u=%llu", names[h/9], h%9, static_cast<unsigned long long>(value));
      } else {
        static constexpr const char* names[]{"clusters", "vertices", "triangles"};
        const auto h = i - RegionalTriangleProfile::ClusterSizeFirst;
        std::fprintf(stderr, " cluster-v%u-t%u-%s=%llu",
            RegionalTriangleProfile::vertexUpper[(h%16)/4],
            RegionalTriangleProfile::triangleUpper[h%4], names[h/16],
            static_cast<unsigned long long>(value));
      }
    }
    std::fputc('\n', stderr);
  }
  if (!profile_ || !s.active)
    return;
  const auto *control = static_cast<const uint32_t *>(s.statistics.mapped);
  const auto *bins = control + RegionalWork::maskFirstWord(s.work);
  const auto *admission = bins + s.draw.bins * RegionalIndirect::binWords;
  const auto actual = std::min(control[RegionalWork::actualRequestCountWord], s.work.requests);
  std::array<uint32_t, 5> failures{};
  uint32_t completed = 0, failedBins = 0;
  uint64_t requested = 0, emitted = 0, rasterIndices = 0;
  // Normal publication pads each <=128-triangle cluster to at most 384
  // indices. Merged runs partition the final mask bits. The accepted selection
  // count therefore bounds every attempted bin sum, including runs in
  // subsequently failed bins. This proof
  // relies on renderer-built pages, not arbitrary RegionalIndirect inputs.
  const bool boundedIndices = s.work.selectionMasks &&
      uint64_t(control[3]) * 384 <= UINT32_MAX;
  for (uint32_t i = 0; i < actual; ++i) {
    const auto flags = control[RegionalWork::headerWords + i];
    completed += flags == 0;
    for (unsigned bit = 0; bit < failures.size(); ++bit)
      failures[bit] += (flags >> bit) & 1;
  }
  for (uint32_t i = 0; i < s.draw.bins; ++i) {
    const auto *bin = bins + i * RegionalIndirect::binWords;
    requested += bin[0];
    emitted += bin[2];
    failedBins += bin[1] != 0;
    // Empty, failed and globally suppressed bins publish no commands. Their
    // attempted index sum must not be counted as submitted raster work.
    if (boundedIndices && bin[2]) rasterIndices += bin[3];
  }
  std::fprintf(
      stderr,
      "OVRREGIONAL serial=%llu requests=%u completed=%u raw-clusters=%u "
      "compact-clusters=%u frontier-failed=%u cluster-failed=%u "
      "rounds-failed=%u invalid=%u bin-failed-requests=%u failed-bins=%u "
      "bins=%u requested-commands=%llu emitted-commands=%llu classified=%u "
      "selection-mask=%u mask-words=%u occlusion-active=%u "
      "occlusion-tested=%u occlusion-rejected=%u occlusion-survivors=%u "
      "raster-indices-valid=%u raster-indices=%llu "
      "source-candidates=%u request-capacity=%u mask-capacity=%u "
      "admission-visible=%u admission-requests=%u admission-request-budget=%u "
      "admission-mask-budget=%u admission-invalid=%u admission-frustum=%u "
      "command-generations=%u seed-excluded=%u node-occlusion-active=%u node-occluded=%u "
      "traversal-rounds=%u reused=%u\n",
      static_cast<unsigned long long>(serial), actual, completed,
      control[2], control[3], failures[0], failures[1], failures[2],
      failures[3], failures[4], failedBins, s.draw.bins,
      static_cast<unsigned long long>(requested),
      static_cast<unsigned long long>(emitted), unsigned(s.work.transformClasses),
      unsigned(s.work.selectionMasks), admission[RegionalAdmission::UsedMaskWords],
      control[RegionalOcclusion::activeWord], control[RegionalOcclusion::testedWord],
      control[RegionalOcclusion::occludedWord],
      control[RegionalOcclusion::testedWord] - control[RegionalOcclusion::occludedWord],
      unsigned(boundedIndices || emitted == 0),
      static_cast<unsigned long long>(rasterIndices),
      s.admission.sources, s.work.requests, s.work.maskWords,
      admission[RegionalAdmission::Visible], admission[RegionalAdmission::Admitted],
      admission[RegionalAdmission::RequestBudget], admission[RegionalAdmission::MaskBudget],
      admission[RegionalAdmission::Invalid], admission[RegionalAdmission::Frustum],
      s.commandGenerations, unsigned(s.seedExcluded), unsigned(s.nodeOcclusionUsed),
      control[RegionalWork::nodeOccludedWord], s.work.rounds, unsigned(s.reused));
}
void RegionalScene::submitted(unsigned slot) {
  residency_.submitted(slot);
  auto& s=slots_.at(slot);s.selectionValid=s.finalized && s.selectionRecorded;
}
void RegionalScene::abort(unsigned slot) {
  residency_.abort(slot);slots_.at(slot).selectionValid=false;
}
} // namespace ovr::detail
