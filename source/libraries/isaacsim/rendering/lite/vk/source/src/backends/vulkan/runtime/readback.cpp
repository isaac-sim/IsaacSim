// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include "geometry/regional_scene.h"
#include "geometry/coverage/scene.h"

namespace ovr {

void VulkanBackend::Impl::observePackedCompletion(Slot& slot) {
  if(!slot.serial || !slot.packedCompletion) return;
  slot.packedCompletion.validate(slot.serial);
  if(!slot.packedDiagnosticsReported) {
    const auto value=slot.packedCompletion.diagnostics();
    if(value.reasonFlags)
      std::fprintf(stderr,"OVRPACKEDINPUT serial=%llu flags=%u invalid_rows=%u invalid_placements=%u overflow_placements=%u\n",
          static_cast<unsigned long long>(slot.serial),value.reasonFlags,value.invalidRows,
          value.invalidPlacements,value.overflowPlacements);
    slot.packedDiagnosticsReported=true;
  }
}

std::vector<std::array<float, 4>> VulkanBackend::readLinearColor(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.hdrSceneColor || !p.slots[frame.slot].linearColorActive)
    throw std::invalid_argument("Frame has no linear HDR color");
  // HDR readback submits directly and may drain the device on failure.
  std::lock_guard lock(p.queueMutex);
  const auto* coverage=p.slots[frame.slot].coverage;
  return p.hdrSceneColor->read(frame.slot, p.queue, p.pool, coverage?coverage->linearImage(frame.slot):VK_NULL_HANDLE);
}
std::array<uint32_t, 6> VulkanBackend::readReflectionStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.screenReflections)
    throw std::invalid_argument("Renderer has no screen reflections");
  if (!p.slots[frame.slot].reflectionsActive)
    return {};
  auto stats = p.screenReflections->statistics(frame.slot);
  return {stats.queued,  stats.traced,  stats.hits,
          stats.queries, stats.outside, stats.rejected};
}
std::array<uint32_t, 16>
VulkanBackend::readAreaVisibilityStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.areaVisibility || !p.areaVisibilityOptions->profile)
    throw std::invalid_argument(
        "Renderer has no retained area-visibility profiling");
  if (!p.slots[frame.slot].areaVisibilityActive)
    return {};
  return p.areaVisibility->statistics(frame.slot);
}
std::array<uint32_t, 5>
VulkanBackend::readAreaVisibilityConnectionStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.areaVisibility || !p.areaVisibilityOptions->profile)
    throw std::invalid_argument(
        "Renderer has no retained area-visibility profiling");
  if (!p.slots[frame.slot].areaVisibilityActive)
    return {};
  return p.areaVisibility->connectionStatistics(frame.slot);
}
std::array<uint32_t, 6>
VulkanBackend::readAreaVisibilityRevalidationStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.areaVisibility || !p.areaVisibilityOptions->profile)
    throw std::invalid_argument(
        "Renderer has no retained area-visibility profiling");
  if (!p.slots[frame.slot].areaVisibilityActive)
    return {};
  return p.areaVisibility->revalidationStatistics(frame.slot);
}
std::array<double, 6>
VulkanBackend::readAreaVisibilityStageMilliseconds(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.areaVisibility || !p.areaVisibilityOptions->profile)
    throw std::invalid_argument(
        "Renderer has no retained area-visibility profiling");
  std::array<double, 6> result{};
  if (!p.slots[frame.slot].areaVisibilityActive)
    return result;
  const auto timestamps = p.areaVisibility->stageTimestamps(frame.slot);
  const uint64_t mask = p.timestampBits == 64
                            ? UINT64_MAX
                            : ((uint64_t(1) << p.timestampBits) - 1);
  for (size_t i = 0; i < result.size(); ++i)
    result[i] = double((timestamps[i + 1] - timestamps[i]) & mask) *
                p.timestampPeriod / 1e6;
  result[4] -=
      double((timestamps[8] - timestamps[7]) & mask) * p.timestampPeriod / 1e6;
  return result;
}
detail::DiffuseIrradianceField::Snapshot
VulkanBackend::readDiffuseIrradiance(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.diffuseIrradiance)
    throw std::invalid_argument("Renderer has no diffuse irradiance field");
  if (!p.slots[frame.slot].diffuseIrradianceActive)
    return {};
  return p.diffuseIrradiance->snapshot(frame.slot);
}
detail::DiffuseReceiverCache::Statistics
VulkanBackend::readDiffuseReceiverStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.diffuseReceivers)
    throw std::invalid_argument("Renderer has no diffuse receiver cache");
  if (!p.slots[frame.slot].diffuseIrradianceActive)
    return {};
  return p.diffuseReceivers->statistics(frame.slot);
}
std::array<uint32_t, 4>
VulkanBackend::readDiffuseResolveStatistics(Frame frame) {
  waitView(frame);
  auto &p = *impl;
  if (!p.diffuseReceiverResolve)
    throw std::invalid_argument("Renderer has no diffuse receiver resolve");
  if (!p.slots[frame.slot].diffuseResolveActive)
    return {};
  return p.diffuseReceiverResolve->statistics(frame.slot);
}
FrameView VulkanBackend::waitView(Frame frame) {
  auto &p = *impl;
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  if (frame.slot >= frameCount || !frame.serial ||
      p.slots[frame.slot].serial != frame.serial ||
      frame.serial <= p.viewSwitchSerial)
    throw std::invalid_argument("Expired frame token");
  auto &s = p.slots[frame.slot];
  // Completion belongs to this submission, not to a particular consumer.
  // Keep token validation above this cache and publish only after both native
  // calls succeed. Retention/export can then reuse an earlier wait's result.
  if (s.completedSerial != frame.serial) {
    check(vkWaitForFences(p.device, 1, &s.fence, VK_TRUE, UINT64_MAX));
    if (p.packedInstanceUploads)
      p.packedInstanceUploads->retireUploadSources(frame.slot);
    p.observePackedCompletion(s);
    if (s.materials)
      s.materials->storage->retireUpload();
    if (s.cameraWorkActive && p.profileCull)
      p.cameraWork->report(frame.slot);
    if (s.regionalActive && p.regionalScene->profiling())
      p.regionalScene->report(frame.slot, s.serial);
#ifdef OVR_VULKAN_MESH
    if (s.regionalActive && p.meshScene)
      p.meshScene->report(frame.slot, s.serial);
#endif
    if (s.wireframeWorkActive && p.profileCull)
      p.wireframeWork->report(frame.slot);
    if (p.environmentProbes)
      p.environmentProbes->report(frame.slot);
    if (s.adaptiveShadingActive)
      p.adaptiveShading->report(frame.slot, s.serial);
    if (p.skyVisibility)
      p.skyVisibility->report(frame.slot, s.serial);
    if (p.surfaceGroupProfile)
      p.surfaceGroupProfile->report(frame.slot, s.serial);
    p.readGpuTimings(frame.slot);
    const uint64_t mask = p.timestampBits == 64 ? UINT64_MAX
        : ((uint64_t(1) << p.timestampBits) - 1);
    if (s.areaVisibilityActive && p.areaVisibilityOptions->profile) {
      const auto counts = p.areaVisibility->statistics(frame.slot);
      const auto connections =
          p.areaVisibility->connectionStatistics(frame.slot);
      const auto refinements =
          p.areaVisibility->revalidationStatistics(frame.slot);
      const auto stage = p.areaVisibility->stageTimestamps(frame.slot);
      std::array<double, 6> costs{};
      for (size_t i = 0; i < costs.size(); ++i)
        costs[i] =
            double((stage[i + 1] - stage[i]) & mask) * p.timestampPeriod / 1e6;
      const double demandMs =
          double((stage[8] - stage[7]) & mask) * p.timestampPeriod / 1e6;
      costs[4] -= demandMs;
      std::fprintf(
          stderr,
          "OVRAREAVISIBILITY serial=%llu patches=%u changed=%u unknown=%u "
          "fresh=%u hits=%u misses=%u uncertain=%u full=%u invalidated=%u "
          "preserved=%u granted=%u full-source=%u uv-candidates=%u "
          "bounds-rejected=%u refined-connections=%u witness-preserved=%u "
          "snapshot=%.6f maintenance=%.6f revalidation-dispatch=%.6f "
          "revalidation=%.6f fresh-dispatch=%.6f sampling=%.6f\n",
          static_cast<unsigned long long>(s.serial), connections[0], counts[6],
          counts[4], counts[8], counts[9], counts[10], counts[11], counts[12],
          connections[1], connections[2], connections[4], refinements[0],
          refinements[1], refinements[2], refinements[3], refinements[4],
          costs[0], costs[1], costs[2], costs[3], costs[4], costs[5]);
      std::fprintf(stderr, "OVRAREAAPPROX serial=%llu bounded-requests=%u\n",
                   static_cast<unsigned long long>(s.serial), refinements[5]);
      const auto demand = p.areaVisibility->demandStatistics(frame.slot);
      std::fprintf(stderr,
                   "OVRAREADEMAND serial=%llu nodes=%u requests=%u "
                   "unresolved=%u ms=%.6f\n",
                   static_cast<unsigned long long>(s.serial), demand[0],
                   demand[1], demand[2], demandMs);
    }
    if (s.diffuseVisibilityActive && p.diffuseVisibility->timing()) {
      const auto times = p.diffuseVisibility->timings(frame.slot);
      std::fprintf(stderr,
                   "OVRGIVISIBILITYSTAGES serial=%llu queued=%u "
                   "initial_ms=%.6f fresh_ms=%.6f\n",
                   static_cast<unsigned long long>(s.serial),
                   unsigned(p.diffuseVisibility->queued()), times[0], times[1]);
    }
    if (s.diffuseVisibilityActive && p.diffuseVisibility->profiling()) {
      const auto stats = p.diffuseVisibility->statistics(frame.slot);
      std::fprintf(
          stderr,
          "OVRGIVISIBILITYREUSE serial=%llu fresh=%u reused=%u dirty=%u\n",
          static_cast<unsigned long long>(s.serial), stats[0], stats[1],
          stats[2]);
    }
    if (p.environmentCaptureChanges.active[frame.slot] &&
        p.environmentCaptureChanges.report[frame.slot]) {
      const auto &parameters =
          p.environmentCaptureChanges.parameters[frame.slot];
      const auto *counts = static_cast<const uint32_t *>(
          p.environmentCaptureChanges.readback[frame.slot].mapped);
      uint64_t fieldTexels = 0, sourceTexels = 0;
      uint32_t fieldViews = 0, sourceViews = 0;
      for (uint32_t i = 0; i < parameters[2]; ++i) {
        fieldTexels += counts[i];
        fieldViews += counts[i] != 0;
      }
      for (uint32_t i = parameters[2]; i < parameters[2] + parameters[6]; ++i) {
        sourceTexels += counts[i];
        sourceViews += counts[i] != 0;
      }
      std::fprintf(stderr,
                   "OVRENVCHANGES serial=%llu previous=%u field_views=%u "
                   "field_dirty_views=%u field_dirty_texels=%llu "
                   "source_views=%u source_dirty_views=%u "
                   "source_dirty_texels=%llu snapshot_bytes=%llu\n",
                   static_cast<unsigned long long>(s.serial), parameters[3],
                   parameters[2], fieldViews,
                   static_cast<unsigned long long>(fieldTexels), parameters[6],
                   sourceViews, static_cast<unsigned long long>(sourceTexels),
                   static_cast<unsigned long long>(
                       p.environmentCaptureChanges.snapshotBytes));
    }
    if (p.timestampsPerFrame == Impl::profileTimestampCount &&
        s.environmentOcclusionCount) {
      const auto *commands = static_cast<const VkDrawIndexedIndirectCommand *>(
          s.environmentCapture.indirect.mapped);
      uint32_t culled = 0;
      for (uint32_t i = 0; i < s.environmentOcclusionCount; ++i) {
        if (!commands[i].instanceCount)
          ++culled;
      }
      std::fprintf(stderr,
                   "OVRENVOCCLUSION serial=%llu commands=%u culled=%u\n",
                   static_cast<unsigned long long>(s.serial),
                   s.environmentOcclusionCount, culled);
    }
    if (p.profileShadowWork && p.boundedVisibility) {
      uint64_t pixels = 0, invocations = 0;
      std::array<uint64_t, OVR_SHADOW_SAMPLE_COUNTERS> sampleCounts{};
      const auto *words =
          static_cast<const uint32_t *>(s.shadowWorkReadback.mapped);
      for (const uint32_t slot : s.shadowWorkSlots) {
        const auto *work = words + size_t(slot) * OVR_VISIBILITY_WORK_WORDS;
        pixels += uint64_t(work[6]) * work[7];
        invocations += uint64_t(work[0]) * work[1] * 64;
        if (p.profileShadowSamples)
          for (uint32_t i = 0; i < OVR_SHADOW_SAMPLE_COUNTERS; ++i)
            sampleCounts[i] +=
                uint64_t(work[OVR_SHADOW_SAMPLE_COUNTER_OFFSET + 2 * i]) |
                (uint64_t(work[OVR_SHADOW_SAMPLE_COUNTER_OFFSET + 2 * i + 1])
                 << 32);
      }
      const uint64_t possible =
          uint64_t(p.width) * p.height * s.shadowWorkSlots.size();
      std::fprintf(stderr,
                   "OVRSHADOWWORK serial=%llu lights=%zu possible_pixels=%llu "
                   "scheduled_pixels=%llu scheduled_invocations=%llu\n",
                   static_cast<unsigned long long>(s.serial),
                   s.shadowWorkSlots.size(),
                   static_cast<unsigned long long>(possible),
                   static_cast<unsigned long long>(pixels),
                   static_cast<unsigned long long>(invocations));
      if (p.profileShadowSamples) {
        std::fprintf(
            stderr,
            p.areaShadowSoftware
                ? "OVRSHADOWCONNECTIONS serial=%llu evaluations=%llu "
                  "proposals=%llu rejected_cosines=%llu connections=%llu "
                  "instance_nodes=%llu mesh_nodes=%llu lit_results=%llu "
                  "partial_results=%llu triangle_tests=%llu "
                  "singular_triangle_tests=%llu opacity_queries=%llu "
                  "zero_weight_results=%llu\n"
                : "OVRSHADOWSAMPLES serial=%llu evaluations=%llu searches=%llu "
                  "wide_searches=%llu raw_queries=%llu pcf_queries=%llu "
                  "no_blocker_searches=%llu lit_results=%llu "
                  "partial_results=%llu narrow_single_face=%llu "
                  "wide_single_face=%llu filter_single_face=%llu "
                  "filtered_origins=%llu\n",
            static_cast<unsigned long long>(s.serial),
            static_cast<unsigned long long>(sampleCounts[0]),
            static_cast<unsigned long long>(sampleCounts[1]),
            static_cast<unsigned long long>(sampleCounts[2]),
            static_cast<unsigned long long>(sampleCounts[3]),
            static_cast<unsigned long long>(sampleCounts[4]),
            static_cast<unsigned long long>(sampleCounts[5]),
            static_cast<unsigned long long>(sampleCounts[6]),
            static_cast<unsigned long long>(sampleCounts[7]),
            static_cast<unsigned long long>(sampleCounts[8]),
            static_cast<unsigned long long>(sampleCounts[9]),
            static_cast<unsigned long long>(sampleCounts[10]),
            static_cast<unsigned long long>(sampleCounts[11]));
      }
    }
    if (s.shadowReuseRecorded && p.profileShadowReuse) {
      const auto *words =
          static_cast<const uint32_t *>(s.shadowReuseReadback.mapped);
      std::array<uint64_t, OVR_SHADOW_REUSE_COUNTERS> counts{};
      for (size_t i = 0; i < counts.size(); ++i)
        counts[i] = uint64_t(words[2 * i]) | (uint64_t(words[2 * i + 1]) << 32);
      std::fprintf(
          stderr,
          "OVRSHADOWREUSE serial=%llu eligible_frame=%u fallback_reasons=%u "
          "evaluations=%llu eligible_receivers=%llu certified=%llu "
          "dirty_queries=%llu mismatches=%llu raw_queries=%llu "
          "pcf_queries=%llu certified_raw=%llu certified_pcf=%llu "
          "changed_texels=%llu changed_blocks=%llu equal_receivers=%llu\n",
          static_cast<unsigned long long>(s.serial),
          unsigned(s.shadowReuseReasons == 0), s.shadowReuseReasons,
          static_cast<unsigned long long>(counts[0]),
          static_cast<unsigned long long>(counts[1]),
          static_cast<unsigned long long>(counts[2]),
          static_cast<unsigned long long>(counts[3]),
          static_cast<unsigned long long>(counts[4]),
          static_cast<unsigned long long>(counts[5]),
          static_cast<unsigned long long>(counts[6]),
          static_cast<unsigned long long>(counts[7]),
          static_cast<unsigned long long>(counts[8]),
          static_cast<unsigned long long>(counts[9]),
          static_cast<unsigned long long>(counts[10]),
          static_cast<unsigned long long>(counts[11]));
    }
    if (s.shadowReuseRecorded && p.profileShadowTiles) {
      const auto *words =
          static_cast<const uint32_t *>(s.shadowReuseReadback.mapped);
      std::array<uint64_t, OVR_SHADOW_TILE_COUNTERS> counts{};
      for (size_t i = 0; i < counts.size(); ++i)
        counts[i] = uint64_t(words[2 * i]) | (uint64_t(words[2 * i + 1]) << 32);
      std::fprintf(
          stderr,
          "OVRSHADOWTILES serial=%llu eligible_frame=%u fallback_reasons=%u "
          "considered=%llu scheduled=%llu retained=%llu receiver_dirty=%llu "
          "dependency_dirty=%llu fallback=%llu extent_rejected=%llu "
          "changed_texels=%llu changed_blocks=%llu equal_receivers=%llu\n",
          static_cast<unsigned long long>(s.serial),
          unsigned(s.shadowReuseReasons == 0), s.shadowReuseReasons,
          static_cast<unsigned long long>(counts[OVR_SHADOW_TILE_CONSIDERED]),
          static_cast<unsigned long long>(counts[OVR_SHADOW_TILE_SCHEDULED]),
          static_cast<unsigned long long>(counts[OVR_SHADOW_TILE_RETAINED]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_TILE_RECEIVER_DIRTY]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_TILE_DEPENDENCY_DIRTY]),
          static_cast<unsigned long long>(counts[OVR_SHADOW_TILE_FALLBACK]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_TILE_EXTENT_REJECTED]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_REUSE_CHANGED_TEXELS]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_REUSE_CHANGED_BLOCKS]),
          static_cast<unsigned long long>(
              counts[OVR_SHADOW_REUSE_EQUAL_RECEIVERS]));
    }
    if (p.profileSurfaceVisibility && s.surfaceVisibilityActive) {
      const auto stats = p.surfaceVisibility->statistics(frame.slot);
      std::fprintf(
          stderr,
          "OVRSURFACEVISIBILITY serial=%llu pixels=%llu lit=%llu "
          "diffuse_needed=%llu diffuse_reused=%llu specular_needed=%llu "
          "specular_reused=%llu coat_needed=%llu coat_reused=%llu "
          "diffuse_history=%llu specular_history=%llu coat_history=%llu "
          "queue_entries=%llu queue_invocations=%llu\n",
          static_cast<unsigned long long>(s.serial),
          static_cast<unsigned long long>(stats.pixels),
          static_cast<unsigned long long>(stats.lit),
          static_cast<unsigned long long>(stats.needed[0]),
          static_cast<unsigned long long>(stats.reused[0]),
          static_cast<unsigned long long>(stats.needed[1]),
          static_cast<unsigned long long>(stats.reused[1]),
          static_cast<unsigned long long>(stats.needed[2]),
          static_cast<unsigned long long>(stats.reused[2]),
          static_cast<unsigned long long>(stats.historyAccepted[0]),
          static_cast<unsigned long long>(stats.historyAccepted[1]),
          static_cast<unsigned long long>(stats.historyAccepted[2]),
          static_cast<unsigned long long>(stats.queueEntries),
          static_cast<unsigned long long>(stats.queueInvocations));
      if (p.surfaceMaterialPrepared && !p.rayVisibilityRequested)
        for (unsigned stage = 0; stage < stats.traversal.size(); ++stage) {
          std::fprintf(stderr, "OVRENVTRAVERSAL serial=%llu stage=%u",
                       static_cast<unsigned long long>(s.serial), stage);
          for (unsigned i = 0; i < stats.traversal[stage].size(); ++i)
            std::fprintf(
                stderr, " %s=%llu", detail::environmentTraversalNames[i],
                static_cast<unsigned long long>(stats.traversal[stage][i]));
          std::fputc('\n', stderr);
        }
    }
    // GPU camera depth is reversed; public frame readback retains the
    // forward [0,1] convention (including 1 for the clear value). Keep the
    // on-device motion buffer reversed for history correspondence, and only
    // convert its optional host copy.
    if (s.captureDepth) {
      auto *depth = static_cast<float *>(s.depthReadback.mapped);
      for (size_t i = 0, count = size_t(p.outputWidth) * p.outputHeight;
           i < count; ++i)
        depth[i] = 1.f - depth[i];
    }
    if (s.captureMotion) {
      auto *motion = static_cast<MotionVector *>(s.motionReadback.mapped);
      for (size_t i = 0, count = size_t(p.outputWidth) * p.outputHeight;
           i < count; ++i)
        if (motion[i].valid > 0)
          motion[i].previousDepth = 1.f - motion[i].previousDepth;
    }
    s.completedSerial = frame.serial;
  }
  FrameView result;
  result.gpuMilliseconds = s.gpuMilliseconds;
  if (s.capture)
    result.rgba = {static_cast<const uint8_t *>(s.readback.mapped),
                   size_t(p.outputWidth) * p.outputHeight * 4};
  if (s.captureDepth)
    result.depth = {static_cast<const float *>(s.depthReadback.mapped),
                    size_t(p.outputWidth) * p.outputHeight};
  if (s.captureMotion)
    result.motion = {static_cast<const MotionVector *>(s.motionReadback.mapped),
                     size_t(p.outputWidth) * p.outputHeight};
  return result;
}

} // namespace ovr
