// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

namespace ovr {
// After the shadow pass: probe sources read this frame's sun cascades (H25).
void VulkanBackend::Impl::FrameRecording::recordDiffuseUpdate() {
  stampPass(73); // GI start (gpu_timing.cpp)
  if (diffuseActive) {
    labelPass("Budgeted diffuse irradiance update");
    const VkDescriptorSet inputs[]{s.lightingSet, textureSet,
                                   s.environmentSet,
                                   p.softwareScene->descriptors(slot)};
    const bool dependencies = p.diffuseIrradiance->updatesDependencies();
    if (p.diffuseReceivers && p.diffuseIrradiance->resetsPlacement())
      p.diffuseReceivers->invalidate();
    p.diffuseIrradiance->record(
        s.cmd, inputs, slot,
        p.timestampsPerFrame == Impl::profileTimestampCount ? p.queries
                                                            : VK_NULL_HANDLE,
        queryBase + 25, request.indirectUpdateBudget);
    if (p.diffuseReceivers) {
      labelPass("Retained diffuse receiver connections");
      p.diffuseReceivers->record(s.cmd, inputs, dependencies);
    }
  } else {
    stampPass(25);
    stampPass(26);
    stampPass(27);
  }
  stampPass(24);
}
void VulkanBackend::Impl::FrameRecording::recordEnvironmentAndClusters() {
  // Preserve the existing pass boundaries while accounting for earlier uploads
  // separately. Bottom-of-pipe includes their completed compute/transfer work;
  // a top-of-pipe timestamp here could run before composition has finished.
  if (p.queries && p.timestampsPerFrame == Impl::profileTimestampCount)
    stampPass(0);
  if (s.materials)
    s.materials->storage->recordUpload(s.cmd);
  if (rayActive || skyActive) {
    labelPass("Visibility acceleration structures");
    if (p.softwareScene) {
        if (softwareSceneActive) p.softwareScene->record(s.cmd, slot);
    } else
        p.rayScene->record(s.cmd, slot);
    if (p.softwareScene && p.rayScene &&
        (p.rayScene->giTraversal() || (p.areaRaysBesideGi() && areaRayWork)))
        p.rayScene->record(s.cmd, slot);
  }
  stampPass(23);
  if (areaVisibilityActive && !p.areaVisibilityOptions->currentDemand)
    recordAreaVisibility();
  if (environmentVisibility && !p.rayVisibilityRequested &&
      refreshEnvironment) {
    labelPass("Environment depth and hierarchy");
    p.recordEnvironmentField(s, fieldParameters, instances, draws,
                             selectiveEnvironment
                                 ? std::span<const VkRect2D>(environmentRegions)
                                 : std::span<const VkRect2D>{},
                             softwareDepthActive);
  }
  stampPass(1);
  if (environmentVisibility) {
    labelPass("Environment importance sampling");
    p.recordEnvironmentSampling(s.cmd, s.lightingSet, s.environmentSet);
  }
  stampPass(2);
  if (environmentVisibility) {
    labelPass("Environment source depth");
    if (!p.rayVisibilityRequested)
      p.recordEnvironmentSourceDepth(s.cmd, s.instances.handle, instances.size());
  }
  stampPass(3);
  stampPass(20);
  if (refreshEnvironmentProbes) {
    labelPass("Environment probe integration");
    p.environmentProbes->record(
        s.cmd, p.layout, {s.lightingSet, textureSet, s.environmentSet},
        fieldParameters.probeCounts, fullEnvironmentProbes, slot);
  }
  stampPass(21);
  if (s.environmentShadingSet)
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 2,
                            1, &s.environmentShadingSet, 0, nullptr);
  if (environmentVisibility && p.environmentCaptureChanges.active[slot]) {
    labelPass("Environment capture content comparison");
    p.recordEnvironmentCaptureChanges(
        s.cmd, slot, refreshEnvironment || p.environmentField.sourceRebuild);
  }
  labelPass("Light clusters");
  if (rebuildClusters) {
    // Enough independent work for wide footprints even with a few lights.
    // Many-light scenes retain one group per light instead of multiplying
    // their dispatch size. Bounds and cell coverage remain GPU generated.
    const uint32_t localLightCount = clusters.counts[0] - clusters.counts[1];
    const uint32_t groupsPerLight =
        std::clamp((512u + localLightCount - 1) / localLightCount, 1u, 64u);
    vkCmdFillBuffer(s.cmd, s.clusterCounts.handle, 0, clusterCount * 4, 0);
    const VkDeviceSize globalOffset =
        (8 * clusterCount + (clusterCount + 255) / 256 + 1) * 4;
    vkCmdFillBuffer(s.cmd, s.clusterCounts.handle, globalOffset, 8, 0);
    auto clusterBarrier =
        [&](VkPipelineStageFlags2 src, VkAccessFlags2 srcAccess,
            VkPipelineStageFlags2 dst, VkAccessFlags2 dstAccess) {
          VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
          b.srcStageMask = src;
          b.srcAccessMask = srcAccess;
          b.dstStageMask = dst;
          b.dstAccessMask = dstAccess;
          VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
          dep.memoryBarrierCount = 1;
          dep.pMemoryBarriers = &b;
          vkCmdPipelineBarrier2(s.cmd, &dep);
        };
    clusterBarrier(VK_PIPELINE_STAGE_2_TRANSFER_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT,
                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0,
                            1, &s.lightingSet, 0, nullptr);
    if (p.clusterBoundsPipeline && p.shadowCellsEnabled()) {
      // Each cell's world bounds for the per-cell shadow test (H56).
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.clusterBoundsPipeline);
      vkCmdDispatch(s.cmd, uint32_t((clusterCount + 63) / 64), 1, 1);
      clusterBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_WRITE_BIT,
                     VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                     VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
    }
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.clusterCountPipeline);
    vkCmdDispatch(s.cmd, localLightCount, groupsPerLight, 1);
    auto computeBarrier = [&] {
      clusterBarrier(
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
    };
    computeBarrier();
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.clusterPrefixPipeline);
    vkCmdDispatch(s.cmd, uint32_t((clusterCount + 255) / 256), 1, 1);
    computeBarrier();
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.clusterGroupsPipeline);
    vkCmdDispatch(s.cmd, 1, 1, 1);
    clusterBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT,
                   VK_PIPELINE_STAGE_2_TRANSFER_BIT |
                       VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_TRANSFER_READ_BIT |
                       VK_ACCESS_2_SHADER_READ_BIT |
                       VK_ACCESS_2_SHADER_WRITE_BIT);
    {
      // Report the assignment total for sizing the next frame's index list.
      const auto groups = (clusterCount + 255) / 256;
      const VkBufferCopy total{VkDeviceSize(2 * clusterCount + groups) * 4, 0, 4};
      vkCmdCopyBuffer(s.cmd, s.clusterCounts.handle, s.clusterTotal.handle, 1, &total);
      clusterBarrier(VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                     VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
      s.clusterTotalCells = clusterCount;
    }
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.clusterPipeline);
    vkCmdDispatch(s.cmd, localLightCount, groupsPerLight, 1);
    // Sorting the stored indices is sufficient. Every implicit index is
    // larger than every explicit one, and is read last by rank.
    if (p.directSamples()) {
      computeBarrier();
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                        p.clusterSortPipeline);
      constexpr uint32_t groupsX = 256;
      vkCmdDispatch(s.cmd, groupsX,
                    uint32_t((clusterCount + groupsX - 1) / groupsX), 1);
    }
    clusterBarrier(
        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_WRITE_BIT,
        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_READ_BIT);
  }
  stampPass(4);
  labelPass("Direct shadow maps");
}

void VulkanBackend::Impl::FrameRecording::recordAreaVisibility() {
  labelPass("Retained area visibility maintenance and bounded connections");
  const VkDescriptorSet inputs[]{s.lightingSet, textureSet,
                                 p.softwareScene->descriptors(slot)};
  const detail::AreaVisibilitySurface surface{p.surfaceBuffer->set(slot),
                                              matrix,
                                              uint32_t(p.vertexCount),
                                              p.width,
                                              p.height,
                                              p.splitVertices};
  p.areaVisibility->record(s.cmd, slot, inputs, surface);
}

} // namespace ovr
