// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

#include <cstring>

namespace ovr {
void VulkanBackend::Impl::FrameRecording::recordReceivers() {
  // Produce identities once, before visibility, then retain their depth for
  // final shading. Cached shadows and material shading reconstruct the same
  // winning triangle instead of mixing interpolation methods.
  if (surfaceResolve)
    recordSurfaceIdentity();
  stampPass(33);
  if (skyActive) {
    labelPass("Diffuse sky receiver visibility");
    const std::array<VkDescriptorSet, 5> inputs{
        s.lightingSet, textureSet, s.environmentSet,
        p.softwareScene->descriptors(slot), p.surfaceBuffer->set(slot)};
    const std::array<VkDescriptorSetLayout, 5> layouts{
        p.lightingLayout, p.textureLayout, p.environmentField.layout,
        p.softwareScene->layout(), p.surfaceBuffer->layout()};
    p.skyVisibility->record(
        s.cmd, slot, layouts, inputs, matrix.data(), uint32_t(p.vertexCount),
        p.splitVertices, p.serial + 1, p.shadowScene.revision,
        p.shadowScene.changesFromRevision, p.shadowScene.allChanged,
        p.shadowScene.changedBounds);
  }
  stampPass(34);
  if (areaVisibilityActive && p.areaVisibilityOptions->currentDemand)
    recordAreaVisibility();
  labelPass("Visibility receivers");
  if (rebuildReceivers && surfaceResolve && p.samples == VK_SAMPLE_COUNT_1_BIT) {
    for (auto *target : {&p.visibilityTargets.current().position,
                         &p.visibilityTargets.current().normal})
      p.barrier(s.cmd, target->handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
                    VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    const auto surfaceSet = p.surfaceBuffer->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                            p.surfaceReceiverLayout, 0, 1, &s.lightingSet, 0,
                            nullptr);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                            p.surfaceReceiverLayout, 4, 1, &surfaceSet, 0,
                            nullptr);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.surfaceReceiverPipeline);
    const uint32_t geometry[]{0, uint32_t(p.vertexCount),
                              uint32_t(p.splitVertices), 0};
    vkCmdPushConstants(s.cmd, p.surfaceReceiverLayout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, 64, matrix.data());
    vkCmdPushConstants(s.cmd, p.surfaceReceiverLayout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 64, sizeof(geometry),
                       geometry);
    vkCmdDispatch(s.cmd, (p.width + 7) / 8, (p.height + 7) / 8, 1);
    for (auto *target : {&p.visibilityTargets.current().position,
                         &p.visibilityTargets.current().normal})
      p.barrier(s.cmd, target->handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_GENERAL,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  } else if (rebuildReceivers && surfaceResolve) {
    // Preserve all covered surfaces for the existing per-sample shadow table.
    // The finalized ID buffer already owns geometry selection and coverage;
    // reconstruct each distinct triangle once instead of rasterizing it again.
    VkRenderingAttachmentInfo receivers[2]{};
    for (uint32_t i = 0; i < 2; ++i) {
      auto &target = i ? p.visibilityTargets.current().normal
                       : p.visibilityTargets.current().position;
      p.barrier(s.cmd, target.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
      receivers[i] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      receivers[i].imageView = target.view;
      receivers[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
      receivers[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
      receivers[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    }
    VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
    info.renderArea.extent = {p.width, p.height};
    info.layerCount = 1;
    info.colorAttachmentCount = 2;
    info.pColorAttachments = receivers;
    vkCmdBeginRendering(s.cmd, &info);
    const VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0, 1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &info.renderArea);
    const auto identities = p.surfaceBuffer->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                            p.surfaceReceiverLayout, 0, 1, &s.lightingSet, 0, nullptr);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                            p.surfaceReceiverLayout, 4, 1, &identities, 0, nullptr);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.surfaceReceiverPipeline);
    vkCmdPushConstants(s.cmd, p.surfaceReceiverLayout, graphicsPushStages, 0, 64, matrix.data());
    uint32_t geometry[]{0, uint32_t(p.vertexCount), uint32_t(p.splitVertices), 0};
    for (uint32_t sample = 0; sample < 4; ++sample) {
      geometry[0] = sample;
      vkCmdPushConstants(s.cmd, p.surfaceReceiverLayout, graphicsPushStages,
                         64, sizeof(geometry), geometry);
      vkCmdDraw(s.cmd, 3, 1, 0, 0);
    }
    vkCmdEndRendering(s.cmd);
    // This fullscreen pipeline has static raster state. Its bind invalidates
    // the dynamic values cached for subsequent direct geometry draws.
    sidednessKnown = false;
    for (auto *target : {&p.visibilityTargets.current().position,
                         &p.visibilityTargets.current().normal})
      p.barrier(s.cmd, target->handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  } else if (rebuildReceivers) {
    // The receiver pair is also sampled by 4x material shading to choose the
    // matching coverage sample. Order replacement after every prior reader,
    // including submissions using another frame slot, before discarding it.
    for (auto *target : {&p.visibilityTargets.current().position,
                         &p.visibilityTargets.current().normal})
      p.barrier(s.cmd, target->handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
                    VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    // This slot has retired. Borrow its depth attachment for receiver coverage;
    // the color pass discards it after an explicit depth-write dependency.
    auto &receiverDepthTarget =
        p.samples == VK_SAMPLE_COUNT_1_BIT ? s.depth : s.multisampleDepth;
    p.barrier(s.cmd, receiverDepthTarget.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_NONE, 0,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    VkRenderingAttachmentInfo receivers[2]{};
    for (uint32_t i = 0; i < 2; ++i) {
      receivers[i] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      receivers[i].imageView =
          i ? p.visibilityTargets.current().normal.view
            : p.visibilityTargets.current().position.view;
      receivers[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
      receivers[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
      receivers[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    }
    VkRenderingAttachmentInfo receiverDepth{
        VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    receiverDepth.imageView = receiverDepthTarget.view;
    receiverDepth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    receiverDepth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    receiverDepth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    receiverDepth.clearValue.depthStencil = {0, 0};
    VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
    info.renderArea = {{0, 0}, {p.width, p.height}};
    info.layerCount = 1;
    info.colorAttachmentCount = 2;
    info.pColorAttachments = receivers;
    info.pDepthAttachment = &receiverDepth;
    vkCmdBeginRendering(s.cmd, &info);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &info.renderArea);
    if (p.indexCount) {
      VkDescriptorSet sets[]{s.lightingSet, textureSet};
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              0, 2, sets, 0, nullptr);
      p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
      vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                         matrix.data());
      VkPipeline current{};
      for (auto draw : opaqueDraws) {
        const auto selected =
            hasOpacity && needsOpacity(draw.firstInstance)
                ? scenePipelines.visibilityOpacityPrepass
                : scenePipelines.visibilityPrepass;
        if (selected != current) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          current = selected;
        }
        drawIndexed(draw);
      }
    }
    vkCmdEndRendering(s.cmd);
    for (auto *target : {&p.visibilityTargets.current().position,
                         &p.visibilityTargets.current().normal})
      p.barrier(s.cmd, target->handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  }
  stampPass(6);
  labelPass("Rectangle visibility");
  if (rebuildVisibility) {
    if (!p.visibilityTablesInitialized) {
      VkBufferCopy copy{0, 0, sizeof(detail::LightingTables)};
      vkCmdCopyBuffer(s.cmd, p.lightingData.handle, p.visibilityData.handle, 1,
                      &copy);
    }
    auto visibilityBarrier = [&](VkPipelineStageFlags2 src,
                                 VkAccessFlags2 access,
                                 VkPipelineStageFlags2 dst,
                                 VkAccessFlags2 dstAccess) {
      VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
      barrier.srcStageMask = src;
      barrier.srcAccessMask = access;
      barrier.dstStageMask = dst;
      barrier.dstAccessMask = dstAccess;
      barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
          VK_QUEUE_FAMILY_IGNORED;
      barrier.buffer = p.visibilityData.handle;
      barrier.size = VK_WHOLE_SIZE;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.bufferMemoryBarrierCount = 1;
      dependency.pBufferMemoryBarriers = &barrier;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
    };
    visibilityBarrier(
        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
            VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT |
            VK_PIPELINE_STAGE_2_COPY_BIT,
        VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
            VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT |
            VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
            (s.shadowReuseRecorded ? VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT : 0),
        VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
            (s.shadowReuseRecorded ? VK_ACCESS_2_TRANSFER_WRITE_BIT : 0));
    if (s.shadowReuseRecorded) {
      vkCmdFillBuffer(s.cmd, p.visibilityData.handle,
                      VkDeviceSize(shadowReuseBase) * sizeof(uint32_t),
                      OVR_SHADOW_REUSE_HEADER_WORDS * sizeof(uint32_t), 0);
      visibilityBarrier(VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT,
                        VK_ACCESS_2_TRANSFER_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
      const auto auditLayout = p.shadowReuseAudit->layout();
      const VkDescriptorSet sets[]{s.lightingSet,
                                   p.shadowReuseAudit->descriptors(slot)};
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                              auditLayout, 0, 2, sets, 0, nullptr);
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                        p.shadowReuseAudit->preparePipeline());
      uint32_t phase = 0;
      if (s.shadowReuseReasons == 0) {
        vkCmdPushConstants(s.cmd, auditLayout, VK_SHADER_STAGE_COMPUTE_BIT, 92,
                           sizeof(phase), &phase);
        vkCmdDispatch(s.cmd, OVR_SHADOW_REUSE_BLOCK_COLUMNS,
                      OVR_SHADOW_REUSE_BLOCK_COLUMNS, 1);
        visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
      }
      phase = 1;
      vkCmdPushConstants(s.cmd, auditLayout, VK_SHADER_STAGE_COMPUTE_BIT, 92,
                         sizeof(phase), &phase);
      vkCmdDispatch(s.cmd, (p.width + 7) / 8, (p.height + 7) / 8, 1);
      visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
      if (p.reuseShadowTiles && s.shadowReuseReasons == 0) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                          p.shadowTileWork->satPipeline());
        for (phase = 0; phase < 2; ++phase) {
          vkCmdPushConstants(s.cmd, auditLayout, VK_SHADER_STAGE_COMPUTE_BIT,
                             92, sizeof(phase), &phase);
          vkCmdDispatch(s.cmd, OVR_SHADOW_REUSE_BLOCK_COLUMNS, 1, 1);
          visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                            VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        }
      }
    }
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0,
                            1, &s.lightingSet, 0, nullptr);
    const uint32_t workOffset =
        uint32_t(sizeof(detail::LightingTables) / sizeof(uint32_t) +
                 uint64_t(p.width) * p.height * visibilityCount *
                     (p.samples == VK_SAMPLE_COUNT_4_BIT ? 2 : 1));
    vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 88,
                       sizeof(workOffset), &workOffset);
    if (p.boundedVisibility) {
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                        p.visibilityBoundsPipeline);
      for (const auto &range : visibilityRanges) {
          auto traced = range;
          if (p.combinedAreaShadows()) {
              // Only the span of traced lights: the combined pass scans its lights at every pixel.
              traced = {range[1], range[0]};
              for (uint32_t i = range[0]; i < range[1]; ++i) {
                  const auto &light = shadows.lights[i];
                  // Rectangles with planes, and traced spheres, spots and suns (their slot negated
                  // in shapingCone.w).
                  if ((light.intensityType[3] > 2.5f && light.axisU[3] > 0 &&
                       light.directionOuter[3] >= 1) ||
                      (light.intensityType[3] < 2.5f && light.axisU[3] > 0 &&
                       light.shapingCone[3] <= -1))
                      traced = {std::min(traced[0], i), std::max(traced[1], i + 1)};
              }
              if (traced[0] >= traced[1]) traced = {range[0], range[0]};
          }
          vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 80, sizeof(traced),
                             traced.data());
          vkCmdDispatch(s.cmd, (range[1] - range[0] + 63) / 64, 1, 1);
      }
      visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT |
                            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT |
                            VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    }
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.reuseShadowTiles && !s.shadowReuseRecorded
                          ? p.denseVisibilityPipeline
                          : p.visibilityPipeline);
    if (s.shadowReuseRecorded) {
      const VkDescriptorSet sets[]{s.lightingSet,
                                   p.shadowReuseAudit->descriptors(slot)};
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                              p.shadowReuseAudit->layout(), 0, 2, sets, 0,
                              nullptr);
    }
    // The ms controller (renderer_state.h areaSparseLevel): this slot's last timing has completed
    // (its fence was waited for); time this frame's trace and denoise.
    const bool areaTimed = p.areaRayQueries && p.areaShadowRaySamples && p.areaTemporal;
    if (areaTimed) {
        if (p.areaRayTimed[slot]) {
            uint64_t stamps[2]{};
            if (vkGetQueryPoolResults(p.device, p.areaRayQueries, slot * 2, 2, sizeof(stamps),
                                      stamps, sizeof(uint64_t),
                                      VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
                const uint64_t mask = p.timestampBits >= 64 ? ~0ull : (1ull << p.timestampBits) - 1;
                const float ms =
                    float(double((stamps[1] - stamps[0]) & mask) * p.timestampPeriod / 1e6);
                p.areaRayMilliseconds =
                    p.areaRayMilliseconds > 0 ? .8f * p.areaRayMilliseconds + .2f * ms : ms;
                // Step only after 8 measurements in a row past the budget (or below half of it), so
                // one heavy frame (a structure build, a camera cut) never changes the level; each
                // level is measured afresh.
                const int step =
                    p.areaSparseLevel < 3 && p.areaRayMilliseconds > p.areaShadowBudgetMs ? 1
                    : p.areaSparseLevel > 2 && p.areaRayMilliseconds < .5f * p.areaShadowBudgetMs
                        ? -1
                        : 0;
                p.areaBudgetStreak = step ? p.areaBudgetStreak + 1 : 0;
                if (step && p.areaBudgetStreak >= 8) {
                    p.areaSparseLevel = uint32_t(int(p.areaSparseLevel) + step);
                    p.areaRayMilliseconds = 0;
                    p.areaBudgetStreak = 0;
                }
            }
        }
        vkCmdResetQueryPool(s.cmd, p.areaRayQueries, slot * 2, 2);
        vkCmdWriteTimestamp2(s.cmd, VK_PIPELINE_STAGE_2_NONE, p.areaRayQueries, slot * 2);
        p.areaRayTimed[slot] = true;
    }
    if (p.areaShadowRaySamples) {
        // Scene-probe GI also creates the software scene; hardware rays still trace the ray scene.
        const auto raySet = p.areaShadowSoftware ? p.softwareScene->descriptors(slot)
                                                 : p.rayScene->descriptors(slot);
        const VkPipelineLayout rayLayout = p.areaRayLayout ? p.areaRayLayout : p.layout;
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rayLayout, 1, 1, &textureSet,
                                0, nullptr);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rayLayout, 3, 1, &raySet, 0,
                                nullptr);
        // The environment plane's rays importance-sample the dome from its prepared power table in
        // set 2 (area_shadow_ray.glsl environmentRayVisibility), which the shader declares in any
        // case.
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rayLayout, 2, 1,
                                &s.environmentSet, 0, nullptr);
        const bool environmentImportance = rayEye[3] > 0 && p.environmentField.samplingActive;
        // The top bit asks for the penumbra width beside each raw value, for the denoiser
        // (area_shadow_temporal). The next bit selects one combined plane for every traced
        // rectangle (visibility.comp). Bits 28 and 27: sparse tracing of settled pixels, and of
        // every pixel (the controller's levels 1 and 2), once the denoiser's last results cover
        // these pixels and planes (visibility.comp areaRaySkip).
        const uint32_t sparseLevel =
            p.areaShadowSparse && p.areaTemporal &&
                    p.areaTemporal->continues(p.width, p.height, visibilityCount)
                ? (p.areaSparseFixed >= 0 ? uint32_t(p.areaSparseFixed) : p.areaSparseLevel)
                : 0;
        const uint32_t raySamples =
            p.areaShadowRaySamples | (p.areaTemporal ? 0x80000000u : 0u) |
            (sparseLevel >= 1 ? 0x10000000u : 0u) | (sparseLevel >= 2 ? 0x04000000u : 0u) |
            (sparseLevel >= 3 ? 0x08000000u : 0u) | (p.combinedAreaShadows() ? 0x40000000u : 0u) |
            (p.specularAreaShadows() ? 0x20000000u : 0u) |
            (p.areaSpecularLobe() ? 0x02000000u : 0u) | (environmentImportance ? 0x01000000u : 0u);
        vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 92, sizeof(raySamples),
                           &raySamples);
        // w: the frame serial's bits, which seed a new emitter sample pattern each frame
        // (area_shadow_ray.glsl).
        auto rayPush = rayOrigin;
        const uint32_t serial = uint32_t(p.serial);
        std::memcpy(&rayPush[3], &serial, sizeof(serial));
        vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 96, sizeof(rayPush),
                           rayPush.data());
        vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 112, sizeof(rayEye),
                           rayEye.data());
    }
    // prepareLights bounds the light count to 65535, Vulkan's guaranteed
    // minimum dispatch-Z limit. Each workgroup writes a distinct light slot.
    for (const auto &range : visibilityRanges) {
        // A combined plane traces all its lights in one full-frame dispatch.
        if ((p.boundedVisibility && !p.combinedAreaShadows()) ||
            (p.reuseShadowTiles && s.shadowReuseRecorded)) {
            for (uint32_t i = range[0]; i < range[1]; ++i) {
                const auto &light = shadows.lights[i];
                if (light.intensityType[3] <= 2.5f || light.axisU[3] <= 0 ||
                    light.directionOuter[3] < 1)
                    continue;
                const uint32_t one[]{i, i + 1};
                vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 80, sizeof(one),
                                   one);
                const uint32_t slot = uint32_t(light.directionOuter[3]) - 1;
                if (p.reuseShadowTiles && s.shadowReuseRecorded) {
                    const auto tileLayout = p.shadowReuseAudit->layout();
                    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                      p.shadowTileWork->classifyPipeline());
                    for (uint32_t phase = 0; phase < 3; ++phase) {
                        vkCmdPushConstants(s.cmd, tileLayout, VK_SHADER_STAGE_COMPUTE_BIT, 92,
                                           sizeof(phase), &phase);
                        vkCmdDispatch(s.cmd, phase == 1 ? (shadowTileCount + 63) / 64 : 1, 1, 1);
                        visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                                              VK_ACCESS_2_SHADER_STORAGE_READ_BIT,
                                          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                                              VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
                                          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                                              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                                              VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
                    }
                    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.visibilityPipeline);
                    vkCmdDispatchIndirect(
                        s.cmd, p.visibilityData.handle,
                        (VkDeviceSize(shadowTileQueueBase) +
                         slot * (OVR_SHADOW_TILE_QUEUE_HEADER_WORDS + shadowTileCount)) *
                            sizeof(uint32_t));
                    // The next classifier must finish after all writes to retained
                    // records and optional shared counters from this light's work.
                    visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                                      VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
                    continue;
                }
                vkCmdDispatchIndirect(
                    s.cmd, p.visibilityData.handle,
                    (VkDeviceSize(workOffset) + slot * OVR_VISIBILITY_WORK_WORDS) *
                        sizeof(uint32_t));
            }
            continue;
        }
        auto traced = range;
        if (p.combinedAreaShadows()) {
            // Only the span of traced lights: the combined pass scans its lights at every pixel.
            traced = {range[1], range[0]};
            for (uint32_t i = range[0]; i < range[1]; ++i) {
                const auto &light = shadows.lights[i];
                // Rectangles with planes, and traced spheres, spots and suns (their slot negated in
                // shapingCone.w).
                if ((light.intensityType[3] > 2.5f && light.axisU[3] > 0 &&
                     light.directionOuter[3] >= 1) ||
                    (light.intensityType[3] < 2.5f && light.axisU[3] > 0 &&
                     light.shapingCone[3] <= -1))
                    traced = {std::min(traced[0], i), std::max(traced[1], i + 1)};
            }
            if (traced[0] >= traced[1]) traced = {range[0], range[0]};
        }
        vkCmdPushConstants(s.cmd, p.layout, VK_SHADER_STAGE_COMPUTE_BIT, 80, sizeof(traced),
                           traced.data());
        const uint32_t columns = p.visibilityColumns(), rows = p.visibilityRows();
        vkCmdDispatch(s.cmd, (p.width + columns - 1) / columns, (p.height + rows - 1) / rows,
                      (p.areaMultiview || p.areaShadowBatched) ? range[1] - range[0] : 1);
    }
    visibilityBarrier(
        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_COPY_BIT,
        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT,
        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
        VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
    if (p.areaTemporal && p.areaShadowRaySamples) {
        // Denoise this frame's traced rectangle visibility: spatially over each penumbra, then with
        // the reprojected previous frames'.
        labelPass("Area shadow denoising");
        detail::AreaShadowTemporal::Frame temporal;
        temporal.slot = slot;
        temporal.visibility = {p.visibilityData.handle, 0, p.visibilityBytes};
        temporal.firstVisibilityFloat = OVR_LIGHTING_TABLE_FLOATS;
        temporal.receiverPosition = p.visibilityTargets.current().position.view;
        temporal.receiverNormal = p.visibilityTargets.current().normal.view;
        temporal.sampler = p.depthSampler;
        temporal.width = p.width;
        temporal.height = p.height;
        temporal.lights = visibilityCount;
        temporal.serial = uint32_t(p.serial);
        temporal.instances = s.instances.handle;
        temporal.instanceCount = uint32_t(instances.size());
        temporal.viewProjection = matrix;
        temporal.freshPlanes = freshAreaPlanes;
        temporal.environmentPlane = rayEye[3] > 0 ? uint32_t(rayEye[3]) - 1 : ~0u;
        p.areaTemporal->record(s.cmd, temporal);
    }
    if (areaTimed)
        vkCmdWriteTimestamp2(s.cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, p.areaRayQueries,
                             slot * 2 + 1);
    if (!s.shadowWorkSlots.empty()) {
      // Profiling only. Reuse the normal frame fence; never add a host wait.
      visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COPY_BIT,
                        VK_ACCESS_2_TRANSFER_READ_BIT);
      VkBufferCopy copy{VkDeviceSize(workOffset) * sizeof(uint32_t), 0,
                        VkDeviceSize(visibilityCount) *
                            OVR_VISIBILITY_WORK_WORDS * sizeof(uint32_t)};
      vkCmdCopyBuffer(s.cmd, p.visibilityData.handle,
                      s.shadowWorkReadback.handle, 1, &copy);
    }
    if (s.shadowReuseRecorded &&
        (p.profileShadowReuse || p.profileShadowTiles)) {
      visibilityBarrier(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COPY_BIT,
                        VK_ACCESS_2_TRANSFER_READ_BIT);
      VkBufferCopy copy{VkDeviceSize(shadowReuseBase) * sizeof(uint32_t), 0,
                        OVR_SHADOW_REUSE_HEADER_WORDS * sizeof(uint32_t)};
      vkCmdCopyBuffer(s.cmd, p.visibilityData.handle,
                      s.shadowReuseReadback.handle, 1, &copy);
    }
    if (!s.shadowWorkSlots.empty() ||
        (s.shadowReuseRecorded &&
         (p.profileShadowReuse || p.profileShadowTiles))) {
      VkMemoryBarrier2 readback{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
      readback.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
      readback.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
      readback.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
      readback.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.memoryBarrierCount = 1;
      dependency.pMemoryBarriers = &readback;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
    }
  }
  stampPass(7);
  labelPass("AO receivers");
}

void VulkanBackend::Impl::FrameRecording::recordSurfaceIdentity() {
  beginRasterPass(1);
  labelPass("Surface identity raster");
  const bool multisample = p.samples != VK_SAMPLE_COUNT_1_BIT;
  // Retiring this slot protects its own submission, but optional history
  // in a later slot can still sample its IDs/depth. Order those readers
  // before replacement, independently of intervening shadow/AO passes.
  const VkPipelineStageFlags2 historyReaders =
      visibilityHistory ? VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                        : VK_PIPELINE_STAGE_2_NONE;
  const VkAccessFlags2 historyReads =
      visibilityHistory ? VK_ACCESS_2_SHADER_SAMPLED_READ_BIT : 0;
  p.barrier(s.cmd, p.surfaceBuffer->rasterImage(slot), VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            historyReaders, historyReads,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  constexpr auto tests = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                         VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
  auto &rasterDepth = multisample ? s.multisampleDepth : s.depth;
  p.barrier(s.cmd, rasterDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            historyReaders, historyReads, tests,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  if (multisample)
    p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              historyReaders, historyReads, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  VkRenderingAttachmentInfo colors[2]{{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO},
                                       {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO}};
  if (identityAo) {
    p.barrier(s.cmd, s.aoNormal.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_NONE, 0,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    colors[1].imageView = s.aoNormal.view;
    colors[1].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    colors[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    colors[1].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  }
  const auto &idPipelines = identityAo ? scenePipelines.surfaceIdAoPipelines
                                       : scenePipelines.surfaceIdPipelines;
  auto &ids = colors[0];
  ids.imageView = p.surfaceBuffer->rasterView(slot);
  ids.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  ids.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  ids.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  ids.clearValue.color.uint32[0] = ids.clearValue.color.uint32[1] = UINT32_MAX;
  VkRenderingAttachmentInfo idDepth{
      VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  idDepth.imageView = rasterDepth.view;
  idDepth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  idDepth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  idDepth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  idDepth.clearValue.depthStencil = {0, 0};
  if (multisample) {
    idDepth.resolveImageView = s.depth.view;
    idDepth.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    idDepth.resolveMode = VK_RESOLVE_MODE_MAX_BIT;
  }
  VkRenderingInfo idRendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  idRendering.renderArea = {{0, 0}, {p.width, p.height}};
  idRendering.layerCount = 1;
  idRendering.colorAttachmentCount = identityAo ? 2 : 1;
  idRendering.pColorAttachments = colors;
  idRendering.pDepthAttachment = &idDepth;
  vkCmdBeginRendering(s.cmd, &idRendering);
  VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                      1};
  vkCmdSetViewport(s.cmd, 0, 1, &viewport);
  vkCmdSetScissor(s.cmd, 0, 1, &idRendering.renderArea);
  const auto idLayout =
      rasterSurface ? (gpuCamera ? p.materialCameraLayout : p.materialLayout)
      : gpuCamera   ? p.cameraWork->graphicsLayout()
                    : p.layout;
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, idLayout, 1,
                          1, rasterSurface ? &materials->set : &textureSet, 0,
                          nullptr);
  if (p.indexCount) {
    p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
    vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
  }
  vkCmdPushConstants(s.cmd, idLayout, graphicsPushStages, 0, 64, matrix.data());
  VkPipeline current{};
  if (gpuCamera) {
    const auto set = p.cameraWork->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, idLayout, 0,
                            1, &set, 0, nullptr);
    const auto batches = p.cameraWork->batches(slot);
    CameraIndexBinding indexBinding{p,s.cmd};
    for (uint32_t i = 0; i < batches.size(); ++i) {
      const auto &batch = batches[i];
      indexBinding.bind(batch);
      const auto selected =
          rasterSurface ? materials->programs->classes[0].surfaceIdGpu
                        : idPipelines[batch.opacity];
      if (selected != current) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
        current = selected;
      }
      lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
      lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                  : VK_FRONT_FACE_COUNTER_CLOCKWISE;
      vkCmdSetCullMode(s.cmd, lastCull);
      vkCmdSetFrontFace(s.cmd, lastFront);
      sidednessKnown = true;
      const uint32_t first = batch.firstCommand;
      setRasterControl(batch.cull);
      vkCmdPushConstants(s.cmd, idLayout, graphicsPushStages, 64, 4, &first);
      vkCmdDrawIndexedIndirectCount(
          s.cmd, p.cameraWork->commands(slot),
          VkDeviceSize(first) * sizeof(VkDrawIndexedIndirectCommand),
          p.cameraWork->counts(slot), VkDeviceSize(batch.countIndex) * sizeof(uint32_t),
          batch.maxCommands, sizeof(VkDrawIndexedIndirectCommand));
    }
  } else
    for (const auto &draw : opaqueDraws) {
      const auto selected =
          rasterSurface
              ? materials->programs->classes[0].surfaceId
              : idPipelines[hasOpacity && needsOpacity(draw.firstInstance)];
      if (selected != current) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
        current = selected;
      }
      vkCmdPushConstants(s.cmd, idLayout, graphicsPushStages, 64, 4,
                         &draw.firstIndex);
      drawIndexed(draw);
    }
  if (s.regionalActive)
    recordRegionalIdentity();
  vkCmdEndRendering(s.cmd);
  endRasterPass(1);
  p.barrier(s.cmd, p.surfaceBuffer->rasterImage(slot), VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  if (multisample) {
    labelPass("Nearest covered surface identity");
    p.barrier(s.cmd, rasterDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              tests | VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    p.barrier(s.cmd, p.surfaceBuffer->image(slot), VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              historyReaders, historyReads, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    p.surfaceBuffer->resolveIdentities(s.cmd, slot, rasterDepth.view, p.width, p.height);
    // The resolver binds static cull/front-face state. AO and other ordinary
    // draws must re-establish their dynamic state even if its values match.
    sidednessKnown = false;
    p.barrier(s.cmd, p.surfaceBuffer->image(slot), VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    p.barrier(s.cmd, rasterDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
              tests, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                         VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  }
  if (gpuCamera || multisample) {
    VkDescriptorSet sets[]{s.lightingSet, textureSet, s.environmentSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                            3, sets, 0, nullptr);
    if (rayActive || p.diffuseIrradiance) {
      const auto raySet = p.softwareScene ? p.softwareScene->descriptors(slot)
                                          : p.rayScene->descriptors(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              3, 1, &raySet, 0, nullptr);
    }
  }
}

} // namespace ovr
