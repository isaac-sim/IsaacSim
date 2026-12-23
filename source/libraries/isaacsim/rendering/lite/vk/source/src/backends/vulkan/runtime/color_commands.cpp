// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

namespace ovr {
void VulkanBackend::Impl::FrameRecording::recordColor() {
  s.diffuseMaterialTiming = deferredDiffuse;
  // Only deferred material raster has separate ordinary/regional geometry.
  // Other paths retain their entire original query scope as the color tail.
  beginRasterPass(deferredDiffuse ? ColorPrefixPass : ColorTailPass);
  stampPass(10);
  labelPass(surfaceResolve ? "Primary surface setup" : "Primary color setup");
  if (!depthOnly)
    p.barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_NONE, 0,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  const VkPipelineStageFlags2 receiverDepthStages =
      rebuildReceivers ? VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                             VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT
                       : VK_PIPELINE_STAGE_2_NONE;
  const VkAccessFlags2 receiverDepthWrites =
      rebuildReceivers ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT : 0;
  p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            surfaceResolve ? VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL
                           : VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            surfaceResolve ? VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                                 VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
                                 VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT
            : p.samples == VK_SAMPLE_COUNT_1_BIT ? receiverDepthStages
                                                 : VK_PIPELINE_STAGE_2_NONE,
            surfaceResolve ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                                 VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT
            : p.samples == VK_SAMPLE_COUNT_1_BIT ? receiverDepthWrites
                                                 : 0,
            p.samples != VK_SAMPLE_COUNT_1_BIT
                ? VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT
                : VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                      VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            p.samples != VK_SAMPLE_COUNT_1_BIT
                ? VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT
                : VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                      VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT);
  VkRenderingAttachmentInfo color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  color.imageView = s.color.view;
  color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  color.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  std::copy(lighting.background.begin(), lighting.background.end(),
            color.clearValue.color.float32);
  // The camera-visible dome composites under this target by its alpha.
  if (domeUnder())
    color.clearValue.color.float32[3] = 0;
  VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  depth.imageView = s.depth.view;
  depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  depth.loadOp =
      surfaceResolve ? VK_ATTACHMENT_LOAD_OP_LOAD : VK_ATTACHMENT_LOAD_OP_CLEAR;
  depth.storeOp =
      (captureDepth || debugLinesActive || wireframeActive || meshEdgesActive || s.coverage)
          ? VK_ATTACHMENT_STORE_OP_STORE
          : VK_ATTACHMENT_STORE_OP_DONT_CARE;
  depth.clearValue.depthStencil = {0, 0};
  if (p.samples != VK_SAMPLE_COUNT_1_BIT) {
    if (!depthOnly)
      p.barrier(s.cmd, s.multisampleColor.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_NONE, 0,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    p.barrier(s.cmd, s.multisampleDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              surfaceResolve ? VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL
                             : VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              surfaceResolve ? VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                                   VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
                                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT
                             : receiverDepthStages,
              surfaceResolve ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT
                             : receiverDepthWrites,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT);
    color.imageView = s.multisampleColor.view;
    color.resolveImageView = s.color.view;
    color.resolveImageLayout = color.imageLayout;
    color.resolveMode = VK_RESOLVE_MODE_AVERAGE_BIT;
    color.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    depth.imageView = s.multisampleDepth.view;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    if (captureDepth || debugLinesActive || wireframeActive ||
        meshEdgesActive) {
      depth.resolveImageView = s.depth.view;
      depth.resolveImageLayout = depth.imageLayout;
      depth.resolveMode = VK_RESOLVE_MODE_MAX_BIT;
    }
  }
  VkRenderingInfo ri{VK_STRUCTURE_TYPE_RENDERING_INFO};
  VkRenderingAttachmentInfo colors[2]{color, {}};
  if (linearColorActive) {
    p.hdrSceneColor->begin(s.cmd, slot);
    colors[1] = p.hdrSceneColor->attachment(slot);
  }
  ri.renderArea = {{0, 0}, {p.width, p.height}};
  ri.layerCount = 1;
  ri.colorAttachmentCount = depthOnly ? 0 : linearColorActive ? 2 : 1;
  ri.pColorAttachments = depthOnly ? nullptr : colors;
  ri.pDepthAttachment = &depth;
  if (colorDepthPrepass) {
    labelPass("Primary depth prepass");
    auto prepassDepth = depth;
    prepassDepth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    prepassDepth.resolveMode = VK_RESOLVE_MODE_NONE;
    prepassDepth.resolveImageView = VK_NULL_HANDLE;
    auto prepass = ri;
    prepass.colorAttachmentCount = 0;
    prepass.pColorAttachments = nullptr;
    prepass.pDepthAttachment = &prepassDepth;
    vkCmdBeginRendering(s.cmd, &prepass);
    // Move stored depth conservatively away from the camera. Reverse-Z's
    // clear endpoint is zero, so guard the near endpoint and bias downward.
    // Color writes original depth with strict GREATER ties.
    VkViewport guarded{0, float(p.height), float(p.width), -float(p.height),
                       0, 1.f - 1e-5f};
    vkCmdSetViewport(s.cmd, 0, 1, &guarded);
    vkCmdSetScissor(s.cmd, 0, 1, &ri.renderArea);
    vkCmdSetDepthBias(s.cmd, -4, 0, 0);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 1,
                            1, &textureSet, 0, nullptr);
    p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
    vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                       matrix.data());
    VkPipeline current{};
    const auto &pipelines =
        scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT];
    const auto bindDepth = [&](bool opacity) {
      const auto selected = hasOpacity && opacity ? pipelines.opacity
                                                  : pipelines.opaque;
      if (current != selected) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
        current = selected;
      }
    };
    if (s.cameraWorkActive) {
      // The world buffer may contain unchanged bytes for a rejected raw row.
      // Its GPU class/visibility commands, not the CPU draw plan, own whether
      // that row is drawn and the winding of every surviving instance.
      CameraIndexBinding indexBinding{p,s.cmd};
      for (const auto &batch : p.cameraWork->batches(slot)) {
        indexBinding.bind(batch);
        bindDepth(batch.opacity);
        lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
        lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                    : VK_FRONT_FACE_COUNTER_CLOCKWISE;
        vkCmdSetCullMode(s.cmd, lastCull);
        vkCmdSetFrontFace(s.cmd, lastFront);
        sidednessKnown = true;
        vkCmdDrawIndexedIndirectCount(
            s.cmd, p.cameraWork->commands(slot),
            VkDeviceSize(batch.firstCommand) *
                sizeof(VkDrawIndexedIndirectCommand),
            p.cameraWork->counts(slot), VkDeviceSize(batch.countIndex) * 4,
            batch.maxCommands, sizeof(VkDrawIndexedIndirectCommand));
      }
    } else {
      for (const auto &draw : opaqueDraws) {
        bindDepth(hasOpacity && needsOpacity(draw.firstInstance));
        drawIndexed(draw);
      }
    }
    vkCmdEndRendering(s.cmd);
    vkCmdSetDepthBias(s.cmd, 0, 0, 0);
    const auto &target =
        p.samples == VK_SAMPLE_COUNT_1_BIT ? s.depth : s.multisampleDepth;
    constexpr auto tests = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                           VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
    p.barrier(s.cmd, target.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, tests,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, tests,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
  }
  stampPass(11);
  if (p.surfaceMotion && !depthOnly) {
    labelPass("Surface motion");
    p.motionPreparation->record(s.cmd, slot);
    if (surfaceResolve) {
      VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
      barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
      barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
      barrier.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
      barrier.dstAccessMask =
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.memoryBarrierCount = 1;
      dependency.pMemoryBarriers = &barrier;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
      const auto set = p.surfaceBuffer->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout,
                              4, 1, &set, 0, nullptr);
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                        s.regionalActive ? p.surfaceMotionRegionalPipeline : p.surfaceMotionPipeline);
      vkCmdDispatch(s.cmd, (p.width + 7) / 8, (p.height + 7) / 8, 1);
    } else {
      vkCmdFillBuffer(s.cmd, s.motionOutput.handle, 0, motionBytes, 0);
    }
    if (request.motionReadback && !p.spatialResolve) {
      VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
      barrier.srcStageMask = surfaceResolve
                                 ? VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                                 : VK_PIPELINE_STAGE_2_TRANSFER_BIT;
      barrier.srcAccessMask = surfaceResolve
                                  ? VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT
                                  : VK_ACCESS_2_TRANSFER_WRITE_BIT;
      barrier.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
      barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.memoryBarrierCount = 1;
      dependency.pMemoryBarriers = &barrier;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
      VkBufferCopy copy{0, 0, motionBytes};
      vkCmdCopyBuffer(s.cmd, s.motionOutput.handle, s.motionReadback.handle, 1,
                      &copy);
      barrier.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
      barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
      barrier.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
      barrier.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
    }
  }
  stampPass(12);
  if (visibilityHistory) {
    const auto stages = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    if (temporalVisibility)
      p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT,
                stages, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    if (temporalVisibility && historyValid) {
      auto &previous = p.slots[previousHistorySlot];
      p.barrier(s.cmd, previous.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                previous.captureDepth
                    ? (p.spatialResolve
                           ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                           : VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL)
                    : VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                VK_ACCESS_2_MEMORY_WRITE_BIT | VK_ACCESS_2_MEMORY_READ_BIT,
                stages, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }
    VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    memory.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    memory.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
    memory.dstStageMask = stages;
    memory.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.memoryBarrierCount = 1;
    dependency.pMemoryBarriers = &memory;
    vkCmdPipelineBarrier2(s.cmd, &dependency);
    const auto set = p.surfaceHistory->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 6,
                            1, &set, 0, nullptr);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 6,
                            1, &set, 0, nullptr);
  }
  if (queuedVisibility && p.surfaceMaterialPrepared) {
    labelPass("Surface material preparation");
    p.surfaceVisibility->materialHeader(
        s.cmd, slot, matrix.data(), uint32_t(p.vertexCount), p.splitVertices);
    VkRenderingInfo material{VK_STRUCTURE_TYPE_RENDERING_INFO};
    material.renderArea = {{0, 0}, {p.width, p.height}};
    material.layerCount = 1;
    vkCmdBeginRendering(s.cmd, &material);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &material.renderArea);
    VkDescriptorSet lighting[]{s.lightingSet, textureSet};
    VkDescriptorSet surfaces[]{p.surfaceBuffer->set(slot),
                               p.surfaceVisibility->set(slot)};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                            2, lighting, 0, nullptr);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 4,
                            2, surfaces, 0, nullptr);
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                       matrix.data());
    const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                uint32_t(p.splitVertices),
                                p.surfaceVisibilityStride};
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64,
                       sizeof(parameters), parameters);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                      scenePipelines.surfaceMaterialPipeline);
    vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
    vkCmdDraw(s.cmd, 3, 1, 0, 0);
    vkCmdEndRendering(s.cmd);
    vkCmdSetCullMode(s.cmd, lastCull);
    p.surfaceVisibility->materialsReady(s.cmd);
  }
  stampPass(13);
  if (separatedVisibility) {
    // The diagnostic buffer includes the coarse pass as well as queued work.
    p.surfaceVisibility->beginProfile(s.cmd, slot);
    labelPass("Surface environment visibility samples");
    VkRenderingAttachmentInfo attachments[4]{};
    for (unsigned i = 0; i < 4; ++i) {
      p.barrier(s.cmd, p.surfaceVisibility->image(slot, i),
                VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_NONE, 0,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
      attachments[i] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      attachments[i].imageView = p.surfaceVisibility->view(slot, i);
      attachments[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
      attachments[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
      attachments[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
      attachments[i].clearValue.color.float32[3] = -1;
    }
    auto extent = p.surfaceVisibility->extent(slot);
    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea = {{0, 0}, extent};
    rendering.layerCount = 1;
    rendering.colorAttachmentCount = 4;
    rendering.pColorAttachments = attachments;
    vkCmdBeginRendering(s.cmd, &rendering);
    VkViewport viewport{
        0, float(extent.height), float(extent.width), -float(extent.height), 0,
        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &rendering.renderArea);
    VkDescriptorSet lighting[]{s.lightingSet, textureSet};
    VkDescriptorSet surfaces[]{p.surfaceBuffer->set(slot),
                               p.surfaceVisibility->set(slot)};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                            2, lighting, 0, nullptr);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 4,
                            2, surfaces, 0, nullptr);
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                       matrix.data());
    const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                uint32_t(p.splitVertices),
                                p.surfaceVisibilityStride};
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64,
                       sizeof(parameters), parameters);
    vkCmdBindPipeline(
        s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
        scenePipelines.surfaceVisibilityPipelines[environmentImportance]);
    vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
    vkCmdDraw(s.cmd, 3, 1, 0, 0);
    vkCmdSetCullMode(s.cmd, lastCull);
    vkCmdEndRendering(s.cmd);
    for (unsigned i = 0; i < 4; ++i)
      p.barrier(s.cmd, p.surfaceVisibility->image(slot, i),
                VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  }
  stampPass(14);
  if (queuedVisibility) {
    labelPass("Surface visibility classification");
    p.surfaceVisibility->beginQueue(s.cmd, slot);
    VkRenderingInfo classify{VK_STRUCTURE_TYPE_RENDERING_INFO};
    classify.renderArea = {{0, 0}, {p.width, p.height}};
    classify.layerCount = 1;
    vkCmdBeginRendering(s.cmd, &classify);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &classify.renderArea);
    vkCmdBindPipeline(
        s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
        scenePipelines.surfaceClassifyPipelines[environmentImportance]);
    vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
    vkCmdDraw(s.cmd, 3, 1, 0, 0);
    vkCmdEndRendering(s.cmd);
    vkCmdSetCullMode(s.cmd, lastCull);
    p.surfaceVisibility->classified(s.cmd);
  }
  stampPass(15);
  if (queuedVisibility) {
    labelPass("Queued surface visibility evaluation");
    VkDescriptorSet sets[]{s.lightingSet, textureSet, s.environmentSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0,
                            3, sets, 0, nullptr);
    if (p.rayVisibilityRequested) {
      const auto set = p.rayScene->descriptors(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout,
                              3, 1, &set, 0, nullptr);
    }
    if (p.surfaceMaterialPrepared) {
      const auto surfaceSet = p.surfaceBuffer->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout,
                              4, 1, &surfaceSet, 0, nullptr);
    }
    const auto set = p.surfaceVisibility->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 5,
                            1, &set, 0, nullptr);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.surfaceDispatchPipeline);
    vkCmdDispatch(s.cmd, 1, 1, 1);
    p.surfaceVisibility->dispatchReady(s.cmd);
    vkCmdBindPipeline(
        s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
        scenePipelines.surfaceEvaluatePipelines[environmentImportance]);
    vkCmdDispatchIndirect(s.cmd, p.surfaceVisibility->queue(slot), 0);
    p.surfaceVisibility->evaluationComplete(s.cmd);
  }
  stampPass(16);
  if (temporalVisibility) {
    labelPass("Temporal environment visibility");
    p.surfaceVisibility->classified(s.cmd);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.surfaceHistoryPipeline);
    vkCmdDispatch(s.cmd, (p.width + 7) / 8, (p.height + 7) / 8, 1);
    p.surfaceVisibility->evaluationComplete(s.cmd);
    p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  }
  stampPass(17);
  if (surfaceResolve && request.effects.shading == ShadingMode::Lit &&
      p.directLighting) {
    labelPass("Direct lighting samples");
    p.directLighting->begin(s.cmd);
    VkRenderingAttachmentInfo attachments[2]{};
    for (unsigned i = 0; i < 2; ++i) {
      attachments[i] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      attachments[i].imageView = p.directLighting->view(i);
      attachments[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
      attachments[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
      attachments[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    }
    VkRenderingInfo capture{VK_STRUCTURE_TYPE_RENDERING_INFO};
    capture.renderArea = {{0, 0}, {p.width, p.height}};
    capture.layerCount = 1;
    capture.colorAttachmentCount = 2;
    capture.pColorAttachments = attachments;
    vkCmdBeginRendering(s.cmd, &capture);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &capture.renderArea);
    VkDescriptorSet lighting[]{s.lightingSet, textureSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                            2, lighting, 0, nullptr);
    const auto ids = p.surfaceBuffer->set(slot);
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 4,
                            1, &ids, 0, nullptr);
    if (separatedVisibility) {
      const auto material = p.surfaceVisibility->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              5, 1, &material, 0, nullptr);
    }
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                       matrix.data());
    const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                uint32_t(p.splitVertices),
                                p.surfaceVisibilityStride};
    vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64,
                       sizeof(parameters), parameters);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                      scenePipelines.directCapturePipelines[surfaceVariant]);
    vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
    vkCmdDraw(s.cmd, 3, 1, 0, 0);
    vkCmdSetCullMode(s.cmd, lastCull);
    vkCmdEndRendering(s.cmd);
    p.directLighting->ready(s.cmd);
  }
  if (surfaceResolve && p.directLighting) {
    p.directLighting->ensureReadable(s.cmd);
    const auto signals = p.directLighting->set();
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 6,
                            1, &signals, 0, nullptr);
  }
  if (s.panelConsumer) {
    constexpr auto fragment = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    constexpr auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    auto sync = [&](VkPipelineStageFlags2 src, VkPipelineStageFlags2 dst) {
      VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
      barrier.srcStageMask = src;
      barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
      barrier.dstStageMask = dst;
      barrier.dstAccessMask =
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT;
      if (dst & VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT)
        barrier.dstAccessMask |= VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.memoryBarrierCount = 1;
      dependency.pMemoryBarriers = &barrier;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
    };
    // The receiver scratch is transient within a submission. Do not
    // overwrite it until earlier color resolves on this queue have read it.
    if (s.panelActive && !s.panelAudit) {
      VkBufferMemoryBarrier2 scratch{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
      scratch.srcStageMask = fragment | compute;
      scratch.srcAccessMask =
          VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_SHADER_READ_BIT;
      scratch.dstStageMask = fragment | compute;
      scratch.dstAccessMask =
          VK_ACCESS_2_SHADER_WRITE_BIT | VK_ACCESS_2_SHADER_READ_BIT;
      scratch.srcQueueFamilyIndex = scratch.dstQueueFamilyIndex =
          VK_QUEUE_FAMILY_IGNORED;
      scratch.buffer = s.panelReceivers->handle;
      scratch.size = VK_WHOLE_SIZE;
      VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dependency.bufferMemoryBarrierCount = 1;
      dependency.pBufferMemoryBarriers = &scratch;
      vkCmdPipelineBarrier2(s.cmd, &dependency);
    }
    if (s.panelAudit)
      vkCmdFillBuffer(s.cmd, s.panelReceivers->handle, 0, VK_WHOLE_SIZE, 0);
    vkCmdFillBuffer(s.cmd, s.panelData.handle, 0, VK_WHOLE_SIZE, 0);
    sync(VK_PIPELINE_STAGE_2_TRANSFER_BIT | compute, compute | fragment);
    if (s.panelActive) {
      labelPass("Dense light receivers");
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout,
                              0, 1, &s.lightingSet, 0, nullptr);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout,
                              6, 1, &s.panelSet, 0, nullptr);
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.panelPrepare);
      vkCmdDispatch(s.cmd, 1, 1, 1);
      if (s.panelAudit) {
        VkMemoryBarrier2 ready{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
        ready.srcStageMask = compute | fragment | VK_PIPELINE_STAGE_2_TRANSFER_BIT;
        ready.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
        ready.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
        ready.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
        VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
        dependency.memoryBarrierCount = 1;
        dependency.pMemoryBarriers = &ready;
        vkCmdPipelineBarrier2(s.cmd, &dependency);
        vkCmdFillBuffer(s.cmd, s.panelData.handle, 12, 4,
                        p.panelReference ? 2 : 1);
      }
      sync(compute | VK_PIPELINE_STAGE_2_TRANSFER_BIT,
           fragment | compute | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT);
      constexpr VkDeviceSize commands = 32, stride = 16;
      if (p.denseLights) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.denseResidual);
        vkCmdDispatchIndirect(s.cmd, s.panelData.handle, commands + 4 * stride);
        sync(compute, fragment);
      }
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              6, 1, &s.panelSet, 0, nullptr);
      VkRenderingInfo material{VK_STRUCTURE_TYPE_RENDERING_INFO};
      material.renderArea = {{0, 0}, {p.width, p.height}};
      material.layerCount = 1;
      vkCmdBeginRendering(s.cmd, &material);
      VkViewport viewport{
          0, float(p.height), float(p.width), -float(p.height), 0, 1};
      vkCmdSetViewport(s.cmd, 0, 1, &viewport);
      vkCmdSetScissor(s.cmd, 0, 1, &material.renderArea);
      VkDescriptorSet lighting[]{s.lightingSet, textureSet};
      const auto ids = p.surfaceBuffer->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              0, 2, lighting, 0, nullptr);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              4, 1, &ids, 0, nullptr);
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                         matrix.data());
      const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                  uint32_t(p.splitVertices),
                                  p.surfaceVisibilityStride};
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64,
                         sizeof(parameters), parameters);
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                        scenePipelines.surfaceMaterialPipeline);
      vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
      // Preparation writes only the selected dispatch. Empty plans also
      // skip the fullscreen capture without a GPU-to-CPU round trip.
      vkCmdDrawIndirect(s.cmd, s.panelData.handle, commands, 1, stride);
      vkCmdEndRendering(s.cmd);
      vkCmdSetCullMode(s.cmd, lastCull);
      sync(fragment, compute);
      if (p.panelBricks) {
        labelPass("Sparse receiver bricks");
        p.recordBricks(s.cmd, slot);
      }
      labelPass("Dense light integration");
      auto dispatch = [&](VkPipeline pipeline, unsigned kernel) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
        vkCmdDispatchIndirect(s.cmd, s.panelData.handle, commands + kernel * stride);
      };
      dispatch(p.panelEvaluate, 1);
      if (p.denseLights) {
        dispatch(p.densePunctual, 2);
        dispatch(p.denseMixed, 3);
      }
      if (s.panelStatistics.handle) {
        VkMemoryBarrier2 ready{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
        ready.srcStageMask = compute | fragment | VK_PIPELINE_STAGE_2_TRANSFER_BIT;
        ready.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
        ready.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
        ready.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
        VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
        dependency.memoryBarrierCount = 1;
        dependency.pMemoryBarriers = &ready;
        vkCmdPipelineBarrier2(s.cmd, &dependency);
        VkBufferCopy plan{0, 16, 32};
        vkCmdCopyBuffer(s.cmd, s.panelData.handle, s.panelStatistics.handle, 1, &plan);
        if (p.panelBricks) {
          VkBufferCopy stats{0, 0, 16};
          vkCmdCopyBuffer(s.cmd, s.panelCache.handle, s.panelStatistics.handle, 1, &stats);
        }
        s.panelStatsPending = true;
      }
      sync(compute | fragment, fragment);
    }
  }
  stampPass(18);
  stampPass(28);
  if (diffuseActive && surfaceResolve && p.diffuseVisibility) {
    labelPass("Exact diffuse receiver visibility");
    const VkDescriptorSet inputs[]{s.lightingSet, textureSet, s.environmentSet,
                                   p.softwareScene->descriptors(slot),
                                   p.surfaceBuffer->set(slot)};
    p.diffuseVisibility->record(
        s.cmd, inputs, matrix, uint32_t(p.vertexCount), p.splitVertices, slot,
        p.diffuseIrradiance->resetsConnectivity(),
        p.diffuseIrradiance->updatesDependencies(), request.giVisibilityReuse,
        uint64_t(p.outputWidth) * p.outputHeight,
        p.diffuseIrradiance->probeCapacity(), p.diffuseIrradiance->updateSerial(),
        p.rayScene && p.rayScene->giTraversal() && rayActive ? p.rayScene->descriptors(slot)
                                                              : VK_NULL_HANDLE,
        p.diffuseIrradiance->geometryAnimated());
  }
  stampPass(29);
  if (diffuseActive && surfaceResolve && p.diffuseReceiverResolve) {
    labelPass("Reduced-resolution diffuse receiver gather");
    const VkDescriptorSet inputs[]{s.lightingSet, textureSet, s.environmentSet,
                                   p.softwareScene->descriptors(slot),
                                   p.surfaceBuffer->set(slot)};
    p.diffuseReceiverResolve->record(s.cmd, inputs);
  }
  const char *opaqueLabel = surfaceResolve ? "Opaque surface material resolve"
                                           : "Opaque color shading";
  if (hdrDisplayActive && !previewSurface && p.screenReflections)
    p.screenReflections->beginGuideWrites(s.cmd);
  if (s.adaptiveShadingActive) {
    labelPass(opaqueLabel);
    vkCmdBeginRendering(s.cmd, &ri);
    vkCmdEndRendering(s.cmd);
    p.adaptiveShading->record(
        s.cmd, slot, s.color.handle,
        {s.lightingSet, textureSet, s.environmentSet},
        p.surfaceBuffer->set(slot), matrix, uint32_t(p.vertexCount),
        p.splitVertices, visibilityPass ? visibilityCount : 0,
        p.adaptiveShadingMode == 2, p.adaptiveShadowThreshold, surfaceVariant,
        linearColorActive ? p.hdrSceneColor->image(slot) : VK_NULL_HANDLE);
    colors[0].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    if (linearColorActive)
      colors[1].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
  }
  if (!deferredDiffuse) {
    // Every profiled frame initializes these slots, including common resolve,
    // forward, depth-only and empty frames. Their reported split times are zero.
    stampPass(52);
    stampPass(53);
  }
  stampPass(35);
  if (deferredDiffuse) {
    labelPass("Diffuse material preparation");
    endRasterPass(ColorPrefixPass);
    p.deferredDiffuse->beginMaterials(s.cmd, s.depth.view);
    beginRasterPass(ColorOrdinaryMaterialPass);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                        1};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &ri.renderArea);
    const VkDescriptorSet sets[]{s.lightingSet, materials->set};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                            p.materialLayout, 0, 2, sets, 0, nullptr);
    if (p.indexCount) {
      p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
      vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    }
    vkCmdPushConstants(s.cmd, p.materialLayout, graphicsPushStages, 0, 64,
                       matrix.data());
    const uint32_t diffuseGeometry[]{uint32_t(p.vertexCount), uint32_t(p.splitVertices)};
    vkCmdPushConstants(s.cmd, p.materialLayout, graphicsPushStages,
                       OVR_DIFFUSE_GEOMETRY_COUNT_OFFSET,
                       sizeof(diffuseGeometry), diffuseGeometry);
    const auto diffusePipeline = [&](MaterialClass &program, bool allowOpaque) {
      const auto vertexInput = program.diffusePrepareUsesInstancePulling &&
                                   !s.diffuseInstanceTransformsReady
          ? DiffuseVertexInput::Attributes
          : program.diffusePrepareUsesGeometryPulling && !s.diffuseGeometryReady
              ? DiffuseVertexInput::Matrix : DiffuseVertexInput::Preferred;
      auto &generic = vertexInput == DiffuseVertexInput::Attributes
          ? program.diffusePrepareLegacy
          : vertexInput == DiffuseVertexInput::Matrix
              ? program.diffusePrepareMatrix : program.diffusePrepare;
      auto &opaque = vertexInput == DiffuseVertexInput::Attributes
          ? program.diffusePrepareOpaqueLegacy
          : vertexInput == DiffuseVertexInput::Matrix
              ? program.diffusePrepareOpaqueMatrix : program.diffusePrepareOpaque;
      if (!generic)
        p.createDiffusePreparePipeline(program, true, vertexInput);
      bool provenOpaque = allowOpaque && program.diffusePrepareCanSkipOpacity &&
                          !program.diffusePrepareOpaqueDisabled;
      if (provenOpaque && !opaque) {
        try {
          p.createDiffusePreparePipeline(program, false, vertexInput);
        } catch (const VulkanError &error) {
          if (error.result != VK_ERROR_OUT_OF_HOST_MEMORY &&
              error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
              error.result != VK_ERROR_FORMAT_NOT_SUPPORTED)
            throw;
          program.diffusePrepareOpaqueDisabled = true;
          provenOpaque = false;
        } catch (const std::bad_alloc &) {
          program.diffusePrepareOpaqueDisabled = true;
          provenOpaque = false;
        }
      }
      diffuseOpaqueBatches += provenOpaque;
      diffuseMatrixPullBatches += program.diffusePrepareUsesInstancePulling &&
                                  vertexInput != DiffuseVertexInput::Attributes;
      diffuseGeometryPullBatches += program.diffusePrepareUsesGeometryPulling &&
                                    vertexInput == DiffuseVertexInput::Preferred;
      return provenOpaque ? opaque : generic;
    };
    // Consecutive batches usually share a program; rebinding an identical
    // pipeline still costs driver validation per batch and view.
    VkPipeline boundDiffuse = VK_NULL_HANDLE;
    if (s.cameraWorkActive) {
      const auto batches = p.cameraWork->batches(slot);
      CameraIndexBinding indexBinding{p,s.cmd};
      for (uint32_t i = 0; i < batches.size(); ++i) {
        const auto &batch = batches[i];
        indexBinding.bind(batch);
        auto& program = materials->programs->classes[batch.materialClass];
        // The retained batch combines published program coverage with legacy
        // instance factors. CPU/regional draws keep their coverage evaluator.
        if (const auto selected = diffusePipeline(program, !batch.opacity);
            selected != boundDiffuse) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          boundDiffuse = selected;
        }
        vkCmdSetCullMode(s.cmd, batch.cull ? VK_CULL_MODE_BACK_BIT
                                           : VK_CULL_MODE_NONE);
        vkCmdSetFrontFace(s.cmd, batch.clockwise
                                     ? VK_FRONT_FACE_CLOCKWISE
                                     : VK_FRONT_FACE_COUNTER_CLOCKWISE);
        setRasterControl(batch.cull);
        vkCmdDrawIndexedIndirectCount(s.cmd, p.cameraWork->commands(slot),
                                      VkDeviceSize(batch.firstCommand) *
                                          sizeof(VkDrawIndexedIndirectCommand),
                                      p.cameraWork->counts(slot),
                                      VkDeviceSize(batch.countIndex) * 4, batch.maxCommands,
                                      sizeof(VkDrawIndexedIndirectCommand));
      }
    } else {
      sidednessKnown = false;
      for (auto draw : opaqueDraws) {
        if (const auto selected = diffusePipeline(materials->programs->classes[
                materials->classes[draw.firstInstance]], false);
            selected != boundDiffuse) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          boundDiffuse = selected;
        }
        drawIndexed(draw);
      }
    }
    endRasterPass(ColorOrdinaryMaterialPass);
    stampPass(52);
    if (s.regionalActive) {
      beginRasterPass(ColorRegionalMaterialPass);
      recordRegional(true);
      endRasterPass(ColorRegionalMaterialPass);
    }
    stampPass(53);
    p.deferredDiffuse->endMaterials(s.cmd);
    stampPass(36);
    beginRasterPass(ColorTailPass);
    p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    labelPass("Visible diffuse lighting");
    {
      // The compact evaluator's irradiance depends on the lights and these
      // lighting terms only (minimal_diffuse.glsl); history keys on them.
      detail::DeferredDiffuse::History history;
      history.viewProjection = detail::aoRelativeProjection(matrix, lighting.eye);
      for (unsigned c = 0; c < 3; ++c)
        history.eye[c] = lighting.eye[c];
      uint64_t key = 0xcbf29ce484222325ull ^ p.lightRevision;
      const auto mix = [&](const std::array<float, 4> &value) {
        for (float component : value) {
          uint32_t bits;
          std::memcpy(&bits, &component, sizeof(bits));
          key = (key ^ bits) * 0x100000001b3ull;
        }
      };
      mix(lighting.environmentTint);
      mix(lighting.keyDirection);
      mix(lighting.keyRadiance);
      mix(lighting.fillDirection);
      mix(lighting.fillRadiance);
      history.key = key;
      p.deferredDiffuse->evaluate(s.cmd, slot, s.lightingSet, history);
    }
    auto lightingRender = ri;
    lightingRender.pDepthAttachment = nullptr;
    vkCmdBeginRendering(s.cmd, &lightingRender);
    p.deferredDiffuse->draw(s.cmd, slot, s.lightingSet);
    vkCmdEndRendering(s.cmd);
    p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    p.barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    colors[0].loadOp = depth.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
    // The material pass and fullscreen draw own independent dynamic state.
    sidednessKnown = false;
  }
  if (!deferredDiffuse)
    stampPass(36);
  stampPass(37);
  labelPass(opaqueLabel);
  vkCmdBeginRendering(s.cmd, &ri);
  VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                      1};
  VkRect2D scissor{{0, 0}, {p.width, p.height}};
  vkCmdSetViewport(s.cmd, 0, 1, &viewport);
  vkCmdSetScissor(s.cmd, 0, 1, &scissor);
  if (p.indexCount && (!s.adaptiveShadingActive ||
                       !p.transparentDraws.empty() || hdrDisplayActive)) {
    if (!surfaceResolve && !materials && !opaqueDraws.empty())
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, scenePipeline);
    const auto forwardLayout = materials ? p.materialLayout : p.layout;
    VkDescriptorSet sets[]{
        s.lightingSet, materials ? materials->set : textureSet,
        s.environmentShadingSet ? s.environmentShadingSet : s.environmentSet};
    vkCmdBindDescriptorSets(
        s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, forwardLayout, 0,
        (materials || s.environmentShadingSet) ? 3 : 2, sets, 0, nullptr);
    p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
    vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    vkCmdPushConstants(s.cmd, forwardLayout, graphicsPushStages, 0, 64,
                       matrix.data());
    if (surfaceResolve && !s.adaptiveShadingActive) {
      if (s.panelConsumer)
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 6, 1, &s.panelSet, 0, nullptr);
      const auto set = p.surfaceBuffer->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                              forwardLayout, 4, 1, &set, 0, nullptr);
      if (separatedVisibility) {
        const auto visibilitySet = p.surfaceVisibility->set(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                forwardLayout, 5, 1, &visibilitySet, 0,
                                nullptr);
      }
      if (skyActive) {
        const auto skySet = p.skyVisibility->set(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                forwardLayout, 5, 1, &skySet, 0, nullptr);
      }
      const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                  uint32_t(p.splitVertices),
                                  p.surfaceVisibilityStride};
      vkCmdPushConstants(s.cmd, forwardLayout, graphicsPushStages, 64,
                         sizeof(parameters), parameters);
      vkCmdBindPipeline(
          s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
          rasterSurface
              ? materials->programs->classes[0].surfaceResolve[surfaceVariant]
          : s.regionalActive ? scenePipelines.surfaceResolveRegionalPipelines[surfaceVariant]
          : previewSurface ? scenePipelines.surfacePreviewPipeline
                           : fullSurfacePipeline);
      vkCmdSetCullMode(s.cmd, VK_CULL_MODE_NONE);
      const uint32_t groups = p.samples == VK_SAMPLE_COUNT_4_BIT ? 4 : 1;
      for (uint32_t group = 0; group < groups; ++group) {
        if (groups != 1)
          vkCmdPushConstants(s.cmd, forwardLayout, graphicsPushStages, 64, 4, &group);
        vkCmdDraw(s.cmd, 3, 1, 0, 0);
      }
      // drawIndexed's cached dynamic state must agree with the command stream.
      vkCmdSetCullMode(s.cmd, lastCull);
    }
    VkPipeline current = scenePipeline;
    if (s.cameraWorkActive && !surfaceResolve && !deferredDiffuse) {
      const auto batches = p.cameraWork->batches(slot);
      CameraIndexBinding indexBinding{p,s.cmd};
      for (uint32_t i = 0; i < batches.size(); ++i) {
        const auto &batch = batches[i];
        indexBinding.bind(batch);
        const auto selected =
            materials
                ? materials->programs
                      ->classes[rasterLit ? 0 : batch.materialClass]
                      .variants[materialVariant]
                      .opaque
            : hasOpacity && batch.opacity ? sceneOpacityPipeline
                                          : scenePipeline;
        // Between pipeline binds, set sidedness and raster control only on
        // change; any bind re-applies all three.
        const bool rebound = selected != current || i == 0;
        if (selected != current) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          current = selected;
        }
        const VkCullModeFlags cull =
            batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
        const VkFrontFace front = batch.clockwise
                                      ? VK_FRONT_FACE_CLOCKWISE
                                      : VK_FRONT_FACE_COUNTER_CLOCKWISE;
        const bool fresh = rebound || !sidednessKnown;
        if (fresh || cull != lastCull)
          vkCmdSetCullMode(s.cmd, cull);
        if (fresh || front != lastFront)
          vkCmdSetFrontFace(s.cmd, front);
        if (fresh || cull != lastCull)
          setRasterControl(batch.cull);
        lastCull = cull;
        lastFront = front;
        sidednessKnown = true;
        vkCmdDrawIndexedIndirectCount(s.cmd, p.cameraWork->commands(slot),
                                      VkDeviceSize(batch.firstCommand) *
                                          sizeof(VkDrawIndexedIndirectCommand),
                                      p.cameraWork->counts(slot),
                                      VkDeviceSize(batch.countIndex) * 4, batch.maxCommands,
                                      sizeof(VkDrawIndexedIndirectCommand));
      }
    } else if (!surfaceResolve && !deferredDiffuse)
      for (auto draw : opaqueDraws) {
        const auto selected =
            materials
                ? materials->programs
                      ->classes[rasterLit
                                    ? 0
                                    : materials->classes[draw.firstInstance]]
                      .variants[materialVariant]
                      .opaque
            : hasOpacity && needsOpacity(draw.firstInstance)
                ? sceneOpacityPipeline
                : scenePipeline;
        if (selected != current) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          current = selected;
        }
        drawIndexed(draw);
      }
    if (s.regionalActive && !deferredDiffuse && !surfaceResolve)
      current = recordRegional(false);
    if (hdrDisplayActive) {
      vkCmdEndRendering(s.cmd);
      p.hdrSceneColor->ready(s.cmd, slot);
      p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
      if (reflectionsActive) {
        labelPass("Screen reflection classification and trace");
        p.screenReflections->record(s.cmd, slot);
      }
      // Separate dynamic rendering scopes require explicit attachment ordering.
      p.barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
      labelPass("HDR opaque display composite");
      p.hdrDisplay->record(s.cmd, slot, s.lightingSet, s.color.view, p.width,
                           p.height, hdrInverseCamera, reflectionsActive);
      p.hdrSceneColor->resume(s.cmd, slot);
      p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
      p.barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
      colors[0].loadOp = colors[1].loadOp = depth.loadOp =
          VK_ATTACHMENT_LOAD_OP_LOAD;
      vkCmdBeginRendering(s.cmd, &ri);
      // Binding a pipeline with static culling invalidates the previous
      // dynamic value, even when drawIndexed's CPU state cache is unchanged.
      vkCmdSetCullMode(s.cmd, lastCull);
      vkCmdSetFrontFace(s.cmd, lastFront);
      vkCmdSetDepthBias(s.cmd, 0, 0, 0);
      const VkDescriptorSet sets[]{
          s.lightingSet, textureSet,
          s.environmentShadingSet ? s.environmentShadingSet : s.environmentSet};
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              0, 3, sets, 0, nullptr);
      if (rayActive || p.diffuseIrradiance) {
        const auto set = p.softwareScene ? p.softwareScene->descriptors(slot)
                                         : p.rayScene->descriptors(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 3, 1, &set, 0, nullptr);
      }
      const auto ids = p.surfaceBuffer->set(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              4, 1, &ids, 0, nullptr);
      if (separatedVisibility) {
        const auto set = p.surfaceVisibility->set(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 5, 1, &set, 0, nullptr);
      }
      if (skyActive) {
        const auto set = p.skyVisibility->set(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 5, 1, &set, 0, nullptr);
      }
      if (s.panelConsumer)
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 6, 1, &s.panelSet, 0, nullptr);
      if (p.directLighting) {
        const auto set = p.directLighting->set();
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                p.layout, 6, 1, &set, 0, nullptr);
      }
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64,
                         matrix.data());
      const uint32_t parameters[]{0, uint32_t(p.vertexCount),
                                  uint32_t(p.splitVertices),
                                  p.surfaceVisibilityStride};
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 64,
                         sizeof(parameters), parameters);
    }
    if(s.coverage) {
      labelPass("Aggregate source geometry");
      const auto forward=detail::reverseCameraDepth(matrix);
      s.coverage->draw(s.cmd,slot,s.lightingSet,forward);
      // Source raster owns a private layout; transparent draws resume the
      // ordinary instance/material descriptors and public push constants.
      const VkDescriptorSet sets[]{s.lightingSet,textureSet,s.environmentShadingSet?s.environmentShadingSet:s.environmentSet};
      vkCmdBindDescriptorSets(s.cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,p.layout,0,3,sets,0,nullptr);
      p.bindSceneVertices(s.cmd,s.instances.handle,instances.size());
      vkCmdBindIndexBuffer(s.cmd,p.indices.handle,0,VK_INDEX_TYPE_UINT32);
      vkCmdSetCullMode(s.cmd,lastCull);vkCmdSetFrontFace(s.cmd,lastFront);
      vkCmdSetDepthBias(s.cmd,0,0,0);
      if(surfaceResolve) {
        const auto ids=p.surfaceBuffer->set(slot);
        vkCmdBindDescriptorSets(s.cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,p.layout,4,1,&ids,0,nullptr);
      }
      vkCmdPushConstants(s.cmd,p.layout,graphicsPushStages,0,64,matrix.data());
      const uint32_t parameters[]{0,uint32_t(p.vertexCount),uint32_t(p.splitVertices),p.surfaceVisibilityStride};
      vkCmdPushConstants(s.cmd,p.layout,graphicsPushStages,64,sizeof(parameters),parameters);
    }
    if (!depthOnly && !p.transparentDraws.empty()) {
      labelPass("Transparent material shading");
      if (!materials)
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          sceneTransparentPipeline);
      // Each blended surface twice, far side first: back faces (front
      // culled), then front faces. A closed blended mesh then shows both of
      // its layers, as RTX draws them (core/materials/opacity_blend: a box at
      // opacity 0.4 transmits 0.36, not 0.6). OVR_BLEND_BACK_FACES=0 draws
      // each surface once with its authored culling.
      static const bool backFaces = [] {
        const char *value = std::getenv("OVR_BLEND_BACK_FACES");
        return !(value && *value == '0');
      }();
      for (const auto &item : p.transparentDraws) {
        const auto &draw = item.draw;
        if (materials)
          vkCmdBindPipeline(
              s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
              materials->programs
                  ->classes[rasterLit ? 0
                                      : materials->classes[draw.firstInstance]]
                  .variants[materialVariant]
                  .transparent);
        if (!backFaces) {
          drawIndexed(draw);
          continue;
        }
        Draw far = draw, near = draw;
        far.cullBackFaces = near.cullBackFaces = true;
        far.frontFaceClockwise = !draw.frontFaceClockwise;
        drawIndexed(far);
        drawIndexed(near);
      }
    }
  }
  // Keep render-scope completion and post-render image transitions out of the
  // transparent draw range when collecting optional GPU profiler labels.
  labelPass("Color render scope completion");
  vkCmdEndRendering(s.cmd);
  if (areaVisibilityActive)
    p.areaVisibility->capture(s.cmd, slot);
  if (diffuseActive && surfaceResolve && p.diffuseVisibility)
    p.diffuseVisibility->capture(s.cmd, slot);
  if (diffuseActive && p.diffuseReceivers)
    p.diffuseReceivers->capture(s.cmd, slot);
  if (diffuseActive)
    p.diffuseIrradiance->captureCellStatistics(s.cmd, slot);
  if (diffuseActive && surfaceResolve && p.diffuseReceiverResolve)
    p.diffuseReceiverResolve->capture(s.cmd, slot);
  if (separatedVisibility)
    p.surfaceVisibility->endProfile(s.cmd, slot);
  if (linearColorActive)
    p.hdrSceneColor->ready(s.cmd, slot);
  if(s.coverage) {
    labelPass("Aggregate diffuse composition");
    p.barrier(s.cmd,s.depth.handle,VK_IMAGE_ASPECT_DEPTH_BIT,VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
      VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
      VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    p.barrier(s.cmd,s.color.handle,VK_IMAGE_ASPECT_COLOR_BIT,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
      VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT|VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    s.coverage->compose(s.cmd,slot,s.lightingSet,s.color.view);
    p.barrier(s.cmd,s.depth.handle,VK_IMAGE_ASPECT_DEPTH_BIT,VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
      VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT,
      VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
      VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  }
  if (fullResolutionLines)
    p.resolveOutput(s, slot, depthOnly, capture, captureGpu, captureDepth,
                    request.motionReadback, false, true);
  if (debugLinesActive || wireframeActive || meshEdgesActive) {
    labelPass("Debug lines and wireframe");
    p.recordDebugLines(s, request, draws, wireframeActive, meshEdgesActive,
                       fullResolutionLines);
  }
  stampPass(19);
  endRasterPass(ColorTailPass);
}

} // namespace ovr
