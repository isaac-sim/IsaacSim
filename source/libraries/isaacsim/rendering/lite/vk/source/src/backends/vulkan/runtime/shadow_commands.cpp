// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"

namespace ovr {
void VulkanBackend::Impl::FrameRecording::recordShadows() {
  if (!depthOnly && (shadowEnabled || !s.shadowInitialized)) {
    p.barrier(s.cmd, s.shadow.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              s.shadowInitialized ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                                  : VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              s.shadowInitialized ? VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT
                                  : VK_PIPELINE_STAGE_2_NONE,
              s.shadowInitialized ? VK_ACCESS_2_SHADER_SAMPLED_READ_BIT : 0,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT);
    VkRenderingAttachmentInfo attachment{
        VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    attachment.imageView = s.shadow.view;
    attachment.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    attachment.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    attachment.clearValue.depthStencil = {1, 0};
    VkRenderingInfo shadowRendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    shadowRendering.renderArea = {{0, 0}, {s.shadowSize, s.shadowSize}};
    shadowRendering.layerCount = 1;
    shadowRendering.pDepthAttachment = &attachment;
    vkCmdBeginRendering(s.cmd, &shadowRendering);
    VkViewport shadowViewport{0, 0, float(s.shadowSize), float(s.shadowSize),
                              0, 1};
    vkCmdSetViewport(s.cmd, 0, 1, &shadowViewport);
    vkCmdSetScissor(s.cmd, 0, 1, &shadowRendering.renderArea);
    if (shadowEnabled && p.indexCount) {
      const auto *shadowMaterial =
          rasterLit ? &materials->programs->classes[0] : nullptr;
      const auto shadowLayout = shadowMaterial ? p.materialLayout : p.layout;
      vkCmdSetDepthBias(s.cmd, 4, 0, 2);
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                        shadowMaterial ? shadowMaterial->shadow
                                       : scenePipelines.shadowPipeline);
      const auto shadowTextures = shadowMaterial ? materials->set : textureSet;
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                              shadowLayout, 1, 1, &shadowTextures, 0, nullptr);
      p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
      vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
      const detail::ShadowPushConstants shadowPush{lighting.shadowMatrix};
      vkCmdPushConstants(s.cmd, shadowLayout, graphicsPushStages, 0,
                         sizeof(shadowPush), &shadowPush);
      VkPipeline current = shadowMaterial ? shadowMaterial->shadow
                                          : scenePipelines.shadowPipeline;
      for (auto draw : shadowDraws) {
        const auto selected =
            shadowMaterial ? shadowMaterial->shadow
            : hasOpacity && needsOpacity(draw.firstInstance)
                ? scenePipelines.shadowOpacityPipeline
                : scenePipelines.shadowPipeline;
        if (selected != current) {
          vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
          current = selected;
        }
        drawIndexed(draw, true);
      }
    }
    vkCmdEndRendering(s.cmd);
    p.barrier(s.cmd, s.shadow.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    s.shadowInitialized = true;
  }
  // Static depth is shared across slots. Queue barriers order its updates and
  // copies; no host wait is introduced. A slot owns only its composite atlas.
  // A composed slot view skips the static image: it is cleared like a static
  // tile and receives both partitions, so it holds the same min/max depth.
  std::array<bool, detail::shadowViewLimit> composed{};
  for (auto view : composedShadowViews)
    composed[view] = true;
  size_t atlasDraws = 0;
  auto renderAtlasViews = [&](Image &target, std::span<const uint32_t> views,
                              bool staticPass, bool clearWhole) {
    const auto *shadowMaterial =
        rasterLit ? &materials->programs->classes[0] : nullptr;
    const auto *materialWork =
        shadowMaterial ? shadowMaterial->shadowWork.get() : nullptr;
    const auto shadowLayout = shadowMaterial ? p.materialLayout : p.layout;
    const auto shadowTextures = shadowMaterial ? materials->set : textureSet;
    const auto batchCount =
        gpuShadowWork ? p.shadowWork->batches(slot).size() : 1;
    for (size_t batchIndex = 0; batchIndex < batchCount; ++batchIndex) {
      const auto batch = gpuShadowWork ? p.shadowWork->batches(slot)[batchIndex]
                                       : detail::CaptureWork::Batch{};
      if (gpuShadowWork)
        p.shadowWork->recordBatch(s.cmd, slot,
                                  staticPass
                                      ? detail::CaptureWork::Partition::Static
                                      : detail::CaptureWork::Partition::Dynamic,
                                  batchIndex);
      if (batchIndex)
        p.barrier(s.cmd, target.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                  VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                  VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                  VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                      VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                  VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                      VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                      VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
      const bool clearAttachment = clearWhole && batchIndex == 0;
      vkCmdSetDepthBias(s.cmd, 0, 0, 0);
      VkRenderingAttachmentInfo attachment{
          VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
      attachment.imageView = target.view;
      attachment.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
      attachment.loadOp = clearAttachment ? VK_ATTACHMENT_LOAD_OP_CLEAR
                                          : VK_ATTACHMENT_LOAD_OP_LOAD;
      attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
      attachment.clearValue.depthStencil = {1, 0};
      VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
      rendering.renderArea = {
          {0, 0}, {detail::shadowAtlasSize, detail::shadowAtlasSize}};
      rendering.layerCount = 1;
      rendering.pDepthAttachment = &attachment;
      vkCmdBeginRendering(s.cmd, &rendering);
      if (gpuShadowWork)
        p.shadowWork->bind(s.cmd, slot, shadowTextures, p.vertices.handle,
                           p.indices.handle, p.vertexCount, materialWork);
      else if (p.indexCount) {
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                shadowLayout, 1, 1, &shadowTextures, 0,
                                nullptr);
        p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
        vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
      }
      VkPipeline current{};
      for (uint32_t view : views) {
        if (gpuShadowWork && (view < batch.firstView ||
                              view >= batch.firstView + batch.viewCount))
          continue;
        const bool reversed = shadows.depth[view][1] > 0;
        const bool allCasters = !staticPass && !gpuShadowWork && composed[view];
        const uint32_t tile = shadows.tileSize,
                       grid = detail::shadowAtlasSize / tile;
        VkRect2D rect{
            {int32_t(view % grid * tile), int32_t(view / grid * tile)},
            {tile, tile}};
        if ((staticPass || allCasters) &&
            (!gpuShadowWork || batch.firstRecord == 0) &&
            (!clearAttachment || reversed)) {
          VkClearAttachment clear{};
          clear.aspectMask = VK_IMAGE_ASPECT_DEPTH_BIT;
          clear.clearValue.depthStencil = {reversed ? 0.f : 1.f, 0};
          VkClearRect region{rect, 0, 1};
          vkCmdClearAttachments(s.cmd, 1, &clear, 1, &region);
        }
        VkViewport viewport{float(rect.offset.x),
                            float(rect.offset.y),
                            float(tile),
                            float(tile),
                            0,
                            1};
        vkCmdSetViewport(s.cmd, 0, 1, &viewport);
        vkCmdSetScissor(s.cmd, 0, 1, &rect);
        if (gpuShadowWork) {
          p.shadowWork->draw(s.cmd, slot, view, shadows.matrices[view],
                             shadows.depth[view], materialWork);
          continue;
        }
        const detail::ShadowPushConstants shadowPush{shadows.matrices[view],
                                                     shadows.depth[view]};
        vkCmdPushConstants(s.cmd, shadowLayout, graphicsPushStages, 0,
                           sizeof(shadowPush), &shadowPush);
        const auto planes = detail::shadowPlanes(shadows.matrices[view]);
        // Casters narrower than detail::shadowMinimumCasterHalf of the view are skipped, as the GPU
        // cull does (capture_cull.comp). The CPU path drew them all: a moved DSX cascade recorded
        // 200k+ draws per view (P4: 74-320 ms spikes).
        const double minimumHalf = detail::shadowMinimumCasterHalf(shadows.matrices[view], tile,
                                                                   p.shadowScene.casters.size());
        // Casters are ordered by source draw, then instance. Adjacent casters
        // of one index range with equal sidedness and pipeline differ only in
        // their instance record, which shadow.vert reads per instance (and
        // the material variant addresses by gl_InstanceIndex, which includes
        // firstInstance). Atlas depth is an order-independent min/max, so one
        // instanced draw rasterizes exactly the fragments of the single draws.
        Draw run{};
        VkPipeline runPipeline{};
        const auto flush = [&] {
          if (!run.instanceCount)
            return;
          if (current != runPipeline) {
            vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                              runPipeline);
            current = runPipeline;
          }
          drawIndexed(run, true);
          ++atlasDraws;
          run.instanceCount = 0;
        };
        for (const auto &caster : p.shadowScene.casters) {
          if (!allCasters &&
              p.shadowScene.dynamicInstances[caster.draw.firstInstance] ==
                  staticPass)
            continue;
          if (!detail::shadowIntersects(planes, caster.bounds))
            continue;
          if (minimumHalf > 0 &&
              detail::shadowCasterHalfExtent(shadows.matrices[view], caster.bounds) < minimumHalf)
              continue;
          // The material program selects coverage itself.
          const bool opacity =
              !shadowMaterial && needsOpacity(caster.draw.firstInstance);
          const auto selected =
              shadowMaterial ? (reversed ? shadowMaterial->reverseShadow
                                         : shadowMaterial->shadow)
              : reversed
                  ? (opacity ? scenePipelines.reverseShadowOpacityPipeline
                             : scenePipelines.reverseShadowPipeline)
                  : (opacity ? scenePipelines.shadowOpacityPipeline
                             : scenePipelines.shadowPipeline);
          const auto &draw = caster.draw;
          if (run.instanceCount && selected == runPipeline &&
              draw.firstIndex == run.firstIndex &&
              draw.indexCount == run.indexCount &&
              draw.cullBackFaces == run.cullBackFaces &&
              draw.frontFaceClockwise == run.frontFaceClockwise &&
              draw.firstInstance == run.firstInstance + run.instanceCount &&
              draw.instanceCount <= UINT32_MAX - run.instanceCount) {
            run.instanceCount += draw.instanceCount;
            continue;
          }
          flush();
          run = draw;
          runPipeline = selected;
        }
        flush();
      }
      vkCmdEndRendering(s.cmd);
    }
    // CaptureWork's material shadow pipeline owns a static cull mode. Binding
    // it invalidates the dynamic state retained by the subsequent scene draw,
    // even when the draw's requested sidedness equals our CPU-side cache.
    if (gpuShadowWork)
      sidednessKnown = false;
  };
  if (gpuShadowDependencies)
    p.shadowWork->recordDependencies(s.cmd, slot);
  if (!dirtyStaticViews.empty()) {
    p.barrier(
        s.cmd, p.staticShadowAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
        p.staticShadowInitialized ? VK_IMAGE_LAYOUT_GENERAL
                                  : VK_IMAGE_LAYOUT_UNDEFINED,
        VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
        p.staticShadowInitialized ? VK_PIPELINE_STAGE_2_COPY_BIT |
                                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT
                                  : VK_PIPELINE_STAGE_2_NONE,
        p.staticShadowInitialized ? VK_ACCESS_2_TRANSFER_READ_BIT |
                                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT
                                  : 0,
        VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
            VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
        VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    renderAtlasViews(p.staticShadowAtlas, dirtyStaticViews, true,
                     !p.staticShadowInitialized);
    p.barrier(
        s.cmd, p.staticShadowAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
        VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
        VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
            VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
        VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
        VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
        VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  }
  if (gpuShadowDependencies && !dirtyShadowViews.empty()) {
    p.barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              s.lightAtlasInitialized ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                                      : VK_IMAGE_LAYOUT_UNDEFINED,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              s.lightAtlasInitialized
                  ? VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                  : VK_PIPELINE_STAGE_2_NONE,
              s.lightAtlasInitialized ? VK_ACCESS_2_SHADER_SAMPLED_READ_BIT : 0,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    VkRenderingAttachmentInfo attachment{
        VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    attachment.imageView = s.lightAtlas.view;
    attachment.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    attachment.loadOp = s.lightAtlasInitialized ? VK_ATTACHMENT_LOAD_OP_LOAD
                                                : VK_ATTACHMENT_LOAD_OP_CLEAR;
    attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    attachment.clearValue.depthStencil = {1, 0};
    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea = {{0, 0},
                            {detail::shadowAtlasSize, detail::shadowAtlasSize}};
    rendering.layerCount = 1;
    rendering.pDepthAttachment = &attachment;
    vkCmdBeginRendering(s.cmd, &rendering);
    p.shadowWork->bindSeed(s.cmd, slot);
    for (auto view : dirtyShadowViews) {
      const uint32_t tile = shadows.tileSize,
                     grid = detail::shadowAtlasSize / tile;
      VkRect2D rect{{int32_t(view % grid * tile), int32_t(view / grid * tile)},
                    {tile, tile}};
      VkViewport viewport{float(rect.offset.x),
                          float(rect.offset.y),
                          float(tile),
                          float(tile),
                          0,
                          1};
      vkCmdSetViewport(s.cmd, 0, 1, &viewport);
      vkCmdSetScissor(s.cmd, 0, 1, &rect);
      p.shadowWork->seed(s.cmd, slot, view);
    }
    vkCmdEndRendering(s.cmd);
    // The next load/depth tests must observe the depth written by seeding.
    p.barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    renderAtlasViews(s.lightAtlas, dirtyShadowViews, false, false);
    p.barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  } else if (!depthOnly &&
             (!s.lightAtlasInitialized || !dirtyShadowViews.empty())) {
    std::vector<VkImageCopy> copies;
    for (uint32_t view : dirtyShadowViews) {
      if (composed[view])
        continue;
      VkImageCopy copy{};
      copy.srcSubresource =
          copy.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
      copy.srcOffset = copy.dstOffset = {
          int32_t(view % (detail::shadowAtlasSize / shadows.tileSize) *
                  shadows.tileSize),
          int32_t(view / (detail::shadowAtlasSize / shadows.tileSize) *
                  shadows.tileSize),
          0};
      copy.extent = {shadows.tileSize, shadows.tileSize, 1};
      copies.push_back(copy);
    }
    // Without copies, enter the attachment layout directly; a transfer
    // layout round trip could force a depth decompression for nothing.
    const VkPipelineStageFlags2 priorReads =
        s.lightAtlasInitialized
            ? (VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
               (p.visibilityRequested ? VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                                      : 0))
            : VK_PIPELINE_STAGE_2_NONE;
    p.barrier(
        s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
        s.lightAtlasInitialized ? VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL
                                : VK_IMAGE_LAYOUT_UNDEFINED,
        copies.empty() ? VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL
                       : VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        priorReads,
        s.lightAtlasInitialized ? VK_ACCESS_2_SHADER_SAMPLED_READ_BIT : 0,
        copies.empty() ? VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                             VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT
                       : VK_PIPELINE_STAGE_2_COPY_BIT,
        copies.empty() ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                             VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
                       : VK_ACCESS_2_TRANSFER_WRITE_BIT);
    if (!copies.empty()) {
      vkCmdCopyImage(s.cmd, p.staticShadowAtlas.handle, VK_IMAGE_LAYOUT_GENERAL,
                     s.lightAtlas.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                     uint32_t(copies.size()), copies.data());
      p.barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    }
    const bool dynamicCasters = std::any_of(
        p.shadowScene.dynamicInstances.begin(),
        p.shadowScene.dynamicInstances.end(), [](bool v) { return v; });
    // Copied views need only dynamic casters; composed views always draw.
    if (dynamicCasters && !dirtyShadowViews.empty())
      renderAtlasViews(s.lightAtlas, dirtyShadowViews, false, false);
    else if (!composedShadowViews.empty())
      renderAtlasViews(s.lightAtlas, composedShadowViews, false, false);
    p.barrier(s.cmd, s.lightAtlas.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
              VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_COPY_BIT |
                  VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                  VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
              VK_ACCESS_2_TRANSFER_WRITE_BIT |
                  VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
              // Cached depth can later be consumed by compute after a
              // budget-fallback frame, without another atlas write.
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  (p.visibilityRequested
                       ? VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT
                       : 0),
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  }
  if (!depthOnly && !dirtyShadowViews.empty())
    p.queueShadowRanges(s, shadows, dirtyShadowViews);
  if (p.areaMoments && !depthOnly) {
    const auto preparedViews = p.areaMoments->record(
        s.cmd, slot, shadows,
        p.selectiveShadowViews ? std::span<const uint64_t>(p.shadowViews.epochs)
                               : std::span<const uint64_t>{});
    if (p.timestampsPerFrame == Impl::profileTimestampCount)
      std::fprintf(stderr,
                   "OVRAREAMOMENTS serial=%llu dirty-views=%zu "
                   "prepared-views=%u storage=shared bytes=%llu taps=%u\n",
                   static_cast<unsigned long long>(p.serial + 1),
                   dirtyShadowViews.size(), preparedViews,
                   static_cast<unsigned long long>(p.areaMoments->bytes()),
                   request.filterableAreaShadows.taps);
  }
  if (gpuShadowDependencies)
    p.shadowWork->recordStatistics(s.cmd, slot);
  if (gpuShadowWork)
    // Private work layouts disturb higher ordinary sets. Restore the lighting
    // environment set before camera/material passes consume it.
    vkCmdBindDescriptorSets(
        s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 2, 1,
        s.environmentShadingSet ? &s.environmentShadingSet : &s.environmentSet,
        0, nullptr);
  if (std::getenv("OVR_PROFILE_SHADOWS")) {
    std::fprintf(stderr, "OVRSHADOWWORK gpu=%u records=%zu moving=%zu batches=%zu "
                        "command-bytes=%llu\n",
                 unsigned(gpuShadowWork),
                 gpuShadowWork ? p.shadowWork->renderable(slot) : 0,
                 gpuShadowWork ? p.shadowWork->moving(slot) : 0,
                 gpuShadowWork ? p.shadowWork->batches(slot).size() : 0,
                 static_cast<unsigned long long>(gpuShadowWork
                     ? p.shadowWork->commandStorageBytes(slot) : 0));
    const auto rectangleOrigins = [&](uint32_t views) {
      return size_t(std::count_if(
          shadows.lights.begin(), shadows.lights.end(), [&](const auto &light) {
            return light.intensityType[3] > 2.5f && light.axisU[3] > 0 &&
                   (uint32_t(light.axisV[3]) & OVR_SHADOW_VIEW_MASK) == views;
          }));
    };
    std::fprintf(
        stderr,
        "OVRSHADOW views=%u tile=%u dirty=%zu static-dirty=%zu casters=%zu "
        "dynamic=%zu omitted-lights=%u visibility=%s rectangles=%u "
        "active-rectangles=%u mode=%s "
        "required-storage=%llu required-receivers=%llu resource-budget=%llu "
        "four-origin-rectangles=%zu center-rectangles=%zu atlas-draws=%zu "
        "composed=%zu\n",
        shadows.count, shadows.tileSize, dirtyShadowViews.size(),
        dirtyStaticViews.size(), p.shadowScene.casters.size(),
        size_t(std::count(p.shadowScene.dynamicInstances.begin(),
                          p.shadowScene.dynamicInstances.end(), true)),
        shadows.omittedLights,
        !visibilityPass     ? "off"
        : rebuildVisibility ? "updated"
                            : "reused",
        visibilityCount, activeRectangles,
        p.visibilityMode == Impl::VisibilityMode::Automatic ? "auto"
        : p.visibilityMode == Impl::VisibilityMode::Forced  ? "forced"
                                                            : "direct",
        (unsigned long long)visibilityStorage,
        (unsigned long long)(visibilityPixels * p.visibilityReceiverBytes),
        (unsigned long long)p.visibilityResourceBudget, rectangleOrigins(24),
        rectangleOrigins(6), atlasDraws, composedShadowViews.size());
  }
  stampPass(5);
}

} // namespace ovr
