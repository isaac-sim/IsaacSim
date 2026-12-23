// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "frame_recording.h"
#include "geometry/regional_scene.h"
#include <ovr/detail/regional_raster_layout.h>

namespace ovr {
void VulkanBackend::Impl::FrameRecording::copyIdentityDepthForAo() {
  if (const char *profile = std::getenv("OVR_PROFILE_NATIVE_PHASES");
      profile && std::strcmp(profile, "1") == 0) {
    // Report the draws that produced the AO inputs, even when shared.
    const size_t batches = gpuCamera ? p.cameraWork->batches(slot).size() : 0;
    std::fprintf(stderr,
                 "OVRAOWORK serial=%llu gpu_camera=%u regional=0 camera_batches=%zu "
                 "regional_batches=0 indirect_calls=%zu direct_draws=%zu "
                 "material_batches=0 material_regional_batches=0 shared_identity=1\n",
                 static_cast<unsigned long long>(p.serial + 1), unsigned(gpuCamera),
                 batches, batches, gpuCamera ? size_t(0) : opaqueDraws.size());
  }
  // Keep the AO snapshot independent of later writes to the camera depth.
  constexpr auto depthTests = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
  constexpr auto depthAccess = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                               VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
  p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
            depthTests, depthAccess, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
  p.barrier(s.cmd, s.aoDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
            VK_PIPELINE_STAGE_2_NONE, 0, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
  VkImageCopy region{};
  region.srcSubresource = region.dstSubresource = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 0, 1};
  region.extent = {p.width, p.height, 1};
  vkCmdCopyImage(s.cmd, s.depth.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                 s.aoDepth.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
  p.barrier(s.cmd, s.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, depthTests, depthAccess);
  p.barrier(s.cmd, s.aoDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}

void VulkanBackend::Impl::FrameRecording::recordAoGeometry() {
  // Slot fence has completed all prior use. Discard the old prepass contents.
  p.barrier(s.cmd, s.aoDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_NONE, 0,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  p.barrier(s.cmd, s.aoNormal.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_NONE, 0,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  VkRenderingAttachmentInfo normal{
      VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  normal.imageView = s.aoNormal.view;
  normal.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  normal.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  normal.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  VkRenderingAttachmentInfo depth{
      VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  depth.imageView = s.aoDepth.view;
  depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  depth.clearValue.depthStencil = {0, 0};
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea = {{0, 0}, {p.width, p.height}};
  rendering.layerCount = 1;
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachments = &normal;
  rendering.pDepthAttachment = &depth;
  vkCmdBeginRendering(s.cmd, &rendering);
  VkViewport viewport{0, float(p.height), float(p.width), -float(p.height), 0,
                      1};
  vkCmdSetViewport(s.cmd, 0, 1, &viewport);
  vkCmdSetScissor(s.cmd, 0, 1, &rendering.renderArea);
  size_t cameraBatches{}, regionalBatches{}, indirectCalls{}, directDraws{};
  size_t materialBatches{}, materialRegionalBatches{};
  if (p.indexCount) {
    const auto graphicsLayout = materials ? p.materialLayout : p.layout;
    const VkDescriptorSet sceneSets[]{s.lightingSet, materials ? materials->set : textureSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, graphicsLayout,
                            0, 2, sceneSets, 0, nullptr);
    p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
    vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    vkCmdPushConstants(s.cmd, graphicsLayout, graphicsPushStages, 0, 64,
                       matrix.data());
    VkPipeline current{};
    const auto bindPipeline = [&](bool opacity, uint32_t materialClass) {
      const auto selected = materials
          ? materials->programs->classes[rasterLit ? 0 : materialClass].aoPrepass
          : hasOpacity && opacity
              ? scenePipelines.aoOpacityPrepass
              : scenePipelines.aoPrepass;
      if (!selected) throw std::logic_error("Missing material AO pipeline");
      materialBatches += bool(materials);
      if (selected != current) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, selected);
        current = selected;
      }
    };
    if (s.cameraWorkActive) {
      const auto setState = [&](const auto &batch) {
        lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
        lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                   : VK_FRONT_FACE_COUNTER_CLOCKWISE;
        vkCmdSetCullMode(s.cmd, lastCull);
        vkCmdSetFrontFace(s.cmd, lastFront);
        sidednessKnown = true;
      };
      // Match needsOpacity's conservative coverage for generated materials.
      // Common material coverage is already part of the camera batch key.
      const bool programCoverage = s.materials && !s.materials->common;
      const auto batches = p.cameraWork->batches(slot);
      cameraBatches = batches.size();
      {
        CameraIndexBinding indexBinding{p,s.cmd};
        for (const auto &batch : batches) {
          indexBinding.bind(batch);
          bindPipeline(batch.opacity || programCoverage, batch.materialClass);
          setState(batch);
          vkCmdDrawIndexedIndirectCount(
              s.cmd, p.cameraWork->commands(slot),
              VkDeviceSize(batch.firstCommand) *
                  sizeof(VkDrawIndexedIndirectCommand),
              p.cameraWork->counts(slot), VkDeviceSize(batch.countIndex) * 4,
              batch.maxCommands, sizeof(VkDrawIndexedIndirectCommand));
          ++indirectCalls;
        }
      }
      if (s.regionalActive) {
        // AO consumes the same packed original/derived positions as color;
        // successful replacements are already suppressed in CameraWork.
        const auto &scene = *p.regionalScene;
        vkCmdBindIndexBuffer(s.cmd, scene.indices(), 0, VK_INDEX_TYPE_UINT32);
        const auto geometry = p.surfaceBuffer->set(slot);
        vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                graphicsLayout, 4, 1, &geometry, 0, nullptr);
        const uint32_t parameters[]{0, uint32_t(p.vertexCount), uint32_t(p.splitVertices),
            p.regionalProvokingIndices ? OVR_RASTER_REGIONAL_PROVOKING_BIT : 0u};
        vkCmdPushConstants(s.cmd, graphicsLayout, graphicsPushStages,
                           64, sizeof(parameters), parameters);
        const auto regional = scene.batches(slot);
        const auto slices = scene.slices(slot);
        regionalBatches = regional.size();
        for (size_t i = 0; i < regional.size(); ++i) {
          // Match camera coverage for Surface cutouts, including common
          // records; generated programs retain their conservative evaluator.
          const auto pipeline = materials
              ? materials->programs->classes[rasterLit ? 0 : regional[i].materialClass].aoRegionalPrepass
              : hasOpacity && regional[i].needsCoverage
                  ? scenePipelines.aoRegionalOpacityPrepass : scenePipelines.aoRegionalPrepass;
          if (!pipeline) throw std::logic_error("Missing regional material AO pipeline");
          materialRegionalBatches += bool(materials);
          if (pipeline != current) {
            vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
            current = pipeline;
          }
          setState(regional[i]);
          const auto &slice = slices[i];
          for (uint32_t j = 0; j < slice.countCount; ++j) {
            const uint32_t offset = j * scene.maxDraws();
            vkCmdDrawIndexedIndirectCount(
                s.cmd, scene.commands(slot),
                VkDeviceSize(slice.first + offset) *
                    sizeof(VkDrawIndexedIndirectCommand),
                scene.counts(slot), VkDeviceSize(slice.firstCount + j) * 4,
                std::min(scene.maxDraws(), slice.capacity - offset),
                sizeof(VkDrawIndexedIndirectCommand));
            ++indirectCalls;
          }
        }
        vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
      }
    } else {
      for (const auto &draw : opaqueDraws) {
        bindPipeline(hasOpacity && needsOpacity(draw.firstInstance),
                     materials && !rasterLit ? materials->classes[draw.firstInstance] : 0);
        drawIndexed(draw);
        ++directDraws;
      }
    }
  }
  vkCmdEndRendering(s.cmd);
  if (const char *profile = std::getenv("OVR_PROFILE_NATIVE_PHASES");
      profile && std::strcmp(profile, "1") == 0)
    std::fprintf(
        stderr,
        "OVRAOWORK serial=%llu gpu_camera=%u regional=%u camera_batches=%zu "
        "regional_batches=%zu indirect_calls=%zu direct_draws=%zu "
        "material_batches=%zu material_regional_batches=%zu\n",
        static_cast<unsigned long long>(p.serial + 1),
        unsigned(s.cameraWorkActive), unsigned(s.regionalActive),
        cameraBatches, regionalBatches, indirectCalls, directDraws,
        materialBatches, materialRegionalBatches);
  p.barrier(s.cmd, s.aoDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
            VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}

void VulkanBackend::Impl::FrameRecording::recordAo() {
  if (!depthOnly && aoEnabled) {
    if (identityAo)
      copyIdentityDepthForAo();
    else
      recordAoGeometry();
    p.barrier(s.cmd, s.aoNormal.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
              VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    for (auto image : {s.aoRaw.handle, s.aoBlur.handle})
      p.barrier(s.cmd, image, VK_IMAGE_ASPECT_COLOR_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                VK_PIPELINE_STAGE_2_NONE, 0,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    stampPass(8);
    labelPass("Ambient occlusion");
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0,
                            1, &s.lightingSet, 0, nullptr);
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.aoPipeline);
    vkCmdDispatch(s.cmd, ((p.width + 1) / 2 + 7) / 8,
                  ((p.height + 1) / 2 + 7) / 8, 1);
    p.barrier(s.cmd, s.aoRaw.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    stampPass(9);
    labelPass("AO filter");
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.aoBlurPipeline);
    vkCmdDispatch(s.cmd, ((p.width + 1) / 2 + 7) / 8,
                  ((p.height + 1) / 2 + 7) / 8, 1);
    p.barrier(s.cmd, s.aoBlur.handle, VK_IMAGE_ASPECT_COLOR_BIT,
              VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    s.aoInitialized = true;
    s.aoDepthCurrent = true;
  } else {
    if (!depthOnly && !s.aoInitialized) {
      // Disabled AO must not dispatch a viewport-sized initialization pass.
      // Statically referenced descriptors still need valid layouts even when
      // the uniform controls skip their reads. Enabled AO overwrites all data.
      p.barrier(s.cmd, s.aoDepth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
                VK_IMAGE_LAYOUT_UNDEFINED,
                VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_NONE, 0,
                VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
      p.barrier(
          s.cmd, s.aoNormal.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_NONE, 0, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
      for (auto image : {s.aoRaw.handle, s.aoBlur.handle})
        p.barrier(s.cmd, image, VK_IMAGE_ASPECT_COLOR_BIT,
                  VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                  VK_PIPELINE_STAGE_2_NONE, 0,
                  VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                  VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
      s.aoInitialized = true;
    }
    // Keep all query results defined when a warmed slot skips AO entirely.
    stampPass(8);
    stampPass(9);
  }
}

} // namespace ovr
