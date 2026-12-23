// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "geometry/regional_scene.h"
#include <algorithm>
#include "frame_recording.h"

namespace ovr {
void VulkanBackend::Impl::FrameRecording::recordCameraVisibility() {
  stampPass(38);
  const auto restoreSceneDescriptors = [&] {
    const VkDescriptorSet sets[]{s.lightingSet, textureSet, s.environmentSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                            0, 3, sets, 0, nullptr);
    if (rayActive || p.diffuseIrradiance) {
      const auto raySet = p.softwareScene ? p.softwareScene->descriptors(slot)
                                          : p.rayScene->descriptors(slot);
      vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout,
                              3, 1, &raySet, 0, nullptr);
    }
  };
  // Proxy ownership is a distinct dependency, including on depth/debug fallback
  // where ordinary condition bytes can coincide with the proxy frame's bytes.
  if (s.cameraWorkActive && instances.tracked()) {
    if (auto ordinary = p.cameraWork->outputState(slot)) {
      cameraVisibility = detail::CameraVisibilityState{
          .ordinary = *ordinary,
          .instances = instances.version(),
          .materials = s.materials,
          .textures = s.textures,
          .regional = s.regionalActive ? p.regionalScene->identity() : nullptr,
          .coverage = s.coverage ? s.coverage->conditionIdentity(slot) : nullptr,
          .matrix = matrix,
          .lighting = lighting,
          .instanceBuffer = s.instances.handle,
          .regionalCommands = s.regionalActive ? p.regionalScene->commands(slot)
                                               : VK_NULL_HANDLE,
          .regionalCounts =
              s.regionalActive ? p.regionalScene->counts(slot) : VK_NULL_HANDLE,
          .lightRevision = p.lightRevision,
#ifdef OVR_VULKAN_MESH
          .meshGeneration = p.meshScene ? p.meshScene->generation(slot) : 0,
#endif
          .width = p.width,
          .height = p.height,
          .samples = uint32_t(p.samples),
          .regionalOcclusion =
              s.regionalActive ? p.regionalScene->occlusionMode(slot) : 0u,
          .occlusion = cameraOcclusionActive,
          .strictTransforms = request.strictTransformPrecision};
    }
  }
  const bool sameVisibility = cameraVisibility && previousCameraVisibility &&
      *cameraVisibility == *previousCameraVisibility;
  // Full commands include acceptance, which changes on publication/eviction
  // without a CPU revision. Retain only the unmasked selection with proxies.
  const bool reuse = !s.coverage && sameVisibility;
  const bool retainSelection = s.coverage && s.regionalActive && sameVisibility &&
      s.coverage->decisionsReused(slot) && p.regionalScene->prepareSelectionRetention(slot);
  const bool reuseSelection = retainSelection && p.regionalScene->hasRetainedSelection(slot);
  if(s.coverage && (p.timestampsPerFrame == Impl::profileTimestampCount || p.profileCull))
    std::fprintf(stderr,"OVRREGIONALSELECTIONREUSE serial=%llu retained=%u reused=%u\n",
      static_cast<unsigned long long>(p.serial+1),unsigned(retainSelection),unsigned(reuseSelection));
  if (p.timestampsPerFrame == Impl::profileTimestampCount || p.profileCull)
    std::fprintf(stderr, "OVRCAMERAREUSE serial=%llu reused=%u tracked=%u regional=%u\n",
        static_cast<unsigned long long>(p.serial + 1), unsigned(reuse),
        unsigned(instances.tracked()), unsigned(s.regionalActive));
  if (reuse) {
    labelPass("Retained camera visibility and final commands");
    // The producer may be a previous submission on this queue. Preserve its
    // write-to-read dependency for indirect draws, decoders and diagnostics.
    VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    barrier.srcStageMask = barrier.dstStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
    barrier.dstAccessMask = VK_ACCESS_2_MEMORY_READ_BIT;
    VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.memoryBarrierCount = 1;
    dependency.pMemoryBarriers = &barrier;
    vkCmdPipelineBarrier2(s.cmd, &dependency);
    // Inactive stages still need initialized queries. Write the camera-cull
    // start before diagnostics so its subtotal includes the retained copies.
    for (uint32_t query : {43u, 44u, 45u, 39u, 40u, 46u, 47u, 48u,
                            54u, 55u, 56u, 57u, 58u})
      stampPass(query);
    stampPass(49);
    stampPass(50); // Retained mesh commands need no producer dispatch.
    if (s.regionalActive) {
      p.regionalScene->retainFinalWork(slot);
      p.regionalScene->recordDiagnostics(s.cmd, slot);
    }
    stampPass(51);
    stampPass(41);
    restoreSceneDescriptors();
    return;
  }
  const auto cameraQueries = p.timestampsPerFrame == Impl::profileTimestampCount
                                 ? p.queries : VK_NULL_HANDLE;
  const auto regionalWork = [&](VkDescriptorSet hierarchy) {
    const detail::RegionalWork::Camera camera{matrix,float(p.width),float(p.height),1.f};
    if(!retainSelection) {
      p.regionalScene->record(s.cmd,slot,camera,hierarchy,cameraQueries,queryBase+54);
      return;
    }
    if(reuseSelection)p.regionalScene->restoreSelection(s.cmd,slot,cameraQueries,queryBase+54);
    else {
      p.regionalScene->recordSelection(s.cmd,slot,camera,hierarchy,cameraQueries,queryBase+54);
      p.regionalScene->saveSelection(s.cmd,slot);
    }
    s.coverage->recordSelectionMask(s.cmd,slot);
    p.regionalScene->recordFinalWork(s.cmd,slot,cameraQueries,queryBase+58);
  };
  const bool seedFirst = s.cameraWorkActive && cameraOcclusionActive;
  // Without occluder seeds, regional selection still belongs to camera work.
  // Start that interval before selection and coverage flags; their dependency
  // order stays unchanged. Otherwise the profiler charges selection to the
  // inactive seed pass and excludes it from the camera-work subtotal.
  if (!seedFirst) {
    stampPass(43); stampPass(44); stampPass(45);
    stampPass(39);
    stampPass(40);
  }
  if (s.regionalActive) {
    if (seedFirst) {
      labelPass("Exclude regional candidates from source depth");
      p.regionalScene->recordSeedExclusion(s.cmd, slot);
    } else {
      labelPass("Regional geometry selection and work generation");
      regionalWork(VK_NULL_HANDLE);
    }
  } else if (!seedFirst) {
    for (uint32_t query = 54; query <= 58; ++query) stampPass(query);
  }
  if(s.coverage)s.coverage->recordFlags(s.cmd,slot,retainSelection && seedFirst);
  if (s.cameraWorkActive && cameraOcclusionActive) {
    beginRasterPass(0);
    labelPass("Current-frame camera occluders");
    p.cameraWork->record(s.cmd, slot, matrix, true, VK_NULL_HANDLE, p.width,
                         p.height, cameraQueries, queryBase + 43);
    VkRenderingAttachmentInfo depth{
        VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    depth.imageView = p.cameraOcclusion->beginDepth(s.cmd);
    depth.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    depth.clearValue.depthStencil = {0, 0};
    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea = {{0, 0}, {p.width, p.height}};
    rendering.layerCount = 1;
    rendering.pDepthAttachment = &depth;
    vkCmdBeginRendering(s.cmd, &rendering);
    VkViewport viewport{0, float(p.height), float(p.width), -float(p.height),
                        0, 1.f - 1e-5f};
    vkCmdSetViewport(s.cmd, 0, 1, &viewport);
    vkCmdSetScissor(s.cmd, 0, 1, &rendering.renderArea);
    vkCmdSetDepthBias(s.cmd, -4, 0, 0);
    const auto layout = materials ? p.materialLayout : p.layout;
    const VkDescriptorSet sets[]{s.lightingSet,
                                 materials ? materials->set : textureSet};
    vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0,
                            2, sets, 0, nullptr);
    if (p.indexCount) {
      p.bindSceneVertices(s.cmd, s.instances.handle, instances.size());
      vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
    }
    vkCmdPushConstants(s.cmd, layout, graphicsPushStages, 0, 64, matrix.data());
    const auto batches = p.cameraWork->batches(slot);
    const auto &depthPipelines =
        scenePipelines.depthPipelines[p.samples == VK_SAMPLE_COUNT_4_BIT];
    CameraIndexBinding indexBinding{p,s.cmd};
    // This pass writes only the occluder depth, which is order independent,
    // so visit batches grouped by render state and skip repeated state.
    // Plan-order batches alternate material classes between draws; binding
    // per batch cost about 0.8 ms of recording per frame on Factory.
    auto &order = seedBatchOrder;
    order.clear();
    order.reserve(batches.size());
    for (uint32_t i = 0; i < batches.size(); ++i) {
      const auto &b = batches[i];
      // Default MSAA interpolation locations may differ between the depth and
      // visibility programs. A cutout therefore cannot prove conservative 4x
      // coverage even with matching sample counts. Seed only constant-opaque
      // materials; their fully covered samples remain safe for MIN reduction.
      if (p.samples == VK_SAMPLE_COUNT_4_BIT && b.opacity)
        continue;
      const uint64_t key = (uint64_t(materials ? b.materialClass : 0) << 4) |
          (uint64_t(!materials && b.opacity) << 3) |
          (uint64_t(b.rebasedIndices) << 2) | (uint64_t(b.cull) << 1) |
          uint64_t(b.clockwise);
      order.push_back((key << 32) | i);
    }
    std::sort(order.begin(), order.end());
    VkPipeline boundPipeline = VK_NULL_HANDLE;
    int boundCull = -1, boundFront = -1;
    for (const uint64_t entry : order) {
      const auto &b = batches[uint32_t(entry)];
      indexBinding.bind(b);
      const auto pipeline =
          materials   ? materials->programs->classes[b.materialClass].depth
          : b.opacity ? depthPipelines.opacity
                      : depthPipelines.opaque;
      if (pipeline != boundPipeline) {
        vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
        boundPipeline = pipeline;
        boundCull = boundFront = -1; // Re-apply sidedness after any bind.
      }
      if (int(b.cull) != boundCull) {
        vkCmdSetCullMode(s.cmd,
                         b.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE);
        boundCull = b.cull;
      }
      if (int(b.clockwise) != boundFront) {
        vkCmdSetFrontFace(s.cmd, b.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                             : VK_FRONT_FACE_COUNTER_CLOCKWISE);
        boundFront = b.clockwise;
      }
      vkCmdDrawIndexedIndirectCount(
          s.cmd, p.cameraWork->commands(slot),
          VkDeviceSize(b.firstCommand) * sizeof(VkDrawIndexedIndirectCommand),
          p.cameraWork->counts(slot), VkDeviceSize(b.countIndex) * 4, b.maxCommands,
          sizeof(VkDrawIndexedIndirectCommand));
    }
    vkCmdEndRendering(s.cmd);
    endRasterPass(0);
    vkCmdSetDepthBias(s.cmd, 0, 0, 0);
    sidednessKnown = false;
    stampPass(39);
    labelPass("Current-frame camera depth hierarchy");
    p.cameraOcclusion->build(s.cmd, slot);
    stampPass(40);
    if (s.regionalActive) {
      labelPass("Regional visibility selection and final commands");
      // Every prospective regional source was excluded from seed. Any later
      // admission/traversal/bin failure can restore its original safely.
      // Final commands are generated once, after hierarchical/cluster culling.
      regionalWork(p.cameraOcclusion->set());
    } else {
      for (uint32_t query = 54; query <= 58; ++query) stampPass(query);
    }
    labelPass("GPU occlusion camera culling");
    if(s.coverage)s.coverage->recordFlags(s.cmd,slot);
    p.cameraWork->record(s.cmd, slot, matrix, false, p.cameraOcclusion->set(),
                         p.width, p.height, cameraQueries, queryBase + 46);
    // Later receiver/AO passes use the ordinary scene layout. Restore its
    // descriptor prefix after the generated material coverage layout.
    restoreSceneDescriptors();
  } else {
    if (s.cameraWorkActive) {
      labelPass("GPU camera culling and stable compaction");
      p.cameraWork->record(s.cmd, slot, matrix, false, VK_NULL_HANDLE, p.width,
                           p.height, cameraQueries, queryBase + 46);
    } else {
      stampPass(46); stampPass(47); stampPass(48);
    }
  }
  // Reuse the formerly unreported coarse regional timestamps. Selection is
  // already measured by 54..58; separate final mesh work from diagnostics.
  stampPass(49);
#ifdef OVR_VULKAN_MESH
  if (p.meshScene && p.meshScene->active(slot)) {
    labelPass("Mesh color work generation");
    p.meshScene->record(s.cmd, slot);
  }
#endif
  stampPass(50);
  if (s.regionalActive)
    p.regionalScene->recordDiagnostics(s.cmd, slot);
  stampPass(51);
  stampPass(41);
}
} // namespace ovr
