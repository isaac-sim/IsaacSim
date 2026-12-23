// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "frame_recording.h"
#include "geometry/regional_scene.h"
#include <ovr/detail/regional_raster_layout.h>
namespace ovr {
VkPipeline VulkanBackend::Impl::FrameRecording::recordRegional(bool deferred) {
  const auto &scene = *p.regionalScene;
  vkCmdBindIndexBuffer(s.cmd, scene.indices(), 0, VK_INDEX_TYPE_UINT32);
  const auto geometry = p.surfaceBuffer->set(slot);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          p.materialLayout, 4, 1, &geometry, 0, nullptr);
  const uint32_t parameters[]{0, uint32_t(p.vertexCount), uint32_t(p.splitVertices), 0};
  vkCmdPushConstants(s.cmd, p.materialLayout, graphicsPushStages,
                     64, sizeof(parameters), parameters);
  VkPipeline current{};
  const auto setState = [&](const detail::RegionalPlan::Batch &batch) {
    lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
    lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                : VK_FRONT_FACE_COUNTER_CLOCKWISE;
    vkCmdSetCullMode(s.cmd, lastCull);
    vkCmdSetFrontFace(s.cmd, lastFront);
    setRasterControl(batch.cull, p.regionalProvokingIndices ? OVR_RASTER_REGIONAL_PROVOKING_BIT : 0u);
    sidednessKnown = true;
  };
  const auto batches = scene.batches(slot);
  for (uint32_t i = 0; i < batches.size(); ++i) {
    const auto &batch = batches[i];
    const auto &program =
        materials->programs->classes[rasterLit ? 0 : batch.materialClass];
    const auto pipeline = deferred ? program.diffusePrepareRegional
                                   : program.regionalVariants[materialVariant];
    if (!pipeline)
      throw std::logic_error("Missing regional material pipeline");
    if (pipeline != current) {
      vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
      current = pipeline;
    }
    setState(batch);
    regionalCoverageBatches += batch.needsCoverage;
    const auto &slice = scene.slices(slot)[i];
    for (uint32_t j = 0; j < slice.countCount; ++j) {
      const uint32_t offset = j * scene.maxDraws();
      vkCmdDrawIndexedIndirectCount(
          s.cmd, scene.commands(slot),
          VkDeviceSize(slice.first + offset) *
              sizeof(VkDrawIndexedIndirectCommand),
          scene.counts(slot), VkDeviceSize(slice.firstCount + j) * 4,
          std::min(scene.maxDraws(), slice.capacity - offset),
          sizeof(VkDrawIndexedIndirectCommand));
    }
  }
  // Ordinary CameraWork retains the full source plan, using GPU status to
  // suppress successful regional replacements. Overflow therefore preserves
  // its existing frustum, hierarchy and occlusion culling instead of drawing
  // entire original ranges directly.
  vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
  return current;
}

void VulkanBackend::Impl::FrameRecording::recordRegionalIdentity() {
  const auto &scene = *p.regionalScene;
  VkBuffer counts = scene.counts(slot);
#ifdef OVR_VULKAN_MESH
  if (p.meshScene && p.meshScene->active(slot))
    counts = p.meshScene->counts(slot);
#endif
  vkCmdBindIndexBuffer(s.cmd, scene.indices(), 0, VK_INDEX_TYPE_UINT32);
  const VkDescriptorSet sets[]{s.lightingSet, textureSet};
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          p.layout, 0, 2, sets, 0, nullptr);
  const auto geometry = p.surfaceBuffer->set(slot);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          p.layout, 4, 1, &geometry, 0, nullptr);
  vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages, 0, 64, matrix.data());
  const auto batches = scene.batches(slot);
  for (uint32_t i = 0; i < batches.size(); ++i) {
    const auto &batch = batches[i];
    const auto pipeline = scenePipelines.surfaceIdRegionalPipelines[batch.needsCoverage];
    if (!pipeline) throw std::logic_error("Missing regional identity pipeline");
    vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    regionalCoverageBatches += batch.needsCoverage;
    lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
    lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                : VK_FRONT_FACE_COUNTER_CLOCKWISE;
    vkCmdSetCullMode(s.cmd, lastCull);
    vkCmdSetFrontFace(s.cmd, lastFront);
    sidednessKnown = true;
    const auto &slice = scene.slices(slot)[i];
    for (uint32_t j = 0; j < slice.countCount; ++j) {
      const uint32_t offset = j * scene.maxDraws();
      const uint32_t parameters[]{slice.first + offset, 0, uint32_t(p.vertexCount),
          (p.splitVertices ? OVR_RASTER_SPLIT_VERTICES_BIT : 0u) |
          (batch.cull ? 0u : OVR_RASTER_CORRECT_REFLECTION_BIT)};
      vkCmdPushConstants(s.cmd, p.layout, graphicsPushStages,
                         64, sizeof(parameters), parameters);
      vkCmdDrawIndexedIndirectCount(
          s.cmd, scene.commands(slot),
          VkDeviceSize(slice.first + offset) *
              sizeof(VkDrawIndexedIndirectCommand),
          counts, VkDeviceSize(slice.firstCount + j) * 4,
          std::min(scene.maxDraws(), slice.capacity - offset),
          sizeof(VkDrawIndexedIndirectCommand));
    }
  }
#ifdef OVR_VULKAN_MESH
  recordRegionalMeshIdentity();
#endif
  vkCmdBindIndexBuffer(s.cmd, p.indices.handle, 0, VK_INDEX_TYPE_UINT32);
}
} // namespace ovr
