// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "frame_recording.h"
#include <ovr/detail/regional_raster_layout.h>
namespace ovr {
void VulkanBackend::Impl::prepareRegionalMesh(unsigned slot, bool enabled) {
  enabled = enabled && meshMaxGroups && !meshUnavailable;
  if (enabled && !meshRaster) {
    try {
      auto raster = std::make_unique<detail::RegionalMeshRaster>(
          device, pipelineCache->handle(),
          std::span<const VkDescriptorSetLayout>(pipelineSetLayouts).first(5),
          samples);
      auto scene = std::make_unique<detail::RegionalMeshScene>(
          physical, device, *regionalScene, meshMaxGroups, profileRegional);
      meshRaster = std::move(raster);
      meshScene = std::move(scene);
      pipelineCache->markDirty();
    } catch (const detail::ComputeProgram::Unavailable &e) {
      std::fprintf(stderr,
                   "OVRMESH unavailable=%s; retaining indexed rendering\n",
                   e.what());
      meshUnavailable = true;
      enabled = false;
    } catch (const std::bad_alloc &) {
      std::fprintf(
          stderr,
          "OVRMESH unavailable=host-allocation; retaining indexed rendering\n");
      meshUnavailable = true;
      enabled = false;
    }
  }
  if (meshScene && meshScene->prepare(slot, enabled))
    meshRaster->prepare(slot, meshScene->pairs(slot));
}
void VulkanBackend::Impl::FrameRecording::recordRegionalMeshIdentity() {
  if (!p.meshScene || !p.meshScene->active(slot))
    return;
  const auto &work = *p.meshScene;
  const auto batches = p.regionalScene->batches(slot);
  const std::array<VkDescriptorSet, 5> sets{s.lightingSet, textureSet,
                                            s.environmentSet, VK_NULL_HANDLE,
                                            p.surfaceBuffer->set(slot)};
  for (uint32_t i = 0; i < batches.size(); ++i) {
    const auto &bin = work.bins(slot)[i];
    if (!bin.pairCapacity)
      continue;
    const auto &batch = batches[i];
    p.meshRaster->bind(s.cmd, slot, sets, batch.needsCoverage);
    lastCull = batch.cull ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
    lastFront = batch.clockwise ? VK_FRONT_FACE_CLOCKWISE
                                : VK_FRONT_FACE_COUNTER_CLOCKWISE;
    vkCmdSetCullMode(s.cmd, lastCull);
    vkCmdSetFrontFace(s.cmd, lastFront);
    sidednessKnown = true;
    const uint32_t control =
        (p.splitVertices ? OVR_RASTER_SPLIT_VERTICES_BIT : 0u) |
        (batch.cull ? 0u : OVR_RASTER_CORRECT_REFLECTION_BIT);
    for (uint32_t j = 0; j < bin.dispatchCapacity; ++j) {
      const auto first = j * work.maxGroups();
      p.meshRaster->draw(s.cmd, matrix, bin.firstPair + first,
                         std::min(work.maxGroups(), bin.pairCapacity - first),
                         uint32_t(p.vertexCount), control,
                         work.dispatches(slot),
                         VkDeviceSize(bin.firstDispatch + j) *
                             sizeof(VkDrawMeshTasksIndirectCommandEXT));
    }
  }
  // Mesh has a distinct push range/layout. Re-establish ordinary descriptor
  // compatibility before later resolve/debug passes use the shared scene.
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 0,
                          3, sets.data(), 0, nullptr);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p.layout, 4,
                          1, &sets[4], 0, nullptr);
}
} // namespace ovr
