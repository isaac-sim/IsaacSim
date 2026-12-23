// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace ovr {

VulkanBackend::Impl::VisibilityTargets::~VisibilityTargets() {
  owner->destroy(position);
  owner->destroy(normal);
}

auto VulkanBackend::Impl::disableVisibility() -> void {
  // A failed optional allocation must not strand memory or invalidate the
  // immutable lighting-table binding used by ordinary shading.
  check(waitDeviceIdle());
  VkDescriptorBufferInfo tables{lightingData.handle, 0,
                                sizeof(detail::LightingTables)};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstBinding = 12;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &tables;
  for (auto &slot : slots) {
    write.dstSet = slot.lightingSet;
    vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
  }
  visibilityTargets.clear();
  destroy(visibilityData);
  clearVisibility(device);
  commonMaterialPipelines.clearVisibility(device);
  minimalPipelines.clearVisibility(device);
  minimalCommonPipelines.clearVisibility(device);
  for (auto *pipeline : {&visibilityPipeline, &denseVisibilityPipeline,
                         &visibilityBoundsPipeline, &surfaceReceiverPipeline}) {
    if (*pipeline)
      vkDestroyPipeline(device, *pipeline, nullptr);
    *pipeline = VK_NULL_HANDLE;
  }
  visibilityRequested = false;
  shadowReuseSerial = 0;
}

auto VulkanBackend::Impl::prepareVisibility(uint32_t count) -> void {
  if (!visibilityTargets.matches(width, height)) {
    // Every lighting descriptor can reference these receivers. Retire their
    // frame users before switching bindings or evicting an idle extent.
    waitViewSlots();
    auto &targets = visibilityTargets.acquire(width, height, [&] {
      auto next = std::make_unique<VisibilityTargets>(this);
      for (auto *target : {&next->position, &next->normal})
        image(*target, VK_FORMAT_R32G32B32A32_SFLOAT,
              VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
                  (surfaceResolveRequested && samples == VK_SAMPLE_COUNT_1_BIT
                       ? VK_IMAGE_USAGE_STORAGE_BIT : 0),
              VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1, samples);
      return next;
    });
    const auto &position = targets.position;
    const auto &normal = targets.normal;
    visibilitySceneRevision = 0;
    shadowReuseSerial = 0;
    VkDescriptorImageInfo images[]{
        {depthSampler, position.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {depthSampler, normal.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
        {VK_NULL_HANDLE, position.view, VK_IMAGE_LAYOUT_GENERAL},
        {VK_NULL_HANDLE, normal.view, VK_IMAGE_LAYOUT_GENERAL}};
    VkWriteDescriptorSet writes[4]{};
    const uint32_t writeCount =
        surfaceResolveRequested && samples == VK_SAMPLE_COUNT_1_BIT ? 4 : 2;
    for (uint32_t i = 0; i < writeCount; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstBinding = 16 + i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = i < 2
                                     ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                                     : VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
      writes[i].pImageInfo = &images[i];
    }
    for (auto &slot : slots) {
      for (uint32_t i = 0; i < writeCount; ++i)
        writes[i].dstSet = slot.lightingSet;
      vkUpdateDescriptorSets(device, writeCount, writes, 0, nullptr);
    }
  }
  // Visibility follows the immutable vec4 tables in the same buffer. At 4x
  // MSAA each word packs two binary16 values; 1x retains full float
  // precision. This preserves the minimum limit of four fragment storage
  // buffers.
  static_assert(sizeof(detail::LightingTables) / sizeof(float) ==
                OVR_LIGHTING_TABLE_FLOATS);
  const size_t ordinaryBytes =
      sizeof(detail::LightingTables) +
      size_t(width) * height * count *
          (samples == VK_SAMPLE_COUNT_4_BIT ? 2 : 1) * sizeof(float) +
      (boundedVisibility
           ? size_t(count) * OVR_VISIBILITY_WORK_WORDS * sizeof(uint32_t)
           : 0);
  // Optional reuse/audit state: exact prior receiver bits and changed depth.
  // Tile reuse shares one equality flag per tile instead of one per pixel.
  const size_t comparisonBytes =
      (profileShadowReuse || reuseShadowTiles)
          ? (OVR_SHADOW_REUSE_HEADER_WORDS + OVR_SHADOW_REUSE_MASK_WORDS +
             size_t(width) * height * shadowReceiverWords) *
                sizeof(uint32_t)
          : 0;
  const size_t tileCount = size_t((width + 7) / 8) * ((height + 7) / 8);
  const size_t tileBytes =
      reuseShadowTiles
          ? (OVR_SHADOW_TILE_SAT_WORDS +
             size_t(count) * tileCount * OVR_SHADOW_TILE_RECORD_WORDS +
             size_t(count) * (OVR_SHADOW_TILE_QUEUE_HEADER_WORDS + tileCount) +
             tileCount) *
                sizeof(uint32_t)
          : 0;
  // Last, every pixel's roughness for the specular lobe rays (areaSpecularLobe; mesh.frag areaStoreRoughness reads
  // its position from the buffer's length, so it stays last).
  const size_t roughnessBytes = areaSpecularLobe() ? size_t(width) * height * sizeof(float) : 0;
  const size_t bytes = ordinaryBytes + comparisonBytes + tileBytes + roughnessBytes;
  if (profileShadowReuse || reuseShadowTiles) {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    if (bytes > properties.limits.maxStorageBufferRange ||
        bytes / sizeof(uint32_t) > UINT32_MAX)
      throw std::invalid_argument(
          "Shadow reuse diagnostic exceeds storage range");
  }
  // A larger viewport can require shrinking an old high-light-count buffer:
  // retained capacity must obey the same total budget as a fresh allocation.
  const uint64_t receiverBytes =
      uint64_t(width) * height * uint32_t(samples) * visibilityReceiverBytes;
  if ((profileShadowReuse || reuseShadowTiles) &&
      bytes + receiverBytes > visibilityResourceBudget)
    throw std::invalid_argument(
        "Shadow reuse diagnostic exceeds visibility resource budget");
  if (visibilityBytes < bytes ||
      visibilityBytes + receiverBytes > visibilityResourceBudget) {
    // Allocation changes are rare. Drain every reader before replacing the
    // shared buffer or updating descriptor sets belonging to other slots.
    check(waitDeviceIdle());
    Buffer next;
    buffer(next, bytes,
           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
               ((profileShadowWork || profileShadowReuse || profileShadowTiles)
                    ? VK_BUFFER_USAGE_TRANSFER_SRC_BIT
                    : 0) |
               VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,
           false);
    destroy(visibilityData);
    visibilityData = next;
    visibilityBytes = bytes;
    visibilityTablesInitialized = false;
    visibilitySceneRevision = 0;
    shadowReuseSerial = 0;
    VkDescriptorBufferInfo info{next.handle, 0, bytes};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstBinding = 12;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = &info;
    for (auto &s : slots) {
      write.dstSet = s.lightingSet;
      vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
    }
  }
}

auto VulkanBackend::Impl::prepareLightBuffers(Slot &slot, size_t clusters,
                                              bool authoredShadows) -> void {
  bool changed = false;
  const auto layout = lighting::lightBufferLayout(lights.records.size(), photometry.get(), SIZE_MAX,
                                                  lightFarField.words());
  const size_t required = std::max(layout.bytes(), sizeof(detail::LightRecord));
  if (required > slot.lightBytes) {
    Buffer next;
    buffer(next, required,
           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    destroy(slot.lights);
    slot.lights = next;
    slot.lightBytes = required;
    slot.photometryLightCount = SIZE_MAX;
    slot.lightRevision = 0;
    changed = true;
  }
  const size_t entries = clusters * clusterLightsPerCell;
  if (!slot.clusterTotal.handle)
    buffer(slot.clusterTotal, 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
  if (clusters > slot.clusterCapacity || entries > slot.clusterEntries ||
      (clusters > 1 && entries <= slot.clusterEntries / 4)) {
    Buffer counts, indices;
    try {
      // Cell counts, cell offsets, group offsets, the assignment total, then
      // each cell's world bounding box (6 floats, clusters.comp H56),
      // followed by the global light count and first common suffix index.
      buffer(counts, (8 * clusters + (clusters + 255) / 256 + 3) * 4,
             VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
             false);
      buffer(indices, entries * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
             false);
    } catch (...) {
      destroy(counts);
      destroy(indices);
      throw;
    }
    destroy(slot.clusterCounts);
    destroy(slot.clusterIndices);
    slot.clusterCounts = counts;
    slot.clusterIndices = indices;
    slot.clusterCapacity = clusters;
    slot.clusterEntries = entries;
    changed = true;
  }
  if (changed) {
    VkDescriptorBufferInfo infos[]{
        {slot.lights.handle, 0, VK_WHOLE_SIZE},
        {slot.clusterCounts.handle, 0, VK_WHOLE_SIZE},
        {slot.clusterIndices.handle, 0, VK_WHOLE_SIZE},
        {slot.clusterParams.handle, 0, sizeof(detail::ClusterParams)}};
    VkWriteDescriptorSet writes[4]{};
    for (uint32_t i = 0; i < 4; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = slot.lightingSet;
      writes[i].dstBinding = 8 + i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = i == 3 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                        : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      writes[i].pBufferInfo = &infos[i];
    }
    vkUpdateDescriptorSets(device, 4, writes, 0, nullptr);
  }
  // The far field sits after the photometric tail, so a moved tail rewrites it.
  bool writeFarField = false;
  if (slot.photometry != photometry || slot.photometryLightCount != lights.records.size()) {
    lighting::writeLightPhotometry(
        {static_cast<std::byte*>(slot.lights.mapped), slot.lightBytes},
        lights.records.size(), photometry.get(), lightFarField.words());
    slot.photometry = photometry;
    slot.photometryLightCount = lights.records.size();
    slot.shadowRangeState.reset(); // The tail's ranges are unbounded again.
    writeFarField = true;
  }
  if (slot.lightRevision != lightRevision ||
      (slot.lightRecordsShadowed && !authoredShadows)) {
    if (!lights.records.empty())
      std::memcpy(slot.lights.mapped, lights.records.data(),
                  lights.records.size() * sizeof(detail::LightRecord));
    writeFarField |= slot.lightRevision != lightRevision;
    slot.lightRevision = lightRevision;
  }
  if (writeFarField)
    lightFarField.write({static_cast<std::byte *>(slot.lights.mapped) +
                             size_t(layout.farFieldWord) * 4,
                         slot.lightBytes - size_t(layout.farFieldWord) * 4});
}

auto VulkanBackend::Impl::aoTargets(Image &depth, Image &normal, Image &raw,
                                    Image &blur, bool fullResolution) -> void {
  const uint32_t targetWidth = fullResolution ? width : 1;
  const uint32_t targetHeight = fullResolution ? height : 1;
  image(depth, VK_FORMAT_D32_SFLOAT,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
            VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
        VK_IMAGE_ASPECT_DEPTH_BIT, targetWidth, targetHeight);
  image(normal, VK_FORMAT_R16G16B16A16_SFLOAT,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
        VK_IMAGE_ASPECT_COLOR_BIT, targetWidth, targetHeight);
  for (auto target : {&raw, &blur})
    image(*target, VK_FORMAT_R32_SFLOAT,
          VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, (targetWidth + 1) / 2,
          (targetHeight + 1) / 2);
}

auto VulkanBackend::Impl::ensureAoTargets(Slot &slot) -> void {
  if (slot.aoFullResolution)
    return;
  Image depth, normal, raw, blur;
  try {
    aoTargets(depth, normal, raw, blur, true);
  } catch (...) {
    destroy(depth);
    destroy(normal);
    destroy(raw);
    destroy(blur);
    throw;
  }
  // Only this slot's completed fence is required; other slots may still be
  // rendering with their own descriptors and targets.
  destroy(slot.aoDepth);
  destroy(slot.aoNormal);
  destroy(slot.aoRaw);
  destroy(slot.aoBlur);
  slot.aoDepth = depth;
  slot.aoNormal = normal;
  slot.aoRaw = raw;
  slot.aoBlur = blur;
  slot.aoFullResolution = true;
  slot.aoInitialized = false;
  updateAoDescriptors(slot);
}

auto VulkanBackend::Impl::updateAoDescriptors(Slot &slot) -> void {
  VkDescriptorImageInfo infos[]{
      {depthSampler, slot.aoDepth.view,
       VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {depthSampler, slot.aoNormal.view,
       VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {depthSampler, slot.aoRaw.view, VK_IMAGE_LAYOUT_GENERAL},
      {VK_NULL_HANDLE, slot.aoRaw.view, VK_IMAGE_LAYOUT_GENERAL},
      {aoSampler, slot.aoBlur.view, VK_IMAGE_LAYOUT_GENERAL},
      {VK_NULL_HANDLE, slot.aoBlur.view, VK_IMAGE_LAYOUT_GENERAL}};
  VkWriteDescriptorSet writes[6]{};
  for (uint32_t i = 0; i < 6; ++i) {
    writes[i].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[i].dstSet = slot.lightingSet;
    writes[i].dstBinding = i + 2;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = i == 3 || i == 5
                                   ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                                   : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    writes[i].pImageInfo = &infos[i];
  }
  vkUpdateDescriptorSets(device, 6, writes, 0, nullptr);
}

} // namespace ovr

namespace ovr {
// Size the explicit list from the previous assignment total after the
// slot fence. Require sustained underuse before reclaiming an old peak.
void VulkanBackend::Impl::observeClusterTotal(Slot &slot) {
  if (!slot.clusterTotalCells || !slot.clusterTotal.mapped)
    return;
  uint32_t total = 0;
  std::memcpy(&total, slot.clusterTotal.mapped, sizeof(total));
  const uint64_t cells = slot.clusterTotalCells;
  slot.clusterTotalCells = 0;
  if (timestampsPerFrame == profileTimestampCount)
    std::fprintf(stderr,
                 "OVRCLUSTERSTORAGE cells=%zu stored=%u capacity=%zu bytes=%zu\n",
                 size_t(cells), total, slot.clusterEntries,
                 slot.clusterEntries * sizeof(uint32_t));
  const uint64_t wanted = (uint64_t(total) * 5 / 4 + cells - 1) / cells;
  const bool sparse = clusterLightsPerCell > 64 && wanted <= clusterLightsPerCell / 4;
  sparseClusterBuilds = sparse ? sparseClusterBuilds + 1 : 0;
  if (wanted <= clusterLightsPerCell && sparseClusterBuilds < frameCount)
    return;
  uint32_t next = sparse ? 64u : clusterLightsPerCell;
  sparseClusterBuilds = 0;
  while (next < wanted && uint64_t(next) * 2 * cells <= (uint64_t(64) << 20))
    next *= 2;
  if (next != clusterLightsPerCell && std::getenv("OVR_PROFILE_LOAD"))
    std::fprintf(stderr, "OVRCLUSTERS lights-per-cell=%u total=%u cells=%llu\n", next, total,
                 static_cast<unsigned long long>(cells));
  clusterLightsPerCell = next;
}
} // namespace ovr
