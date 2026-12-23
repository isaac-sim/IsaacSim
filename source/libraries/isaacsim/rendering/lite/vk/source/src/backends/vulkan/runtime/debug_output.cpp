// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::validateDebugLines(std::span<const DebugLine> lines,
                                             bool depthOnly) -> bool {
  if (lines.empty())
    return false;
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  if (depthOnly || lines.size() > UINT32_MAX ||
      lines.size() > properties.limits.maxStorageBufferRange /
                         sizeof(detail::DebugLineRecord))
    throw std::invalid_argument(
        "Invalid debug line count or depth-only submission");
  for (const auto &line : lines) {
    for (float value : line.start)
      if (!std::isfinite(value))
        throw std::invalid_argument("Nonfinite debug line endpoint");
    for (float value : line.end)
      if (!std::isfinite(value))
        throw std::invalid_argument("Nonfinite debug line endpoint");
    for (float value : line.color)
      if (!std::isfinite(value))
        throw std::invalid_argument("Nonfinite debug line color");
    if (!std::isfinite(line.width) || line.width <= 0 || line.width > 256 ||
        !std::isfinite(line.depthBias) || line.depthBias < 0 ||
        line.depthBias > 1)
      throw std::invalid_argument("Invalid debug line width or depth bias");
  }
  return true;
}

auto VulkanBackend::Impl::destroyDebugLines(DebugLineResources &lines) -> void {
  destroy(lines.records);
  if (lines.pool)
    vkDestroyDescriptorPool(device, lines.pool, nullptr);
  lines = {};
}

auto VulkanBackend::Impl::prepareDebugLines(Slot &slot,
                                            std::span<const DebugLine> lines)
    -> void {
  if (!debugLinePass)
    debugLinePass = std::make_unique<detail::DebugLines>(device);
  auto &target = slot.debugLines;
  const VkDeviceSize bytes = lines.size() * sizeof(detail::DebugLineRecord);
  if (target.capacity < lines.size()) {
    Buffer next;
    buffer(next, bytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
    destroy(target.records);
    target.records = next;
    target.capacity = lines.size();
  }
  if (!target.pool) {
    const VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1}};
    VkDescriptorPoolCreateInfo pi{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pi.maxSets = 1;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device, &pi, nullptr, &target.pool));
    auto layout = debugLinePass->layout();
    VkDescriptorSetAllocateInfo ai{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    ai.descriptorPool = target.pool;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &layout;
    try {
      check(vkAllocateDescriptorSets(device, &ai, &target.set));
    } catch (...) {
      vkDestroyDescriptorPool(device, target.pool, nullptr);
      target.pool = {};
      throw;
    }
  }
  auto *records = static_cast<detail::DebugLineRecord *>(target.records.mapped);
  for (size_t i = 0; i < lines.size(); ++i) {
    const auto &line = lines[i];
    records[i] = {{line.start[0], line.start[1], line.start[2], line.width},
                  {line.end[0], line.end[1], line.end[2], line.depthBias},
                  line.color,
                  {uint32_t(line.depthTest), 0, 0, 0}};
  }
  VkDescriptorBufferInfo info{target.records.handle, 0, bytes};
  VkDescriptorImageInfo image{depthSampler, slot.depth.view,
                              VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
  VkWriteDescriptorSet writes[2]{};
  for (unsigned i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = target.set;
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
  }
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[0].pBufferInfo = &info;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[1].pImageInfo = &image;
  vkUpdateDescriptorSets(device, 2, writes, 0, nullptr);
}

auto VulkanBackend::Impl::recordDebugLines(
    Slot &slot, const FrameRequest &request, std::span<const Draw> draws,
    bool wireframeActive, bool meshEdgesActive, bool fullResolution) -> void {
  const auto &color = fullResolution ? slot.lineColor : slot.color;
  const VkExtent2D extent{fullResolution ? outputWidth : width,
                          fullResolution ? outputHeight : height};
  barrier(slot.cmd, color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  if (!fullResolution)
    barrier(slot.cmd, slot.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
            VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
            VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT,
            VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  if (wireframeActive) {
    if (slot.wireframeWorkActive) {
      auto expanded = request.viewProjection;
      // Same homogeneous side-plane expansion as the line vertex shader.
      for (unsigned c = 0; c < 4; ++c) {
        expanded[c * 4] /= 1 + (request.wireframe.width + 1) / outputWidth;
        expanded[c * 4 + 1] /= 1 + (request.wireframe.width + 1) / outputHeight;
      }
      wireframeWork->record(slot.cmd, unsigned(&slot - slots), expanded);
    }
    wireframePass->recordWireframe(
        slot.cmd, slot.wireframe.set, color.view, extent,
        {outputWidth, outputHeight}, request.viewProjection, draws,
        request.wireframe, splitVertices ? 3 : uint32_t(sizeof(Vertex) / 4),
        uint32_t(detail::instanceTransformStride / 4),
        slot.wireframeWorkActive ? wireframeWork.get() : nullptr,
        unsigned(&slot - slots));
    barrier(slot.cmd, color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  }
  if (meshEdgesActive) {
    const auto &overlay = request.meshEdges;
    const unsigned index = unsigned(&slot - slots);
    if (slot.edgeCompactActive && slot.edgeCompactPending)
      edgeCompact->record(slot.cmd, index, slot.compactEdgeRanges,
                          float(std::cos(double(overlay.creaseDegrees) *
                                         3.14159265358979323846 / 180)),
                          overlay.mode == geometry::EdgeMode::Unique);
    if (slot.meshEdgeWorkActive) {
      auto expanded = request.viewProjection;
      for (unsigned c = 0; c < 4; ++c) {
        expanded[c * 4] /= 1 + (overlay.style.width + 1) / outputWidth;
        expanded[c * 4 + 1] /= 1 + (overlay.style.width + 1) / outputHeight;
      }
      meshEdgeWork->record(slot.cmd, index, expanded);
    }
    wireframePass->recordWireframe(
        slot.cmd, slot.meshEdges.set, color.view, extent,
        {outputWidth, outputHeight}, request.viewProjection, slot.edgeDraws,
        overlay.style, splitVertices ? 3 : uint32_t(sizeof(Vertex) / 4),
        uint32_t(detail::instanceTransformStride / 4),
        slot.meshEdgeWorkActive ? meshEdgeWork.get() : nullptr, index,
        slot.edgeCompactActive
            ? 3.f
            : (overlay.mode == geometry::EdgeMode::Unique ? 1.f : 2.f),
        float(std::cos(double(overlay.creaseDegrees) * 3.14159265358979323846 /
                       180)));
    barrier(slot.cmd, color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  }
  if (!request.debugLines.empty())
    debugLinePass->record(slot.cmd, slot.debugLines.set, color.view, extent,
                          {outputWidth, outputHeight}, request.viewProjection,
                          uint32_t(request.debugLines.size()));
  barrier(slot.cmd, slot.depth.handle, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_TRANSFER_READ_BIT);
}

auto VulkanBackend::Impl::validateWireframe(const Wireframe &settings,
                                            size_t instances, bool depthOnly)
    -> bool {
  if (!settings.enabled)
    return false;
  DebugLine style;
  style.width = settings.width;
  style.depthBias = settings.depthBias;
  style.color = settings.color;
  validateDebugLines(std::span(&style, 1), depthOnly);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  const uint64_t limit = properties.limits.maxStorageBufferRange;
  if (vertexCount * (splitVertices ? 12 : sizeof(Vertex)) > limit ||
      uint64_t(indexCount) * 4 > limit || instances * sizeof(Instance) > limit)
    throw std::invalid_argument(
        "Wireframe geometry exceeds device storage-buffer range");
  return indexCount != 0;
}

auto VulkanBackend::Impl::prepareWireframe(Slot &slot, size_t instances,
                                           DebugLineResources *edges) -> void {
  if (!wireframePass)
    wireframePass = std::make_unique<detail::DebugLines>(device, true);
  auto &target = edges ? *edges : slot.wireframe;
  if (!target.pool) {
    const VkDescriptorPoolSize sizes[] = {
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1}};
    VkDescriptorPoolCreateInfo pi{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pi.maxSets = 1;
    pi.poolSizeCount = 2;
    pi.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device, &pi, nullptr, &target.pool));
    auto layout = wireframePass->layout();
    VkDescriptorSetAllocateInfo ai{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    ai.descriptorPool = target.pool;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &layout;
    try {
      check(vkAllocateDescriptorSets(device, &ai, &target.set));
    } catch (...) {
      vkDestroyDescriptorPool(device, target.pool, nullptr);
      target.pool = {};
      throw;
    }
  }
  const VkDescriptorBufferInfo buffers[] = {
      {vertices.handle, 0, vertexCount * (splitVertices ? 12 : sizeof(Vertex))},
      {edges ? (slot.edgeCompactActive ? slot.compactEdges.handle
                                       : target.records.handle)
             : indices.handle,
       0,
       edges ? VkDeviceSize(slot.edgeRecordCount) *
                   (slot.edgeCompactActive ? sizeof(geometry::Edge)
                                           : sizeof(geometry::EdgeRecord))
             : VkDeviceSize(indexCount) * 4},
      {slot.instances.handle, 0, instances * sizeof(Instance)}};
  const VkDescriptorImageInfo image{depthSampler, slot.depth.view,
                                    VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL};
  VkWriteDescriptorSet writes[4]{};
  for (uint32_t i = 0; i < 4; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = target.set;
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = i == 1
                                   ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                                   : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    if (i == 1)
      writes[i].pImageInfo = &image;
    else
      writes[i].pBufferInfo = &buffers[i == 0 ? 0 : i - 1];
  }
  vkUpdateDescriptorSets(device, 4, writes, 0, nullptr);
}

auto VulkanBackend::Impl::validateMeshEdges(const MeshEdges &overlay,
                                            size_t instanceCount,
                                            bool depthOnly) -> bool {
  if (!overlay.style.enabled)
    return false;
  validateWireframe(overlay.style, instanceCount, depthOnly);
  if ((overlay.mode != geometry::EdgeMode::Unique &&
       overlay.mode != geometry::EdgeMode::Feature) ||
      !std::isfinite(overlay.creaseDegrees) || overlay.creaseDegrees < 0 ||
      overlay.creaseDegrees > 180)
    throw std::invalid_argument("Invalid mesh edge mode or crease angle");
  bool active = false;
  for (const auto &draw : overlay.draws) {
    if (!draw.topology || draw.topology->vertexCountRequired() > vertexCount ||
        draw.firstInstance > instanceCount ||
        draw.instanceCount > instanceCount - draw.firstInstance)
      throw std::invalid_argument(
          "Mesh edges address missing vertices or instances");
    active |= draw.instanceCount && !draw.topology->records().empty();
  }
  return active;
}

auto VulkanBackend::Impl::prepareMeshEdges(Slot &slot, const MeshEdges &overlay,
                                           InstanceView instances,
                                           unsigned index) -> void {
  bool changed = slot.edgeSources.size() != overlay.draws.size();
  if (!changed)
    for (size_t i = 0; i < overlay.draws.size(); ++i)
      changed |= slot.edgeSources[i] != overlay.draws[i].topology;
  if (changed) {
    slot.edgeCompactValid = false;
    std::vector<std::shared_ptr<const geometry::EdgeTopology>> sources;
    std::vector<uint32_t> offsets;
    std::vector<const geometry::EdgeTopology *> unique;
    std::unordered_map<const geometry::EdgeTopology *, uint32_t> locations;
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    const uint64_t limit =
        std::min(uint64_t(properties.limits.maxStorageBufferRange) /
                     sizeof(geometry::EdgeRecord),
                 uint64_t(INT32_MAX) / 6);
    size_t count = 0;
    for (const auto &draw : overlay.draws) {
      const auto *source = draw.topology.get();
      auto found = locations.find(source);
      uint32_t offset;
      if (found == locations.end()) {
        if (source->records().size() > limit - count)
          throw std::invalid_argument("Mesh edge records exceed device range");
        offset = uint32_t(count);
        count += source->records().size();
        locations.emplace(source, offset);
        unique.push_back(source);
      } else
        offset = found->second;
      sources.push_back(draw.topology);
      offsets.push_back(offset);
    }
    // Assemble count metadata before publishing the new source identities.
    // A failed allocation must leave the next prepare able to retry the update.
    std::vector<std::array<uint32_t, 3>> ranges;
    std::vector<uint32_t> sourceCountIndices;
    std::unordered_map<uint32_t, uint32_t> countIndices;
    for (size_t i = 0; i < sources.size(); ++i) {
      const auto offset = offsets[i];
      const auto records = uint32_t(sources[i]->records().size());
      if (!records) {
        sourceCountIndices.push_back(0);
        continue;
      }
      const auto [at, inserted] =
          countIndices.emplace(offset, uint32_t(countIndices.size()));
      sourceCountIndices.push_back(at->second);
      if (inserted)
        ranges.push_back({offset, records, at->second});
    }
    auto &target = slot.meshEdges;
    if (target.capacity < count) {
      Buffer next;
      buffer(next, count * sizeof(geometry::EdgeRecord),
             VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true);
      destroy(target.records);
      target.records = next;
      target.capacity = count;
    }
    auto *destination =
        static_cast<geometry::EdgeRecord *>(target.records.mapped);
    for (const auto *source : unique) {
      const auto records = source->records();
      if (!records.empty())
        std::memcpy(destination + locations.at(source), records.data(),
                    records.size_bytes());
    }
    slot.edgeSources = std::move(sources);
    slot.edgeOffsets = std::move(offsets);
    slot.edgeRecordCount = count;
    slot.compactEdgeRanges = std::move(ranges);
    slot.edgeSourceCountIndices = std::move(sourceCountIndices);
  }
  slot.edgeDraws.clear();
  slot.edgeDrawCountIndices.clear();
  for (size_t i = 0; i < overlay.draws.size(); ++i) {
    const auto &source = overlay.draws[i];
    if (source.instanceCount && !source.topology->records().empty()) {
      slot.edgeDrawCountIndices.push_back(slot.edgeSourceCountIndices[i]);
      slot.edgeDraws.push_back(
          {slot.edgeOffsets[i], uint32_t(source.topology->records().size()),
           source.firstInstance, source.instanceCount, source.boundsMin,
           source.boundsMax, false, false});
    }
  }
  if (profileCull)
    std::fprintf(stderr, "OVREDGEUPLOAD records=%zu bytes=%zu reused=%u\n",
                 slot.edgeRecordCount,
                 changed ? slot.edgeRecordCount * sizeof(geometry::EdgeRecord)
                         : 0,
                 unsigned(!changed));
  if (changed)
    slot.edgeCompactValid = false;
  slot.edgeCompactActive = false;
  const char *setting = std::getenv("OVR_GPU_MESH_EDGES");
  if (cameraWork && (!setting || std::strcmp(setting, "0"))) {
    if (!meshEdgeWork)
      meshEdgeWork = std::make_unique<detail::CameraWork>(
          physical, device, textureLayout, false, false,
          edgeCompactionRequested ? detail::CameraWork::Mode::MeshEdges
                                  : detail::CameraWork::Mode::Wireframe);
    slot.meshEdgeWorkActive =
        meshEdgeWork->supportsWireframe(slot.edgeDraws, instances.size());
    slot.edgeCompactActive = slot.meshEdgeWorkActive && edgeCompactionRequested;
    if (slot.edgeCompactActive) {
      if (!edgeCompact)
        edgeCompact = std::make_unique<detail::EdgeCompact>(device);
      size_t scratchCount = 1;
      for (const auto &range : slot.compactEdgeRanges)
        scratchCount = std::max(scratchCount, size_t((range[1] + 255) / 256));
      if (slot.compactScratchCapacity < scratchCount) {
        Buffer scratch;
        buffer(scratch, scratchCount * sizeof(uint32_t),
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
        destroy(slot.compactEdgeScratch);
        slot.compactEdgeScratch = scratch;
        slot.compactScratchCapacity = scratchCount;
        slot.edgeCompactValid = false;
      }
      if (slot.compactEdgeCapacity < slot.edgeRecordCount ||
          slot.compactCountCapacity < slot.compactEdgeRanges.size()) {
        Buffer output, counts;
        try {
          buffer(output, slot.edgeRecordCount * sizeof(geometry::Edge),
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
          buffer(counts, slot.compactEdgeRanges.size() * sizeof(uint32_t),
                 VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
        } catch (...) {
          destroy(output);
          destroy(counts);
          throw;
        }
        destroy(slot.compactEdges);
        destroy(slot.compactEdgeCounts);
        slot.compactEdges = output;
        slot.compactEdgeCounts = counts;
        slot.compactEdgeCapacity = slot.edgeRecordCount;
        slot.compactCountCapacity = slot.compactEdgeRanges.size();
        slot.edgeCompactValid = false;
      }
      if (slot.compactEdgeMode != overlay.mode ||
          slot.compactEdgeDegrees != overlay.creaseDegrees)
        slot.edgeCompactValid = false;
      slot.compactEdgeMode = overlay.mode;
      slot.compactEdgeDegrees = overlay.creaseDegrees;
      slot.edgeCompactPending = !slot.edgeCompactValid;
      if (profileCull)
        std::fprintf(stderr, "OVREDGECOMPACT records=%zu rebuild=%u\n",
                     slot.edgeRecordCount, unsigned(slot.edgeCompactPending));
      if (slot.edgeCompactPending) {
        edgeCompact->prepare(
            index, {{{slot.meshEdges.records.handle, 0,
                      slot.edgeRecordCount * sizeof(geometry::EdgeRecord)},
                     {slot.compactEdges.handle, 0,
                      slot.edgeRecordCount * sizeof(geometry::Edge)},
                     {slot.compactEdgeCounts.handle, 0,
                      slot.compactEdgeRanges.size() * sizeof(uint32_t)},
                     {slot.compactEdgeScratch.handle, 0,
                      scratchCount * sizeof(uint32_t)}}});
      }
    }
    if (slot.meshEdgeWorkActive)
      meshEdgeWork->prepare(
          index, slot.edgeDraws, instances, slot.instances.handle,
          slot.edgeCompactActive ? slot.compactEdgeCounts.handle
                                 : VK_NULL_HANDLE,
          slot.edgeCompactActive
              ? slot.compactEdgeRanges.size() * sizeof(uint32_t)
              : 0,
          slot.edgeCompactActive
              ? std::span<const uint32_t>(slot.edgeDrawCountIndices)
              : std::span<const uint32_t>{});
  }
  prepareWireframe(slot, instances.size(), &slot.meshEdges);
}

} // namespace ovr
