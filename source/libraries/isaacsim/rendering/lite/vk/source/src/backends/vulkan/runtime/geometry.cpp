// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "geometry/regional_scene.h"
#include "renderer_state.h"

namespace ovr {
namespace {
// Change only this private alias in a diagnostic build to compare rebased
// uint32 with uint16 using identical ranges, commands and batch boundaries.
// Canonical uint32 indices and all scene-facing APIs remain unchanged.
using RasterIndexElement = uint16_t;
constexpr VkIndexType rasterIndexElementType =
    std::is_same_v<RasterIndexElement, uint16_t> ? VK_INDEX_TYPE_UINT16 : VK_INDEX_TYPE_UINT32;
}

void VulkanBackend::upload(std::span<const Vertex> v,
                           std::span<const uint32_t> idx) {
  const GeometryChunk chunk{v, idx};
  uploadChunks(std::span(&chunk, 1));
}
void VulkanBackend::uploadChunks(std::span<const GeometryChunk> chunks) {
  auto &p = *impl;
  // Ray structures built from the previous contents must not outlive them.
  if (p.rayScene) p.rayScene->invalidateGeometry();
  const bool profile = std::getenv("OVR_PROFILE_LOAD") != nullptr;
  auto now = [profile] {
    return profile ? std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count()
                   : 0.0;
  };
  const double begin = now();
  if (p.failed)
    throw std::runtime_error("Renderer submission failed");
  size_t vertexCount = 0, indexCount = 0;
  for (const auto &chunk : chunks) {
    if (chunk.vertices.size() > UINT32_MAX - vertexCount ||
        chunk.indices.size() > UINT32_MAX - indexCount)
      throw std::invalid_argument("Geometry exceeds 32-bit limits");
    vertexCount += chunk.vertices.size();
    indexCount += chunk.indices.size();
  }
  if (!vertexCount && !indexCount) {
    check(p.waitDeviceIdle());
    p.resetCoverage();
    if (p.rayScene)
      p.rayScene->reset();
    if (p.softwareScene)
      p.softwareScene->reset();
    if (p.areaVisibility)
      p.areaVisibility->invalidate();
    if (p.diffuseIrradiance)
      p.diffuseIrradiance->invalidate(true);
    p.destroy(p.vertices);
    p.destroy(p.indices);
    if (p.rayScene) p.rayScene->uploaded(detail::IndexDigest{}.value());
    p.destroy(p.rasterIndices);
    p.rasterIndexTable.reset();
    p.indexCount = p.indexCapacity = 0;
    p.clearViewMotion();
    if (p.surfaceHistory)
      p.surfaceHistory->invalidate();
    p.vertexCount = 0;
    for (auto &slot : p.slots) {
      slot.diffuseGeometry = {};
      slot.diffuseGeometryReady = false;
    }
    p.shadowScene.upload(chunks);
    try {
      if (p.cameraWork)
        p.cameraWork->upload(chunks, p.indexCapacity, p.rasterIndexTable);
      if (p.regionalScene)
        p.regionalScene->reset(chunks);
    } catch (...) {
      p.failed = true;
      throw;
    }
    return;
  }
  if (!vertexCount || !indexCount || indexCount % 3)
    throw std::invalid_argument("Expected indexed triangles");
  // The ray scene refits only over the same indices (OVR_RAY_REFIT): digest them here, before the
  // device wait, so the pass overlaps in-flight GPU work.
  const bool digestIndices = p.rayScene && p.rayScene->refits();
  detail::IndexDigest indexDigest;
  for (const auto &chunk : chunks) {
    for (auto i : chunk.indices)
      if (i >= vertexCount)
        throw std::invalid_argument("Index outside vertex array");
    if (digestIndices) indexDigest.add(chunk.indices);
  }
  check(p.waitDeviceIdle());
  p.resetCoverage();
  const double ready = now();
  if (p.rayScene)
    p.rayScene->reset();
  if (p.softwareScene)
    p.softwareScene->reset();
  if (p.areaVisibility)
    p.areaVisibility->invalidate();
  if (p.diffuseIrradiance)
    p.diffuseIrradiance->invalidate(true);
  double stagingMs = 0, copyMs = 0, allocationMs = 0, submitMs = 0;
  const size_t vertexBytes = vertexCount * sizeof(Vertex);
  const size_t indexBytes = indexCount * sizeof(uint32_t);
  const uint32_t indexCapacity = p.cameraWork
      ? p.cameraWork->indexCapacity(uint32_t(indexCount)) : uint32_t(indexCount);
  const size_t totalBytes = vertexBytes + indexBytes;
  // Bound pinned host memory: allocating/freeing a scene-sized staging buffer
  // costs more than the transfer itself on discrete GPUs. Reuse this window
  // only after the previous copy has completed.
  size_t chunkBytes = 4u * 1024u * 1024u;
  if (const char *setting = std::getenv("OVR_UPLOAD_CHUNK_MIB")) {
    char *end = nullptr;
    const unsigned long value = std::strtoul(setting, &end, 10);
    if (end != setting && *end == '\0' && value <= 1024)
      chunkBytes = value ? size_t(value) * 1024u * 1024u : totalBytes;
  }
  chunkBytes = std::min(chunkBytes, totalBytes);
  Buffer staging{}, vertices{}, indices{}, rasterIndices{};
  std::shared_ptr<const detail::RasterIndexTable> rasterIndexTable;
  uint64_t eligibleRasterIndices = 0;
  size_t eligibleRasterRanges = 0;
  VkDeviceSize rasterBytes = 0;
  unsigned rasterFailures = 0;
  const char *rasterReason = p.cameraWork ? "no-eligible-ranges" : "no-camera-work";
  double rasterPrepareMs = 0, rasterUploadMs = 0;
  VkCommandBuffer cmd{};
  try {
    p.buffer(staging, chunkBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true);
    stagingMs = now() - ready;
    const double allocateBegin = now();
    const VkBufferUsageFlags rayUsage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
        (p.rayScene
             ? VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
                   VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
                   VK_BUFFER_USAGE_STORAGE_BUFFER_BIT
             : 0);
    p.buffer(vertices, vertexBytes,
             VK_BUFFER_USAGE_VERTEX_BUFFER_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT | rayUsage,
             false);
    p.buffer(indices, size_t(indexCapacity) * sizeof(uint32_t),
             VK_BUFFER_USAGE_INDEX_BUFFER_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT | rayUsage,
             false);
    allocationMs = now() - allocateBegin;
    VkCommandBufferAllocateInfo ai{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    ai.commandPool = p.pool;
    ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    ai.commandBufferCount = 1;
    check(vkAllocateCommandBuffers(p.device, &ai, &cmd));
    auto submitCopies = [&](VkBuffer destination,
                            std::span<const VkBufferCopy> copies) {
      const double submitBegin = now();
      check(vkResetCommandBuffer(cmd, 0));
      VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
      bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
      check(vkBeginCommandBuffer(cmd, &bi));
      vkCmdCopyBuffer(cmd, staging.handle, destination, uint32_t(copies.size()),
                      copies.data());
      VkMemoryBarrier2 mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
      mb.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
      mb.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
      mb.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT |
                        VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
      mb.dstAccessMask = VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT |
                         VK_ACCESS_2_INDEX_READ_BIT |
                         VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
#ifdef OVR_VULKAN_MESH
      if (p.meshMaxGroups)
        mb.dstStageMask |= VK_PIPELINE_STAGE_2_MESH_SHADER_BIT_EXT;
#endif
      if (p.surfaceBuffer || p.softwareScene) {
        mb.dstStageMask |= VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                           VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        mb.dstAccessMask |= VK_ACCESS_2_SHADER_READ_BIT;
      }
      if (p.rayScene) {
        mb.dstStageMask |=
            VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR |
            VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
        mb.dstAccessMask |= VK_ACCESS_2_SHADER_READ_BIT;
      }
      VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
      dep.memoryBarrierCount = 1;
      dep.pMemoryBarriers = &mb;
      vkCmdPipelineBarrier2(cmd, &dep);
      check(vkEndCommandBuffer(cmd));
      VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
      si.commandBufferCount = 1;
      si.pCommandBuffers = &cmd;
      check(p.submitQueue(si, VK_NULL_HANDLE));
      check(p.waitQueueIdle());
      submitMs += now() - submitBegin;
    };
    auto transfer = [&](bool vertexData, size_t bytes, VkBuffer destination) {
      size_t sourceChunk = 0, sourceOffset = 0;
      for (size_t offset = 0; offset < bytes; offset += chunkBytes) {
        const size_t count = std::min(chunkBytes, bytes - offset);
        const double copyBegin = now();
        size_t filled = 0;
        while (filled < count) {
          const auto &chunk = chunks[sourceChunk];
          const auto source = vertexData ? std::as_bytes(chunk.vertices)
                                         : std::as_bytes(chunk.indices);
          if (sourceOffset == source.size()) {
            ++sourceChunk;
            sourceOffset = 0;
            continue;
          }
          const size_t copied =
              std::min(count - filled, source.size() - sourceOffset);
          std::memcpy(static_cast<char *>(staging.mapped) + filled,
                      source.data() + sourceOffset, copied);
          filled += copied;
          sourceOffset += copied;
        }
        copyMs += now() - copyBegin;
        const VkBufferCopy copy{0, offset, count};
        submitCopies(destination, std::span(&copy, 1));
      }
    };
    if (p.splitVertices) {
      // Pack all attributes in one source traversal. Each bounded staging
      // window contains three streams, copied to their final global offsets.
      const size_t window = chunkBytes / sizeof(Vertex);
      size_t sourceChunk = 0, sourceOffset = 0;
      for (size_t offset = 0; offset < vertexCount; offset += window) {
        const size_t count = std::min(window, vertexCount - offset);
        const double copyBegin = now();
        auto *positions = static_cast<char *>(staging.mapped);
        auto *normals = positions + count * 12;
        auto *appearance = positions + count * 24;
        size_t filled = 0;
        while (filled < count) {
          const auto source = chunks[sourceChunk].vertices;
          if (sourceOffset == source.size()) {
            ++sourceChunk;
            sourceOffset = 0;
            continue;
          }
          const size_t copied =
              std::min(count - filled, source.size() - sourceOffset);
          for (size_t i = 0; i < copied; ++i) {
            const auto &vertex = source[sourceOffset + i];
            const size_t at = filled + i;
            std::memcpy(positions + at * 12, vertex.position, 12);
            std::memcpy(normals + at * 12, vertex.normal, 12);
            std::memcpy(appearance + at * 20, vertex.color, 12);
            std::memcpy(appearance + at * 20 + 12, vertex.uv, 8);
          }
          filled += copied;
          sourceOffset += copied;
        }
        copyMs += now() - copyBegin;
        const VkBufferCopy copies[]{
            {0, offset * 12, count * 12},
            {count * 12, (vertexCount + offset) * 12, count * 12},
            {count * 24, vertexCount * 24 + offset * 20, count * 20}};
        submitCopies(vertices.handle, copies);
      }
    } else
      transfer(true, vertexBytes, vertices.handle);
    transfer(false, indexBytes, indices.handle);
    if (p.cameraWork) {
      const double rasterBegin = now();
      // Optional representation failures must not prevent the already prepared
      // canonical geometry from rendering. Restrict recovery to preparation /
      // allocation; queue submission and device failures keep their usual path.
      try {
        rasterIndexTable = detail::makeRasterIndexTable(chunks);
        eligibleRasterIndices = rasterIndexTable->eligibleIndices;
        eligibleRasterRanges = rasterIndexTable->ranges.size();
        if (eligibleRasterIndices) {
          // Vulkan copies require four-byte-aligned offsets and sizes. A final
          // odd uint16 element is followed by initialized, unused padding.
          rasterBytes = (VkDeviceSize(indexCount) * sizeof(RasterIndexElement) + 3u) & ~VkDeviceSize(3u);
          p.buffer(rasterIndices, rasterBytes,
                   VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false);
          rasterReason = "ready";
        }
      } catch (const VulkanError &error) {
        if (error.result != VK_ERROR_OUT_OF_HOST_MEMORY &&
            error.result != VK_ERROR_OUT_OF_DEVICE_MEMORY &&
            error.result != VK_ERROR_FORMAT_NOT_SUPPORTED)
          throw;
        ++rasterFailures;
        rasterReason = "allocation-fallback";
        p.destroy(rasterIndices);
        rasterIndexTable.reset();
        rasterBytes = 0;
      } catch (const std::bad_alloc &) {
        ++rasterFailures;
        rasterReason = "allocation-fallback";
        p.destroy(rasterIndices);
        rasterIndexTable.reset();
        rasterBytes = 0;
      }
      rasterPrepareMs = now() - rasterBegin;
      if (rasterIndices.handle) {
        const double uploadBegin = now();
        const size_t window = chunkBytes / sizeof(RasterIndexElement);
        size_t sourceChunk = 0, sourceOffset = 0;
        uint32_t sourceFirstIndex = 0;
        for (size_t offset = 0; offset < indexCount; offset += window) {
          const size_t count = std::min(window, indexCount - offset);
          const size_t bytes = (count * sizeof(RasterIndexElement) + 3u) & ~size_t(3u);
          const double copyBegin = now();
          // Ineligible holes are never referenced by this stream. Initialize
          // them anyway, including padding shared with an adjacent chunk.
          std::memset(staging.mapped, 0, bytes);
          size_t filled = 0;
          while (filled < count) {
            const auto source = chunks[sourceChunk].indices;
            if (sourceOffset == source.size()) {
              sourceFirstIndex += uint32_t(source.size());
              ++sourceChunk;
              sourceOffset = 0;
              continue;
            }
            const size_t copied = std::min(count - filled, source.size() - sourceOffset);
            const auto base = rasterIndexTable->baseVertex(sourceFirstIndex, uint32_t(source.size()));
            if (base)
              detail::packRasterIndices(
                  std::span(static_cast<RasterIndexElement *>(staging.mapped) + filled, copied),
                  source.subspan(sourceOffset, copied), *base);
            filled += copied;
            sourceOffset += copied;
          }
          copyMs += now() - copyBegin;
          const VkBufferCopy copy{0, VkDeviceSize(offset) * sizeof(RasterIndexElement), bytes};
          submitCopies(rasterIndices.handle, std::span(&copy, 1));
        }
        rasterUploadMs = now() - uploadBegin;
      }
    }
  } catch (...) {
    if (cmd) {
      p.waitDeviceIdle();
      vkFreeCommandBuffers(p.device, p.pool, 1, &cmd);
    }
    p.destroy(staging);
    p.destroy(vertices);
    p.destroy(indices);
    p.destroy(rasterIndices);
    throw;
  }
  const double cleanupBegin = now();
  vkFreeCommandBuffers(p.device, p.pool, 1, &cmd);
  p.destroy(staging);
  p.destroy(p.vertices);
  p.destroy(p.indices);
  p.destroy(p.rasterIndices);
  p.vertices = vertices;
  p.indices = indices;
  // Only now do the buffers hold these indices: a failed upload keeps the previous ones and digest.
  if (p.rayScene) p.rayScene->uploaded(indexDigest.value());
  p.rasterIndices = rasterIndices;
  p.rasterIndexType = rasterIndexElementType;
  p.rasterIndexTable = std::move(rasterIndexTable);
  p.indexCount = uint32_t(indexCount);
  p.indexCapacity = indexCapacity;
  p.clearViewMotion();
  if (p.surfaceHistory)
    p.surfaceHistory->invalidate();
  p.vertexCount = vertexCount;
  for (auto &slot : p.slots) {
    slot.diffuseGeometry = {};
    slot.diffuseGeometryReady = false;
  }
  p.shadowScene.upload(chunks);
  try {
    if (p.cameraWork)
      p.cameraWork->upload(chunks, p.indexCapacity, p.rasterIndexTable);
    if (p.regionalScene)
      p.regionalScene->reset(chunks);
    if (p.coverageRequested)
      p.coverageSources=p.regionalScene?p.regionalScene->sources():
          std::make_shared<const detail::GeometrySources>(chunks,128u<<20);
  } catch (...) {
    p.failed = true;
    throw;
  }
  if (profile) {
    std::fprintf(stderr,
        "OVRRASTERINDICES ranges=%zu eligible-indices=%llu bytes=%llu failures=%u type=%zu reason=%s prepare-ms=%.3f upload-ms=%.3f\n",
        eligibleRasterRanges, static_cast<unsigned long long>(eligibleRasterIndices),
        static_cast<unsigned long long>(rasterBytes), rasterFailures,
        sizeof(RasterIndexElement) * 8, rasterReason, rasterPrepareMs, rasterUploadMs);
    std::fprintf(
        stderr,
        "OVRUPLOAD bytes=%zu chunk=%zu validate-idle=%.3f staging=%.3f "
        "host-copy=%.3f device-alloc=%.3f submit-wait=%.3f cleanup=%.3f\n",
        totalBytes, chunkBytes, ready - begin, stagingMs, copyMs, allocationMs,
        submitMs, now() - cleanupBegin);
  }
}

} // namespace ovr
