// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"
#include "scene/instance_factor_uploads.h"
#include "host_byte_pool.h"
#include <bit>
#include <limits>

namespace ovr {
bool VulkanBackend::Impl::packedInstancesEligible(InstanceView instances) {
  const auto* source = instances.transformSource();
  if (!instances.tracked() || !source || !source->factors() ||
      (source->factors()->localStorage() != InstanceFactors::LocalStorage::AuthoredRows &&
       source->factors()->localStorage() != InstanceFactors::LocalStorage::RawAuthoredRows))
    return false;
  if (!packedInstanceUploads) {
    if (!detail::PackedInstanceUploads::supported(physical)) return false;
    packedInstanceUploads = std::make_unique<detail::PackedInstanceUploads>(
        physical, device,
        [this](VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped) {
          // Completion receipts may outlive the uploader and frame slot. Their
          // allocation owns the native device without retaining the renderer.
          auto owned = std::shared_ptr<Buffer>(new Buffer, [lifetime=deviceLifetime](Buffer* b) {
            if(b->mapped) vkUnmapMemory(lifetime->device,b->memory);
            if(b->handle) vkDestroyBuffer(lifetime->device,b->handle,nullptr);
            if(b->memory) vkFreeMemory(lifetime->device,b->memory,nullptr);
            delete b;
          });
          buffer(*owned, bytes, usage, mapped);
          return detail::PackedInstanceUploads::Allocation{
              owned, {owned->handle, 0, bytes}, owned->mapped};
        }, pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE,
        [pool=hostBytePool](const ImmutableBytes& bytes)
            -> std::optional<detail::PackedInstanceUploads::TransferSource> {
          if(!pool) return std::nullopt;
          const auto source=pool->resolve(bytes);
          if(!source) return std::nullopt;
          return detail::PackedInstanceUploads::TransferSource{
              source->lease,source->buffer,source->offset,source->size};
        });
    if (pipelineCache) pipelineCache->markDirty();
  }
  return packedInstanceUploads->canPrepare(*source, source->parentRanges());
}

void VulkanBackend::Impl::bindSceneVertices(VkCommandBuffer cmd, VkBuffer instances,
                                           size_t count) {
  const VkBuffer buffers[]{vertices.handle, instances, vertices.handle,
                            vertices.handle, instances};
  const VkDeviceSize offsets[]{0, 0, vertexCount * 12, vertexCount * 24,
                               detail::instanceMaterialOffset(count)};
  vkCmdBindVertexBuffers(cmd, 0, uint32_t(std::size(buffers)), buffers, offsets);
}
void VulkanBackend::Impl::reserveInstances(Slot &slot, size_t count) {
  bindDiffuseGeometry(slot);
  if (count <= slot.instanceCapacity) {
    bindDiffuseInstanceTransforms(slot, count);
    return;
  }
  const auto capacity = std::max(count, slot.instanceCapacity * 2);
  if (capacity > std::numeric_limits<VkDeviceSize>::max() / sizeof(Instance))
    throw std::length_error("Instance buffer size overflow");
  if (slot.instanceGeneration == std::numeric_limits<uint64_t>::max())
    throw std::overflow_error("Instance buffer generation exhausted");
  const VkDeviceSize bytes = capacity * sizeof(Instance);
  Buffer resident, staging;
  try {
    // GPU consumers must never fall back to a host-only heap. In particular,
    // scarce host-visible device memory must not determine a frame slot's cost.
    // Transfer source: the area-shadow denoiser copies the transforms it keeps for the next frame
    // (area_shadow_temporal.cpp).
    buffer(resident, bytes,
           VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
           false);
    constexpr auto coherent = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                              VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    if ((resident.memoryFlags & coherent) == coherent)
      check(vkMapMemory(device, resident.memory, 0, VK_WHOLE_SIZE, 0,
                        &resident.mapped));
    else
      buffer(staging, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, false,
             false, VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
  } catch (...) {
    destroy(staging);
    destroy(resident);
    throw;
  }
  destroy(slot.instances);
  destroy(slot.instanceStaging);
  slot.instances = resident;
  slot.instanceStaging = staging;
  slot.instanceCapacity = capacity;
  ++slot.instanceGeneration;
  slot.instanceUpdates.reset();
  slot.instanceUpload.reset();
  slot.instanceCopies.clear();
  bindDiffuseInstanceTransforms(slot, count);
}

void VulkanBackend::Impl::bindDiffuseInstanceTransforms(Slot &slot, size_t count) {
  slot.diffuseInstanceTransformsReady = false;
  if (!diffuseInstancePullingSupported)
    return;
  // reserveInstances is called only after this slot's fence retires. Keep the
  // exact used matrix prefix, not the allocation capacity/material tail. A
  // larger scene keeps the ordinary vertex pipeline instead of narrowing its
  // instance indices or creating an out-of-range storage descriptor.
  const VkDeviceSize bytes = VkDeviceSize(count) * detail::instanceTransformStride;
  slot.diffuseInstanceTransformsReady = count && bytes <= diffuseInstanceTransformRange;
  const VkDescriptorBufferInfo current = count
      ? VkDescriptorBufferInfo{slot.instances.handle, 0,
                               std::min(bytes, diffuseInstanceTransformRange)}
      : VkDescriptorBufferInfo{lightingData.handle, 0, detail::instanceTransformStride};
  if (slot.diffuseInstanceTransforms.buffer == current.buffer &&
      slot.diffuseInstanceTransforms.range == current.range)
    return;
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = slot.lightingSet;
  write.dstBinding = OVR_DIFFUSE_INSTANCE_TRANSFORMS_BINDING;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &current;
  vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
  slot.diffuseInstanceTransforms = current;
}

void VulkanBackend::Impl::bindDiffuseGeometry(Slot &slot) {
  slot.diffuseGeometryReady = false;
  if (!diffuseGeometryPullingSupported)
    return;
  // Like the instance descriptor, this set is updated only after its slot's
  // fence retires. Geometry replacement invalidates the cached descriptor.
  // Word addressing in the companion is 32-bit; do not narrow a larger scene.
  const VkDeviceSize bytes = VkDeviceSize(vertexCount) * sizeof(Vertex);
  slot.diffuseGeometryReady = vertexCount && vertices.handle &&
      vertexCount <= UINT32_MAX / (sizeof(Vertex) / sizeof(float)) &&
      bytes <= diffuseInstanceTransformRange;
  const VkDescriptorBufferInfo current = slot.diffuseGeometryReady
      ? VkDescriptorBufferInfo{vertices.handle, 0, bytes}
      : VkDescriptorBufferInfo{lightingData.handle, 0, sizeof(Vertex)};
  if (slot.diffuseGeometry.buffer == current.buffer &&
      slot.diffuseGeometry.range == current.range)
    return;
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = slot.lightingSet;
  write.dstBinding = OVR_DIFFUSE_GEOMETRY_BINDING;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &current;
  vkUpdateDescriptorSets(device, 1, &write, 0, nullptr);
  slot.diffuseGeometry = current;
}

void VulkanBackend::Impl::prepareFactorInstances(
    unsigned index, InstanceView instances,
    std::span<const InstanceTransformSource::ParentRange> admitted,
    std::span<const Draw> cpuDraws) {
  auto &slot = slots[index];
  slot.factorPrepared = false;
  slot.packedPrepared = false;
  slot.gpuTransformRanges.clear();
  slot.factorRanges.clear();
  slot.cpuTransformRanges.clear();
  const auto *source = instances.transformSource();
  if (admitted.empty() || instances.empty() || !instances.tracked() || !source || !source->factors()) {
    if (instanceFactorUploads)
      instanceFactorUploads->invalidateWorlds(index);
    if (packedInstanceUploads)
      packedInstanceUploads->invalidateWorlds(index);
    return;
  }
  const bool packed = source->factors()->localStorage() == InstanceFactors::LocalStorage::AuthoredRows ||
                      source->factors()->localStorage() == InstanceFactors::LocalStorage::RawAuthoredRows;
  if (!factorStorageRange) {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    factorStorageRange = properties.limits.maxStorageBufferRange;
  }
  // Composition is optional on devices whose descriptor limits cannot cover
  // this source. Returning ownership to CPU staging also refreshes unchanged
  // logical rows, so a previous admitted frame cannot leave stale worlds.
  if (instances.size() > factorStorageRange / detail::instanceTransformStride ||
      source->factors()->parentCount() > factorStorageRange /
          (packed ? sizeof(detail::PackedPoseTransforms::Matrix) : sizeof(detail::InstanceTransforms::Matrix)) ||
      (!packed && source->factors()->localCount() > factorStorageRange / sizeof(detail::InstanceTransforms::Matrix)) ||
      (source->factors()->localStorage()==InstanceFactors::LocalStorage::Poses &&
       (factorArithmetic!=detail::FactorArithmetic::StrictRte || std::endian::native!=std::endian::little ||
        source->factors()->prototypes().size()>factorStorageRange/sizeof(detail::InstanceTransforms::Matrix)))) {
    if (instanceFactorUploads)
      instanceFactorUploads->invalidateWorlds(index);
    if (packedInstanceUploads)
      packedInstanceUploads->invalidateWorlds(index);
    return;
  }

  // Transparent clipping and depth sorting use exact CPU worlds. Leave those
  // rows under the same matrix authority instead of culling one approximation
  // and drawing another. Other ranges retain GPU composition independently.
  for (const auto& draw : cpuDraws)
    if (draw.instanceCount) slot.cpuTransformRanges.push_back({draw.firstInstance,draw.instanceCount});
  std::sort(slot.cpuTransformRanges.begin(),slot.cpuTransformRanges.end(),
            [](auto a,auto b) {return a.first<b.first;});
  size_t merged=0;
  for (auto range : slot.cpuTransformRanges)
    if (merged && range.first<=slot.cpuTransformRanges[merged-1].first+slot.cpuTransformRanges[merged-1].count) {
      auto& prior=slot.cpuTransformRanges[merged-1];
      prior.count=std::max(prior.first+prior.count,range.first+range.count)-prior.first;
    } else slot.cpuTransformRanges[merged++]=range;
  slot.cpuTransformRanges.resize(merged);
  size_t firstCpu=0;
  for (auto range : admitted) {
    size_t cursor=range.first,end=cursor+range.count;
    while (firstCpu<slot.cpuTransformRanges.size() &&
           slot.cpuTransformRanges[firstCpu].first+slot.cpuTransformRanges[firstCpu].count<=cursor) ++firstCpu;
    for (size_t i=firstCpu;i<slot.cpuTransformRanges.size() && slot.cpuTransformRanges[i].first<end;++i) {
      const auto cpu=slot.cpuTransformRanges[i];
      if (cursor<cpu.first)
        slot.factorRanges.push_back({uint32_t(cursor),uint32_t(cpu.first-cursor),range.parent});
      cursor=std::min(end,std::max(cursor,cpu.first+cpu.count));
    }
    if (cursor<end) slot.factorRanges.push_back({uint32_t(cursor),uint32_t(end-cursor),range.parent});
  }
  admitted=slot.factorRanges;
  if (admitted.empty()) {
    if (instanceFactorUploads) instanceFactorUploads->invalidateWorlds(index);
    if (packedInstanceUploads) packedInstanceUploads->invalidateWorlds(index);
    return;
  }

  try {
    // Ownership is per contiguous slot range, not per placement. Finish all
    // mask allocations before preparing the uploader's pending transaction.
    slot.gpuTransformRanges.reserve(admitted.size());
    for (auto range : admitted) {
      if (!slot.gpuTransformRanges.empty() &&
          slot.gpuTransformRanges.back().first +
                  slot.gpuTransformRanges.back().count == range.first)
        slot.gpuTransformRanges.back().count += range.count;
      else
        slot.gpuTransformRanges.push_back({range.first, range.count});
    }
    if (packed) {
      if (!packedInstanceUploads || !packedInstanceUploads->canPrepare(*source, admitted))
        throw std::logic_error("Packed instance admission changed during frame preparation");
      packedInstanceUploads->prepare(index, *source, admitted,
          {slot.instances.handle, 0, VkDeviceSize(instances.size()) * detail::instanceTransformStride},
          slot.instanceGeneration);
      slot.packedPrepared = true;
      if (instanceFactorUploads) instanceFactorUploads->invalidateWorlds(index);
      return;
    }
    if (packedInstanceUploads) packedInstanceUploads->invalidateWorlds(index);
    if (!instanceFactorUploads) {
      instanceFactorUploads = std::make_unique<detail::InstanceFactorUploads>(
          physical, device,
          [this](VkDeviceSize bytes, VkBufferUsageFlags usage, bool mapped) {
            auto owned = std::shared_ptr<Buffer>(new Buffer, [this](Buffer *b) {
              destroy(*b);
              delete b;
            });
            buffer(*owned, bytes, usage, mapped);
            return detail::InstanceFactorUploads::Allocation{
                owned, {owned->handle, 0, bytes}, owned->mapped};
          }, factorArithmetic, pipelineCache ? pipelineCache->handle() : VK_NULL_HANDLE);
      if (pipelineCache) pipelineCache->markDirty();
    }
    // Restrict the descriptor to matrices: material records share this buffer
    // but must never become destinations for factor composition.
    instanceFactorUploads->prepare(
        index, *source, admitted,
        {slot.instances.handle, 0,
         VkDeviceSize(instances.size()) * detail::instanceTransformStride},
        slot.instanceGeneration);
    slot.factorPrepared = true;
  } catch (...) {
    slot.gpuTransformRanges.clear();
    throw;
  }
}

void VulkanBackend::Impl::stageInstances(
    Slot &slot, InstanceView instances) {
  // The slot's fence has retired. Coherent host writes become available on
  // submission; discrete memory additionally needs the recorded transfer below.
  void *destination = slot.instanceStaging.handle ? slot.instanceStaging.mapped
                                                 : slot.instances.mapped;
  slot.instanceUpdates.copyTo(
      std::span(static_cast<std::byte *>(destination), slot.instanceCapacity * sizeof(Instance)),
      instances, slot.gpuTransformRanges);
  slot.instanceCopies.clear();
  if (!slot.instanceStaging.handle)
    return;
  slot.instanceUpload.prepare(slot.instanceUpdates.byteRanges(), (instances.size() * sizeof(Instance)),
                              slot.instanceUpdates.uploadCoverage());
  // Any failure here leaves the plan pending, so a retry publishes the complete
  // current CPU-owned coverage rather than losing an earlier unsubmitted edit
  // or overwriting matrix rows owned by a GPU producer.
  for (const auto &range : slot.instanceUpload.ranges()) {
    const VkDeviceSize offset = range.first;
    slot.instanceCopies.push_back({offset, offset, range.count});
  }
}

void VulkanBackend::Impl::recordInstanceUploads(Slot &slot) {
  if (!slot.instanceCopies.empty()) {
    vkCmdCopyBuffer(slot.cmd, slot.instanceStaging.handle, slot.instances.handle,
                    static_cast<uint32_t>(slot.instanceCopies.size()),
                    slot.instanceCopies.data());
    VkBufferMemoryBarrier barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    barrier.dstAccessMask = VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_SHADER_READ_BIT;
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.buffer = slot.instances.handle;
    barrier.size = VK_WHOLE_SIZE;
    vkCmdPipelineBarrier(slot.cmd, VK_PIPELINE_STAGE_TRANSFER_BIT,
                         VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, 0, 0, nullptr,
                         1, &barrier, 0, nullptr);
  }
  // Retained CPU bytes can require no copies while parent factors still change.
  if (slot.factorPrepared)
    instanceFactorUploads->record(slot.cmd, unsigned(&slot - slots));
  if (slot.packedPrepared)
    packedInstanceUploads->record(slot.cmd, unsigned(&slot - slots));
}
} // namespace ovr
