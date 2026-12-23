// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "material_storage.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <ovr/detail/material_record_layout.h>
#include <ovr/detail/material_records.h>
#include <stdexcept>
#include <string>
#include <vector>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Material storage Vulkan error " +
                             std::to_string(result));
}
uint32_t word(std::span<const std::byte> bytes, size_t i) {
  uint32_t result;
  std::memcpy(&result, bytes.data() + i * 4, 4);
  return result;
}
VkDeviceSize aligned(VkDeviceSize value, VkDeviceSize alignment) {
  if (value > std::numeric_limits<VkDeviceSize>::max() - (alignment - 1))
    throw std::length_error("Material arena size overflow");
  return (value + alignment - 1) / alignment * alignment;
}
} // namespace
MaterialStorage::MaterialStorage(VkPhysicalDevice physical, VkDevice device,
                                 const Data &data, CommonMaterialDependencies* dependencies)
    : device_(device) {
  VkPhysicalDeviceMaintenance4Properties sizes{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_MAINTENANCE_4_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &sizes;
  vkGetPhysicalDeviceProperties2(physical, &properties);
  const auto &props = properties.properties;
  if (data.instanceArguments.size() != data.instanceClasses.size())
    throw std::invalid_argument("Material instance mapping sizes differ");
  if (!data.uvTransforms.empty() &&
      data.uvTransforms.size() != data.instanceArguments.size())
    throw std::invalid_argument("Material UV mapping sizes differ");
  struct alignas(8) InstanceRecord {
    std::array<uint32_t, 2> mapping;
    std::array<float, 4> uvTransform;
  };
  static_assert(sizeof(InstanceRecord) ==
                OVR_MATERIAL_INSTANCE_WORDS * sizeof(uint32_t));
  if (data.instanceArguments.size() >
      props.limits.maxStorageBufferRange / sizeof(InstanceRecord))
    throw std::length_error(
        "Material instance mapping exceeds storage buffer range");
  std::vector<InstanceRecord> instanceRecords;
  instanceRecords.reserve(data.instanceArguments.size());
  for (size_t i = 0; i < data.instanceArguments.size(); ++i) {
    if (data.commonRecords &&
        data.instanceClasses[i] > OVR_MATERIAL_INSTANCE_RASTER)
      throw std::invalid_argument("Invalid common material instance kind");
    const auto uv = data.uvTransforms.empty() ? std::array<float, 4>{1, 1, 0, 0}
                                              : data.uvTransforms[i];
    if (!std::all_of(uv.begin(), uv.end(),
                     [](float x) { return std::isfinite(x); }))
      throw std::invalid_argument("Material UV mapping must be finite");
    instanceRecords.push_back(
        {{data.instanceArguments[i], data.instanceClasses[i]}, uv});
  }
  const auto mapping = std::as_bytes(std::span(instanceRecords));
  const std::array<std::span<const std::byte>, 3> sources{
      data.arguments, data.resources, mapping};
  for (auto bytes : sources)
    if (bytes.size() > props.limits.maxStorageBufferRange)
      throw std::length_error("Material records exceed storage buffer range");
  if (data.arguments.size() % 4 || data.resources.size() % 16 ||
      data.arguments.size() > size_t(INT32_MAX))
    throw std::invalid_argument("Invalid material record layout");
  for (size_t i = 0; i < data.resources.size() / 16; ++i) {
    const uint32_t image = word(data.resources, i * 4);
    if (image == UINT32_MAX)
      continue;
    if (image >= data.imageExtents.size() || !data.imageExtents[image][0] ||
        !data.imageExtents[image][1] ||
        word(data.resources, i * 4 + 1) != data.imageExtents[image][0] ||
        word(data.resources, i * 4 + 2) != data.imageExtents[image][1])
      throw std::invalid_argument("Invalid material image binding");
    const float gamma = std::bit_cast<float>(word(data.resources, i * 4 + 3));
    if (!std::isfinite(gamma) || gamma <= 0)
      throw std::invalid_argument("Invalid material image gamma");
  }
  if (data.commonRecords)
    validateCommonMaterialRecords(data.arguments, data.resources,
                                  data.instanceArguments, data.instanceClasses, dependencies);
  for (size_t i = 0; i < data.instanceArguments.size(); ++i) {
    if (data.commonRecords &&
        data.instanceClasses[i] == OVR_MATERIAL_INSTANCE_FALLBACK)
      continue;
    const uint32_t base = data.instanceArguments[i];
    if (base % 4 || uint64_t(base) + 8 > data.arguments.size() / 4)
      throw std::invalid_argument("Invalid material instance argument offset");
    if (word(data.arguments, size_t(base) + 6) >= data.resources.size() / 16)
      throw std::invalid_argument("Invalid material resource table offset");
  }
  instanceCount_ = data.instanceArguments.size();
  const auto alignment = std::max<VkDeviceSize>(
      alignof(InstanceRecord), props.limits.minStorageBufferOffsetAlignment);
  residentBytes_ = OVR_MATERIAL_ARENA_HEADER_WORDS * sizeof(uint32_t);
  for (unsigned i = 0; i < sources.size(); ++i) {
    auto &binding = bindings_[i];
    binding.offset = aligned(residentBytes_, alignment);
    binding.range = std::max<VkDeviceSize>(4, sources[i].size());
    if (binding.offset >
        std::numeric_limits<VkDeviceSize>::max() - binding.range)
      throw std::length_error("Material arena size overflow");
    residentBytes_ = binding.offset + binding.range;
  }
  if (residentBytes_ > std::numeric_limits<size_t>::max() ||
      residentBytes_ > sizes.maxBufferSize)
    throw std::length_error("Material arena exceeds host/device buffer size");
  const bool packed = residentBytes_ <= props.limits.maxStorageBufferRange;
  if (data.commonRecords && !packed)
    throw std::length_error(
        "Common material arena exceeds storage buffer range");
  std::array<uint32_t, OVR_MATERIAL_ARENA_HEADER_WORDS> header{};
  header[OVR_MATERIAL_ARENA_SCHEMA] = OVR_MATERIAL_ARENA_VERSION;
  for (unsigned i = 0; i < bindings_.size(); ++i) {
    const auto offset = bindings_[i].offset / sizeof(uint32_t);
    if (offset > UINT32_MAX)
      throw std::length_error("Material arena word offset overflow");
    header[OVR_MATERIAL_ARENA_ARGUMENTS + i] = uint32_t(offset);
  }
  header[OVR_MATERIAL_ARENA_ARGUMENT_WORDS] =
      uint32_t(data.arguments.size() / sizeof(uint32_t));
  header[OVR_MATERIAL_ARENA_RESOURCE_COUNT] =
      uint32_t(data.resources.size() / 16);
  header[OVR_MATERIAL_ARENA_INSTANCE_COUNT] = uint32_t(instanceCount_);
  header[OVR_MATERIAL_ARENA_FLAGS] =
      data.commonRecords ? OVR_MATERIAL_ARENA_COMMON : 0;
  VkPhysicalDeviceMemoryProperties memory;
  vkGetPhysicalDeviceMemoryProperties(physical, &memory);
  auto allocate = [&](Buffer &buffer, VkBufferUsageFlags usage,
                      VkMemoryPropertyFlags required) {
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = residentBytes_;
    info.usage = usage;
    check(vkCreateBuffer(device_, &info, nullptr, &buffer.handle));
    VkMemoryRequirements needs;
    vkGetBufferMemoryRequirements(device_, buffer.handle, &needs);
    uint32_t type = 0;
    while (type < memory.memoryTypeCount &&
           (!(needs.memoryTypeBits & (1u << type)) ||
            (memory.memoryTypes[type].propertyFlags & required) != required))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No material storage memory type");
    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = needs.size;
    alloc.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &alloc, nullptr, &buffer.memory));
    check(vkBindBufferMemory(device_, buffer.handle, buffer.memory, 0));
    buffer.bytes = needs.size;
  };
  try {
    allocate(resident_,
             VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT,
             VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    allocate(staging_, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    void *mapped = nullptr;
    check(vkMapMemory(device_, staging_.memory, 0, residentBytes_, 0, &mapped));
    std::memcpy(mapped, header.data(), sizeof(header));
    size_t end = sizeof(header);
    for (unsigned i = 0; i < sources.size(); ++i) {
      auto *bytes = static_cast<std::byte *>(mapped);
      const size_t offset = size_t(bindings_[i].offset);
      // Copy payloads once; initialize only padding and empty descriptor
      // ranges.
      std::memset(bytes + end, 0, offset - end);
      if (!sources[i].empty())
        std::memcpy(bytes + offset, sources[i].data(), sources[i].size());
      else
        std::memset(bytes + offset, 0, size_t(bindings_[i].range));
      end = offset + size_t(bindings_[i].range);
      bindings_[i].buffer = resident_.handle;
    }
    for (size_t i=0; i<data.instanceArguments.size(); ++i) {
      if (data.commonRecords && data.instanceClasses[i]==OVR_MATERIAL_INSTANCE_FALLBACK)
        continue;
      const uint32_t resourceBase=word(data.arguments,
          size_t(data.instanceArguments[i])+OVR_MATERIAL_RESOURCE_BASE);
      if (word(data.resources,size_t(resourceBase)*OVR_MATERIAL_RESOURCE_WORDS)!=OVR_MATERIAL_INVALID_IMAGE)
        continue;
      const uint32_t samplerBase=uint32_t(data.imageExtents.size());
      auto* resources=static_cast<std::byte*>(mapped)+bindings_[1].offset;
      std::memcpy(resources+(size_t(resourceBase)*OVR_MATERIAL_RESOURCE_WORDS+
                            OVR_MATERIAL_NATIVE_SAMPLER_BASE)*4,&samplerBase,4);
    }
    if (packed)
      arenaBinding_ =
          VkDescriptorBufferInfo{resident_.handle, 0, residentBytes_};
    vkUnmapMemory(device_, staging_.memory);
  } catch (...) {
    destroy(staging_);
    destroy(resident_);
    throw;
  }
}
MaterialStorage::~MaterialStorage() {
  destroy(staging_);
  destroy(resident_);
}
void MaterialStorage::destroy(Buffer &buffer) noexcept {
  if (buffer.handle)
    vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)
    vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void MaterialStorage::recordUpload(VkCommandBuffer cmd) const {
  if (submitted_)
    return;
  const VkBufferCopy copy{0, 0, residentBytes_};
  vkCmdCopyBuffer(cmd, staging_.handle, resident_.handle, 1, &copy);
  VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT |
                         VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.buffer = resident_.handle;
  barrier.size = residentBytes_;
  VkDependencyInfo dep{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dep.bufferMemoryBarrierCount = 1;
  dep.pBufferMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(cmd, &dep);
}
void MaterialStorage::retireUpload() {
  if (!submitted_)
    throw std::logic_error("Material upload has not been submitted");
  destroy(staging_);
}
} // namespace ovr::detail
