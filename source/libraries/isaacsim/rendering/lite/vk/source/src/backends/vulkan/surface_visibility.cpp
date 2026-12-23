// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "surface_visibility.h"
#include <cstring>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Surface visibility Vulkan error " +
                             std::to_string(result));
}
} // namespace
SurfaceVisibility::SurfaceVisibility(VkPhysicalDevice physical, VkDevice device,
                                     unsigned stride, bool profile, bool queued,
                                     bool prepared)
    : physical_(physical), device_(device), stride_(stride), profile_(profile),
      queued_(queued), prepared_(prepared) {
  try {
    VkImageFormatProperties properties;
    check(vkGetPhysicalDeviceImageFormatProperties(
        physical_, VK_FORMAT_R32G32B32A32_SFLOAT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
        &properties));
    const unsigned bindingCount = prepared_ ? 8 : queued_ ? 7 : 5;
    VkDescriptorSetLayoutBinding bindings[8]{};
    for (unsigned i = 0; i < bindingCount; ++i)
      bindings[i] = {i,
                     i < 4 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                     1,
                     VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT,
                     nullptr};
    VkDescriptorSetLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = bindingCount;
    layout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &layout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 12},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, prepared_ ? 12u
                                            : queued_ ? 9u
                                                      : 3u}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &layout_;
    for (auto &slot : slots_)
      check(vkAllocateDescriptorSets(device_, &allocate, &slot.set));
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
  } catch (...) {
    destroy();
    throw;
  }
}
uint32_t SurfaceVisibility::memoryType(uint32_t bits,
                                       VkMemoryPropertyFlags flags,
                                       VkMemoryPropertyFlags preferred) const {
  VkPhysicalDeviceMemoryProperties properties;
  vkGetPhysicalDeviceMemoryProperties(physical_, &properties);
  for (const auto wanted : {flags | preferred, flags})
    for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
      if ((bits & (1u << i)) &&
          (properties.memoryTypes[i].propertyFlags & wanted) == wanted)
        return i;
  throw std::runtime_error("No surface visibility memory type");
}
void SurfaceVisibility::release(Slot &slot) {
  for (auto buffer : {slot.queue, slot.resolved, slot.materials}) {
    if (buffer.handle)
      vkDestroyBuffer(device_, buffer.handle, nullptr);
    if (buffer.memory)
      vkFreeMemory(device_, buffer.memory, nullptr);
  }
  for (auto &image : slot.images) {
    if (image.view)
      vkDestroyImageView(device_, image.view, nullptr);
    if (image.handle)
      vkDestroyImage(device_, image.handle, nullptr);
    if (image.memory)
      vkFreeMemory(device_, image.memory, nullptr);
  }
  if (slot.mapped)
    vkUnmapMemory(device_, slot.readbackMemory);
  if (slot.readback)
    vkDestroyBuffer(device_, slot.readback, nullptr);
  if (slot.readbackMemory)
    vkFreeMemory(device_, slot.readbackMemory, nullptr);
  if (slot.flags)
    vkDestroyBuffer(device_, slot.flags, nullptr);
  if (slot.flagsMemory)
    vkFreeMemory(device_, slot.flagsMemory, nullptr);
  const auto set = slot.set;
  slot = {};
  slot.set = set;
}
void SurfaceVisibility::destroy() {
  for (auto &slot : slots_)
    release(slot);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
SurfaceVisibility::~SurfaceVisibility() { destroy(); }
void SurfaceVisibility::prepare(unsigned index, uint32_t width,
                                uint32_t height) {
  auto &slot = slots_.at(index);
  if (slot.width != width || slot.height != height) {
    Slot next;
    try {
      next.width = width;
      next.height = height;
      next.extent = {(width + stride_ - 1) / stride_,
                     (height + stride_ - 1) / stride_};
      if (queued_) {
        const VkDeviceSize pixels = VkDeviceSize(width) * height;
        if (pixels >= (1u << 29))
          throw std::runtime_error("Visibility queue pixel identity overflow");
        next.queue = gpuBuffer(16 + (prepared_ ? 4 : 64) * pixels,
                               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                   VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                                   VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                                   (profile_ ? VK_BUFFER_USAGE_TRANSFER_SRC_BIT : 0));
        next.resolved =
            gpuBuffer(36 * pixels, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
        if (prepared_)
          next.materials =
              gpuBuffer(80 + 64 * pixels, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                              VK_BUFFER_USAGE_TRANSFER_DST_BIT);
      }
      for (auto &target : next.images) {
        VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        image.imageType = VK_IMAGE_TYPE_2D;
        image.format = VK_FORMAT_R32G32B32A32_SFLOAT;
        image.extent = {next.extent.width, next.extent.height, 1};
        image.mipLevels = image.arrayLayers = 1;
        image.samples = VK_SAMPLE_COUNT_1_BIT;
        image.tiling = VK_IMAGE_TILING_OPTIMAL;
        image.usage =
            VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        check(vkCreateImage(device_, &image, nullptr, &target.handle));
        VkMemoryRequirements requirements;
        vkGetImageMemoryRequirements(device_, target.handle, &requirements);
        VkMemoryAllocateInfo memory{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        memory.allocationSize = requirements.size;
        memory.memoryTypeIndex = memoryType(
            requirements.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        check(vkAllocateMemory(device_, &memory, nullptr, &target.memory));
        check(vkBindImageMemory(device_, target.handle, target.memory, 0));
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = target.handle;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = image.format;
        view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        check(vkCreateImageView(device_, &view, nullptr, &target.view));
      }
      VkBufferCreateInfo flags{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
      flags.size = profile_ ? profileBytes(width, height)
                            : sizeof(uint32_t);
      VkPhysicalDeviceProperties properties;
      vkGetPhysicalDeviceProperties(physical_, &properties);
      if (flags.size > properties.limits.maxStorageBufferRange)
        throw std::runtime_error(
            "Surface visibility profile exceeds storage-buffer range");
      flags.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                    VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                    VK_BUFFER_USAGE_TRANSFER_DST_BIT;
      check(vkCreateBuffer(device_, &flags, nullptr, &next.flags));
      VkMemoryRequirements requirements;
      vkGetBufferMemoryRequirements(device_, next.flags, &requirements);
      VkMemoryAllocateInfo memory{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      memory.allocationSize = requirements.size;
      memory.memoryTypeIndex = memoryType(requirements.memoryTypeBits,
                                          VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
      check(vkAllocateMemory(device_, &memory, nullptr, &next.flagsMemory));
      check(vkBindBufferMemory(device_, next.flags, next.flagsMemory, 0));
      if (profile_) {
        // Append the actual indirect command/count, without growing the
        // shader-visible profile buffer or using readback to generate work.
        if (queued_) flags.size += 16;
        flags.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
        check(vkCreateBuffer(device_, &flags, nullptr, &next.readback));
        vkGetBufferMemoryRequirements(device_, next.readback, &requirements);
        memory.allocationSize = requirements.size;
        memory.memoryTypeIndex =
            memoryType(requirements.memoryTypeBits,
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                           VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                       VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
        check(
            vkAllocateMemory(device_, &memory, nullptr, &next.readbackMemory));
        check(
            vkBindBufferMemory(device_, next.readback, next.readbackMemory, 0));
        check(vkMapMemory(device_, next.readbackMemory, 0, VK_WHOLE_SIZE, 0,
                          &next.mapped));
      }
      next.set = slot.set;
    } catch (...) {
      release(next);
      throw;
    }
    release(slot);
    slot = next;
    VkDescriptorImageInfo images[4];
    VkWriteDescriptorSet writes[8]{};
    for (unsigned i = 0; i < 4; ++i)
      images[i] = {sampler_, slot.images[i].view,
                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorBufferInfo flags{slot.flags, 0,
                                 profile_ ? profileBytes(width, height)
                                          : sizeof(uint32_t)};
    for (unsigned i = 0; i < 5; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = slot.set;
      writes[i].dstBinding = i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = i < 4
                                     ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                                     : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      if (i < 4)
        writes[i].pImageInfo = &images[i];
      else
        writes[i].pBufferInfo = &flags;
    }
    vkUpdateDescriptorSets(device_, 5, writes, 0, nullptr);
    if (queued_) {
      VkDescriptorBufferInfo buffers[]{
          {slot.queue.handle, 0, VK_WHOLE_SIZE},
          {slot.resolved.handle, 0, VK_WHOLE_SIZE},
          {slot.materials.handle, 0, VK_WHOLE_SIZE}};
      const unsigned count = prepared_ ? 3 : 2;
      for (unsigned i = 0; i < count; ++i) {
        writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        writes[i].dstSet = slot.set;
        writes[i].dstBinding = 5 + i;
        writes[i].descriptorCount = 1;
        writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[i].pBufferInfo = &buffers[i];
      }
      vkUpdateDescriptorSets(device_, count, writes, 0, nullptr);
    }
  }
}
void SurfaceVisibility::beginProfile(VkCommandBuffer command,
                                     unsigned index) const {
  if (!profile_)
    return;
  vkCmdFillBuffer(command, slots_[index].flags, 0, VK_WHOLE_SIZE, 0);
  VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.buffer = slots_[index].flags;
  barrier.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
void SurfaceVisibility::endProfile(VkCommandBuffer command,
                                   unsigned index) const {
  if (!profile_)
    return;
  VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                         VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  barrier.srcAccessMask =
      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
  barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  barrier.buffer = slots_[index].flags;
  barrier.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(command, &dependency);
  VkBufferCopy copy{0, 0, profileBytes(slots_[index].width, slots_[index].height)};
  vkCmdCopyBuffer(command, slots_[index].flags, slots_[index].readback, 1,
                  &copy);
  if (queued_) {
    barrier.buffer = slots_[index].queue.handle;
    vkCmdPipelineBarrier2(command, &dependency);
    const VkBufferCopy queueCopy{0, copy.size, 16};
    vkCmdCopyBuffer(command, slots_[index].queue.handle, slots_[index].readback,
                    1, &queueCopy);
  }
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  barrier.buffer = slots_[index].readback;
  vkCmdPipelineBarrier2(command, &dependency);
}
SurfaceVisibility::Statistics
SurfaceVisibility::statistics(unsigned index) const {
  Statistics result;
  if (!profile_)
    return result;
  const auto &slot = slots_[index];
  result.pixels = uint64_t(slot.width) * slot.height;
  const auto *flags = static_cast<const uint32_t *>(slot.mapped);
  if (queued_) {
    std::array<uint32_t, 4> command;
    std::memcpy(command.data(), static_cast<const uint8_t *>(slot.mapped) +
                    profileBytes(slot.width, slot.height), sizeof(command));
    result.queueEntries = command[3];
    result.queueInvocations = uint64_t(command[0]) * command[1] * command[2] * 64;
  }
  for (uint64_t i = 0; i < result.pixels; ++i)
    if (flags[i] & 1u) {
      ++result.lit;
      for (unsigned lobe = 0; lobe < 3; ++lobe) {
        result.needed[lobe] += bool(flags[i] & (16u << lobe));
        result.reused[lobe] += bool(flags[i] & (2u << lobe));
        result.historyAccepted[lobe] += bool(flags[i] & (16u << lobe)) && bool(flags[i] & (256u << lobe));
      }
    }
  if (prepared_ && queued_)
    for (unsigned stage = 0; stage < result.traversal.size(); ++stage)
      for (unsigned i = 0; i < result.traversal[stage].size(); ++i) {
        const auto at = result.pixels +
            2u * (stage * OVR_ENVIRONMENT_TRAVERSAL_COUNTERS + i);
        result.traversal[stage][i] = uint64_t(flags[at]) |
                                     (uint64_t(flags[at + 1]) << 32u);
      }
  return result;
}
SurfaceVisibility::Buffer
SurfaceVisibility::gpuBuffer(VkDeviceSize size,
                             VkBufferUsageFlags usage) const {
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical_, &properties);
  if (size > properties.limits.maxStorageBufferRange)
    throw std::runtime_error("Visibility work buffer exceeds device range");
  Buffer result;
  try {
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = size;
    buffer.usage = usage;
    check(vkCreateBuffer(device_, &buffer, nullptr, &result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkMemoryAllocateInfo memory{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    memory.allocationSize = requirements.size;
    memory.memoryTypeIndex = memoryType(requirements.memoryTypeBits,
                                        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    check(vkAllocateMemory(device_, &memory, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
  } catch (...) {
    if (result.handle)
      vkDestroyBuffer(device_, result.handle, nullptr);
    if (result.memory)
      vkFreeMemory(device_, result.memory, nullptr);
    throw;
  }
  return result;
}
namespace {
void workBarrier(VkCommandBuffer command, VkPipelineStageFlags2 source,
                 VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
                 VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = destination;
  memory.dstAccessMask = destinationAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &dependency);
}
} // namespace
void SurfaceVisibility::beginQueue(VkCommandBuffer command,
                                   unsigned slot) const {
  vkCmdFillBuffer(command, slots_[slot].queue.handle, 0, 16, 0);
  workBarrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
              VK_ACCESS_2_TRANSFER_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                  VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
}
void SurfaceVisibility::classified(VkCommandBuffer command) const {
  workBarrier(
      command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
      VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
}
void SurfaceVisibility::dispatchReady(VkCommandBuffer command) const {
  workBarrier(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
              VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT |
                  VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT |
                  VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
void SurfaceVisibility::evaluationComplete(VkCommandBuffer command) const {
  workBarrier(command,
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
void SurfaceVisibility::materialHeader(VkCommandBuffer command, unsigned slot,
                                       const float *camera,
                                       uint32_t vertexCount, bool split) const {
  std::array<uint32_t, 20> header;
  std::memcpy(header.data(), camera, 64);
  header[16] = slots_[slot].width;
  header[17] = slots_[slot].height;
  header[18] = vertexCount;
  header[19] = split;
  vkCmdUpdateBuffer(command, slots_[slot].materials.handle, 0, sizeof(header),
                    header.data());
  workBarrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
              VK_ACCESS_2_TRANSFER_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                  VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
void SurfaceVisibility::materialsReady(VkCommandBuffer command) const {
  workBarrier(command,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_TRANSFER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                  VK_ACCESS_2_TRANSFER_WRITE_BIT,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                  VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
              VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
} // namespace ovr::detail
