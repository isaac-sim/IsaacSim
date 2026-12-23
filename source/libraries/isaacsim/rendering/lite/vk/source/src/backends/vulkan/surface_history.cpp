// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "surface_history.h"
#include <cstring>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Surface history Vulkan error " +
                             std::to_string(result));
}
} // namespace
SurfaceHistory::SurfaceHistory(VkPhysicalDevice physical, VkDevice device,
                               bool exactReuse)
    : physical_(physical), device_(device), exactReuse_(exactReuse) {
  try {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical_, &properties);
    maximumRange_ = properties.limits.maxStorageBufferRange;
    VkDescriptorSetLayoutBinding bindings[13]{};
    const unsigned bindingCount = exactReuse_ ? 13 : 8;
    for (unsigned i = 0; i < bindingCount; ++i) {
      auto type = (i == 2 || (i >= 6 && i <= 11))
                      ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                  : i == 5 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      bindings[i] = {i, type, 1,
                     VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT,
                     nullptr};
    }
    VkDescriptorSetLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount = bindingCount;
    layout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &layout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, exactReuse_ ? 15u : 12u},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 3},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, exactReuse_ ? 21u : 9u}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = 3;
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
SurfaceHistory::Buffer SurfaceHistory::buffer(VkDeviceSize bytes, bool host) {
  if (bytes > maximumRange_)
    throw std::runtime_error("Surface history exceeds storage buffer range");
  Buffer out;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = host ? VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT
                        : VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    check(vkCreateBuffer(device_, &create, nullptr, &out.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, out.handle, &requirements);
    VkPhysicalDeviceMemoryProperties properties;
    vkGetPhysicalDeviceMemoryProperties(physical_, &properties);
    auto flags = host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                      : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    unsigned type = 0;
    while (type < properties.memoryTypeCount &&
           (!(requirements.memoryTypeBits & (1u << type)) ||
            (properties.memoryTypes[type].propertyFlags & flags) !=
                unsigned(flags)))
      ++type;
    if (type == properties.memoryTypeCount)
      throw std::runtime_error("No surface history memory type");
    VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocate.allocationSize = requirements.size;
    allocate.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocate, nullptr, &out.memory));
    check(vkBindBufferMemory(device_, out.handle, out.memory, 0));
    if (host)
      check(vkMapMemory(device_, out.memory, 0, bytes, 0, &out.mapped));
  } catch (...) {
    release(out);
    throw;
  }
  return out;
}
void SurfaceHistory::release(Buffer &buffer) {
  if (buffer.mapped)
    vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle)
    vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)
    vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void SurfaceHistory::destroy() {
  for (auto &slot : slots_) {
    release(slot.ages);
    release(slot.parameters);
  }
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
}
SurfaceHistory::~SurfaceHistory() { destroy(); }
bool SurfaceHistory::compatible(const Lighting &l) const {
  return previous_ >= 0 &&
         l.environmentControl == lighting_.environmentControl &&
         l.environmentTint == lighting_.environmentTint &&
         l.environmentRotation == lighting_.environmentRotation &&
         l.environmentSH == lighting_.environmentSH &&
         l.environmentLobes == lighting_.environmentLobes &&
         l.environmentDiffuseControl == lighting_.environmentDiffuseControl &&
         l.environmentDiffuseRadiance == lighting_.environmentDiffuseRadiance;
}
void SurfaceHistory::prepare(unsigned index, unsigned previous, uint32_t width,
                             uint32_t height, VkBuffer previousVisibility,
                             VkBuffer previousMaterials,
                             VkImageView previousIds, VkImageView currentDepth,
                             VkImageView previousDepth, bool valid,
                             uint32_t phase, uint32_t samples,
                             std::array<VkImageView, 4> previousCoarse,
                             VkBuffer captureChanges) {
  auto &slot = slots_.at(index);
  uint64_t pixels = uint64_t(width) * height;
  if (slot.pixels != pixels) {
    auto next = buffer(pixels * 4, false);
    release(slot.ages);
    slot.ages = next;
    slot.pixels = pixels;
  }
  if (!slot.parameters.handle)
    slot.parameters = buffer(32, true);
  const uint32_t parameters[]{width, height, uint32_t(valid), samples, phase, 4,
                              0,     0};
  std::memcpy(slot.parameters.mapped, parameters, sizeof(parameters));
  VkDescriptorBufferInfo buffers[]{
      {previousVisibility, 0, VK_WHOLE_SIZE},
      {previousMaterials, 0, VK_WHOLE_SIZE},
      {},
      {valid ? slots_.at(previous).ages.handle : slot.ages.handle, 0,
       VK_WHOLE_SIZE},
      {slot.ages.handle, 0, VK_WHOLE_SIZE},
      {slot.parameters.handle, 0, 32}};
  VkDescriptorImageInfo images[]{
      {sampler_, previousIds, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, currentDepth, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {sampler_, previousDepth, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {sampler_, previousCoarse[0], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, previousCoarse[1], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, previousCoarse[2], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, previousCoarse[3], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
  VkDescriptorBufferInfo changes{captureChanges, 0, 109 * sizeof(uint32_t)};
  VkWriteDescriptorSet writes[13]{};
  const unsigned count = exactReuse_ ? 13 : 8;
  unsigned written = 0;
  for (unsigned i = 0; i < count; ++i) {
    // Exact result reuse never samples camera depth. Its ordinary 1x targets
    // need not have sampled-image usage; leave these unused bindings unwritten.
    if (exactReuse_ && (i == 6 || i == 7))
      continue;
    auto &w = writes[written++];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = slot.set;
    w.dstBinding = i;
    w.descriptorCount = 1;
    if (i == 2 || (i >= 6 && i <= 11)) {
      w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      w.pImageInfo = &images[i == 2 ? 0 : i - 5];
    } else {
      w.descriptorType = i == 5 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      w.pBufferInfo = i == 12 ? &changes : &buffers[i];
    }
  }
  vkUpdateDescriptorSets(device_, written, writes, 0, nullptr);
}
} // namespace ovr::detail
