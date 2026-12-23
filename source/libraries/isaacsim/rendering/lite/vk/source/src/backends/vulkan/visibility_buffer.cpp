// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "visibility_buffer.h"
#include "visibility_resolve.h"
#include <ovr/detail/surface_identity_layout.h>
#include <ovr/scene.h>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Visibility buffer Vulkan error " +
                             std::to_string(result));
}
void validateInstanceRange(VkDeviceSize bytes) {
  // Existing storage-range limits are much tighter, but the encoding must
  // remain explicit if buffer capabilities or the instance layout change.
  // A count of 2^31 is representable: its last index is 0x7fffffff.
  if (bytes % sizeof(Instance) ||
      bytes / sizeof(Instance) > OVR_SURFACE_MAX_INSTANCE_COUNT)
    throw std::invalid_argument("Instance storage exceeds surface identity range");
}
} // namespace
VisibilityBuffer::VisibilityBuffer(VkPhysicalDevice physical, VkDevice device,
                                   bool motion, bool regional,
                                   VkSampleCountFlagBits samples,
                                   VkPipelineCache cache,
                                   VkShaderStageFlags regionalReadStages)
    : physical_(physical), device_(device), motion_(motion),
      regional_(regional), samples_(samples) {
  try {
    if (samples_ != VK_SAMPLE_COUNT_1_BIT && samples_ != VK_SAMPLE_COUNT_4_BIT)
      throw std::invalid_argument(
          "Visibility buffer requires 1x or 4x samples");
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical_, &properties);
    maxBufferRange_ = properties.limits.maxStorageBufferRange;
    bufferAlignment_ = properties.limits.minStorageBufferOffsetAlignment;
    VkImageFormatProperties imageProperties;
    check(vkGetPhysicalDeviceImageFormatProperties(
        physical_, VK_FORMAT_R32G32_UINT, VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
        &imageProperties));
    if (!(imageProperties.sampleCounts & samples_))
      throw std::runtime_error("Visibility identity sample count unsupported");
    std::array<VkDescriptorSetLayoutBinding, 14> bindings{};
    unsigned count = 0;
    for (unsigned i = 0; i < (regional_ ? 13u : motion_ ? 6u : 4u); ++i) {
      if (!motion_ && (i == 4 || i == 5))
        continue;
      const VkShaderStageFlags stages =
          VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT |
          ((regional_ && (i == 1 || i == 3 || i >= 6))
               ? (VK_SHADER_STAGE_VERTEX_BIT | regionalReadStages)
               : 0);
      bindings[count++] = {i,
                           i ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                             : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                           1, stages, nullptr};
    }
    const bool multisample = samples_ != VK_SAMPLE_COUNT_1_BIT;
    if (multisample)
      bindings[count++] = {13, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
                           VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    check(
        vkCreateDescriptorSetLayout(device_, &layout, nullptr, &emptyLayout_));
    layout.bindingCount = count;
    layout.pBindings = bindings.data();
    check(vkCreateDescriptorSetLayout(device_, &layout, nullptr, &layout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 3u * (1u + multisample)},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3u * (count - 1u - multisample)}};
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
    if (multisample)
      resolve_ = std::make_unique<MultisampleIdentityResolve>(device_, cache);
  } catch (...) {
    destroy();
    throw;
  }
}
VisibilityBuffer::Targets::~Targets() {
  if (multisampleView)
    vkDestroyImageView(owner->device_, multisampleView, nullptr);
  if (multisampleImage)
    vkDestroyImage(owner->device_, multisampleImage, nullptr);
  if (multisampleMemory)
    vkFreeMemory(owner->device_, multisampleMemory, nullptr);
  if (view)
    vkDestroyImageView(owner->device_, view, nullptr);
  if (image)
    vkDestroyImage(owner->device_, image, nullptr);
  if (memory)
    vkFreeMemory(owner->device_, memory, nullptr);
}
void VisibilityBuffer::destroy() {
  resolve_.reset();
  for (auto &slot : slots_)
    slot.targets.clear();
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (layout_)
    vkDestroyDescriptorSetLayout(device_, layout_, nullptr);
  if (emptyLayout_)
    vkDestroyDescriptorSetLayout(device_, emptyLayout_, nullptr);
}
VisibilityBuffer::~VisibilityBuffer() { destroy(); }
void VisibilityBuffer::prepare(
    unsigned index, uint32_t width, uint32_t height,
    const std::array<VkBuffer, 3> &geometry,
    const std::array<VkDeviceSize, 3> &sizes,
    const std::array<VkBuffer, 2> &motionBuffers,
    const std::array<VkDeviceSize, 2> &motionSizes,
    const std::array<VkDescriptorBufferInfo, 7> &regional) {
  validateInstanceRange(sizes[2]);
  auto &slot = slots_.at(index);
  auto &target = slot.targets.acquire(width, height, [&] {
    auto next = std::make_unique<Targets>(this);
    const auto allocateImage = [&](VkSampleCountFlagBits samples,
                                   VkImage &handle, VkDeviceMemory &allocation,
                                   VkImageView &imageView) {
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      image.imageType = VK_IMAGE_TYPE_2D;
      image.format = VK_FORMAT_R32G32_UINT;
      image.extent = {width, height, 1};
      image.mipLevels = image.arrayLayers = 1;
      image.samples = samples;
      image.tiling = VK_IMAGE_TILING_OPTIMAL;
      image.usage =
          VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
      check(vkCreateImage(device_, &image, nullptr, &handle));
      VkMemoryRequirements requirements;
      vkGetImageMemoryRequirements(device_, handle, &requirements);
      VkPhysicalDeviceMemoryProperties properties;
      vkGetPhysicalDeviceMemoryProperties(physical_, &properties);
      uint32_t type = 0;
      while (type < properties.memoryTypeCount &&
             (!(requirements.memoryTypeBits & (1u << type)) ||
              !(properties.memoryTypes[type].propertyFlags &
                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) ||
              requirements.size >
                  properties.memoryHeaps[properties.memoryTypes[type].heapIndex]
                      .size))
        ++type;
      if (type == properties.memoryTypeCount)
        throw std::runtime_error("No visibility image memory type");
      VkMemoryAllocateInfo memory{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      memory.allocationSize = requirements.size;
      next->allocationBytes += requirements.size;
      memory.memoryTypeIndex = type;
      check(vkAllocateMemory(device_, &memory, nullptr, &allocation));
      check(vkBindImageMemory(device_, handle, allocation, 0));
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = handle;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D;
      view.format = image.format;
      view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
      check(vkCreateImageView(device_, &view, nullptr, &imageView));
    };
    allocateImage(VK_SAMPLE_COUNT_1_BIT, next->image, next->memory, next->view);
    if (samples_ != VK_SAMPLE_COUNT_1_BIT)
      allocateImage(samples_, next->multisampleImage, next->multisampleMemory,
                    next->multisampleView);
    return next;
  });
  VkDescriptorImageInfo image{sampler_, target.view,
                              VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  VkDescriptorImageInfo multisample{sampler_, target.multisampleView,
                                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
  updateDescriptors(index,
                    {{{geometry[0], 0, sizes[0]},
                      {geometry[1], 0, sizes[1]},
                      {geometry[2], 0, sizes[2]}}},
                    {{{motionBuffers[0], 0, motionSizes[0]},
                      {motionBuffers[1], 0, motionSizes[1]}}},
                    regional, &image,
                    target.multisampleView ? &multisample : nullptr);
}
void VisibilityBuffer::resolveIdentities(VkCommandBuffer cmd, unsigned slot,
                                         VkImageView depth, uint32_t width,
                                         uint32_t height) {
  if (!resolve_)
    throw std::logic_error("Multisample identity resolve requires 4x targets");
  resolve_->record(cmd, slot, rasterView(slot), depth, view(slot), width,
                   height);
}
void VisibilityBuffer::prepareGeometry(
    unsigned index, const std::array<VkDescriptorBufferInfo, 3> &geometry,
    const std::array<VkDescriptorBufferInfo, 2> &motion,
    const std::array<VkDescriptorBufferInfo, 7> &regional) {
  updateDescriptors(index, geometry, motion, regional, nullptr);
}
void VisibilityBuffer::updateDescriptors(
    unsigned index, const std::array<VkDescriptorBufferInfo, 3> &geometry,
    const std::array<VkDescriptorBufferInfo, 2> &motion,
    const std::array<VkDescriptorBufferInfo, 7> &regional,
    const VkDescriptorImageInfo *image,
    const VkDescriptorImageInfo *multisample) {
  validateInstanceRange(geometry[2].range);
  const auto set = slots_.at(index).set;
  std::array<VkWriteDescriptorSet, 14> writes{};
  unsigned count = 0;
  auto append = [&](uint32_t binding, const VkDescriptorBufferInfo &buffer) {
    if (!buffer.buffer || !buffer.range || buffer.range > maxBufferRange_ ||
        buffer.offset % bufferAlignment_ ||
        buffer.offset > UINT64_MAX - buffer.range)
      throw std::invalid_argument("Invalid scene geometry storage range");
    auto &write = writes[count++];
    write = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = set;
    write.dstBinding = binding;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    write.pBufferInfo = &buffer;
  };
  for (unsigned i = 0; i < geometry.size(); ++i)
    append(1 + i, geometry[i]);
  if (motion_)
    for (unsigned i = 0; i < motion.size(); ++i)
      append(4 + i, motion[i]);
  if (regional_ && regional[0].buffer)
    for (unsigned i = 0; i < regional.size(); ++i)
      append(6 + i, regional[i]);
  if (image) {
    auto &write = writes[count++];
    write = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = set;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = image;
  }
  if (multisample) {
    auto &write = writes[count++];
    write = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = set;
    write.dstBinding = 13;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.pImageInfo = multisample;
  }
  vkUpdateDescriptorSets(device_, count, writes.data(), 0, nullptr);
}

} // namespace ovr::detail
