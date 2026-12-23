// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

namespace ovr {

auto VulkanBackend::Impl::retireTextureUpload() -> void {
  if (!pendingTextureUploadCommand)
    return;
  const VkResult completed =
      vkWaitForFences(device, 1, &textureUploadFence, VK_TRUE, UINT64_MAX);
  if (completed != VK_SUCCESS) {
    failed = true;
    check(completed);
  }
  vkFreeCommandBuffers(device, pool, 1, &pendingTextureUploadCommand);
  pendingTextureUploadCommand = {};
  pendingTextureUploadResources.reset();
}

auto VulkanBackend::Impl::memoryType(uint32_t bits, VkMemoryPropertyFlags flags,
                                     VkMemoryPropertyFlags preferred)
    -> uint32_t {
  if (preferred) {
    for (uint32_t i = 0; i < memoryProperties.memoryTypeCount; ++i)
      if ((bits & (1u << i)) && (memoryProperties.memoryTypes[i].propertyFlags &
                                 (flags | preferred)) == (flags | preferred))
        return i;
  }
  for (uint32_t i = 0; i < memoryProperties.memoryTypeCount; ++i)
    if ((bits & (1u << i)) &&
        (memoryProperties.memoryTypes[i].propertyFlags & flags) == flags)
      return i;
  throw std::runtime_error("Required Vulkan memory type unavailable");
}

auto VulkanBackend::Impl::destroy(Buffer &b) -> void {
  b.externalMapping.reset();
  b.dmaBufExport.reset();
  if (b.mapped)
    vkUnmapMemory(device, b.memory);
  if (b.handle)
    vkDestroyBuffer(device, b.handle, nullptr);
  if (b.memory)
    vkFreeMemory(device, b.memory, nullptr);
  b = {};
}

auto VulkanBackend::Impl::destroy(Image &i) -> void {
  if (i.view)
    vkDestroyImageView(device, i.view, nullptr);
  if (i.handle)
    vkDestroyImage(device, i.handle, nullptr);
  if (i.memory)
    vkFreeMemory(device, i.memory, nullptr);
  i = {};
}

auto VulkanBackend::Impl::buffer(
    Buffer &target, VkDeviceSize size, VkBufferUsageFlags usage, bool host,
    bool readback, bool external, VkMemoryPropertyFlags preferred,
    VkExternalMemoryHandleTypeFlagBits externalType) -> void {
  Buffer b;
  try {
    VkBufferCreateInfo ci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    VkExternalMemoryBufferCreateInfo externalInfo{
        VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO};
    externalInfo.handleTypes = externalType;
    ci.pNext = external ? &externalInfo : nullptr;
    ci.size = size;
    ci.usage = usage;
    check(vkCreateBuffer(device, &ci, nullptr, &b.handle));
    VkMemoryRequirements req;
    vkGetBufferMemoryRequirements(device, b.handle, &req);
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    VkMemoryDedicatedAllocateInfo dedicated{
        VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
    dedicated.buffer = b.handle;
    VkExportMemoryAllocateInfo exportInfo{
        VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO};
    exportInfo.handleTypes = externalType;
    exportInfo.pNext = &dedicated;
    ai.pNext = external ? &exportInfo : nullptr;
    VkMemoryAllocateFlagsInfo addressFlags{
        VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
    if (usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) {
      addressFlags.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
      addressFlags.pNext = ai.pNext;
      ai.pNext = &addressFlags;
    }
    ai.allocationSize = req.size;
    b.allocationBytes = req.size;
    ai.memoryTypeIndex =
        memoryType(req.memoryTypeBits,
                   host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                              VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                        : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
                   readback ? VK_MEMORY_PROPERTY_HOST_CACHED_BIT : preferred);
    auto allocation = vkAllocateMemory(device, &ai, nullptr, &b.memory);
    if (allocation == VK_ERROR_OUT_OF_DEVICE_MEMORY && host && preferred) {
      const auto fallback = memoryType(
          req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                  VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
      if (fallback != ai.memoryTypeIndex) {
        ai.memoryTypeIndex = fallback;
        b.memory = {};
        allocation = vkAllocateMemory(device, &ai, nullptr, &b.memory);
      }
    }
    check(allocation);
    b.memoryTypeIndex = ai.memoryTypeIndex;
    b.memoryFlags =
        memoryProperties.memoryTypes[ai.memoryTypeIndex].propertyFlags;
    b.externalType =
        external ? externalType : VkExternalMemoryHandleTypeFlagBits{};
    check(vkBindBufferMemory(device, b.handle, b.memory, 0));
    if (b.externalType == VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT)
      b.dmaBufExport = std::make_shared<DmaBufExport>();
    if (host)
      check(vkMapMemory(device, b.memory, 0, VK_WHOLE_SIZE, 0, &b.mapped));
  } catch (...) {
    destroy(b);
    throw;
  }
  target = b;
}

auto VulkanBackend::Impl::submitQueue(const VkSubmitInfo &submit, VkFence fence,
                                      VkQueue target)
    -> VkResult {
  std::lock_guard lock(queueMutex);
  return vkQueueSubmit(target ? target : queue, 1, &submit, fence);
}

auto VulkanBackend::Impl::waitDeviceIdle() -> VkResult {
  // Device-wide waits must exclude host submissions to every queue.
  std::lock_guard lock(queueMutex);
  return vkDeviceWaitIdle(device);
}

auto VulkanBackend::Impl::waitQueueIdle() -> VkResult {
  std::lock_guard lock(queueMutex);
  return vkQueueWaitIdle(queue);
}

auto VulkanBackend::Impl::image(Image &image, VkFormat format,
                                VkImageUsageFlags usage,
                                VkImageAspectFlags aspect, uint32_t imageWidth,
                                uint32_t imageHeight, uint32_t mipLevels,
                                VkSampleCountFlagBits sampleCount,
                                uint32_t layers, VkImageCreateFlags flags) -> void {
  VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  ci.flags = flags;
  ci.imageType = VK_IMAGE_TYPE_2D;
  ci.format = format;
  ci.extent = {imageWidth ? imageWidth : width,
               imageHeight ? imageHeight : height, 1};
  ci.mipLevels = mipLevels;
  ci.arrayLayers = std::max(layers, 1u);
  ci.samples = sampleCount;
  ci.tiling = VK_IMAGE_TILING_OPTIMAL;
  ci.usage = usage;
  check(vkCreateImage(device, &ci, nullptr, &image.handle));
  VkMemoryRequirements req;
  vkGetImageMemoryRequirements(device, image.handle, &req);
  VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  ai.allocationSize = req.size;
  image.allocationBytes = req.size;
  ai.memoryTypeIndex =
      memoryType(req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  check(vkAllocateMemory(device, &ai, nullptr, &image.memory));
  check(vkBindImageMemory(device, image.handle, image.memory, 0));
  VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  vi.image = image.handle;
  vi.viewType = layers ? VK_IMAGE_VIEW_TYPE_2D_ARRAY : VK_IMAGE_VIEW_TYPE_2D;
  vi.format = format;
  vi.subresourceRange = {aspect, 0, mipLevels, 0, ci.arrayLayers};
  check(vkCreateImageView(device, &vi, nullptr, &image.view));
}

auto VulkanBackend::Impl::multisampleTargets(Image &color, Image &depth)
    -> void {
  if (samples == VK_SAMPLE_COUNT_1_BIT)
    return;
  image(color, VK_FORMAT_R8G8B8A8_UNORM, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
        VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1, samples);
  image(depth, VK_FORMAT_D32_SFLOAT,
        VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
            (surfaceResolveRequested ? VK_IMAGE_USAGE_SAMPLED_BIT : 0), VK_IMAGE_ASPECT_DEPTH_BIT,
        0, 0, 1, samples);
}

auto VulkanBackend::Impl::barrier(
    VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect,
    VkImageLayout oldLayout, VkImageLayout newLayout,
    VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
    VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess, uint32_t firstMip,
    uint32_t mipCount, uint32_t layers) -> void {
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  b.srcStageMask = srcStage;
  b.srcAccessMask = srcAccess;
  b.dstStageMask = dstStage;
  b.dstAccessMask = dstAccess;
  b.oldLayout = oldLayout;
  b.newLayout = newLayout;
  b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.image = image;
  b.subresourceRange = {aspect, firstMip, mipCount, 0, layers};
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  d.imageMemoryBarrierCount = 1;
  d.pImageMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &d);
}

} // namespace ovr
