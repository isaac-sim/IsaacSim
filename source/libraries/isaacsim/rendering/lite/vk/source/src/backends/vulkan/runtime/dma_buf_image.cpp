// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "renderer_state.h"

#include <limits>

namespace ovr {
vulkan::DmaBufImage::~DmaBufImage() {
  if (image)
    vkDestroyImage(device, image, nullptr);
  if (memory)
    vkFreeMemory(device, memory, nullptr);
}

std::shared_ptr<DmaBufImage>
VulkanBackend::Impl::createDmaBufImage(uint32_t w, uint32_t h) {
  // Linear buffers can be external-texture-only on EGL. Chromium also needs
  // ordinary texture access. Ask Vulkan for a renderable, sampleable tiled
  // image instead of guessing a vendor's layout or depending on GL/GBM.
  constexpr auto format = VK_FORMAT_R8G8B8A8_UNORM;
  constexpr auto usage = VK_IMAGE_USAGE_TRANSFER_DST_BIT |
                         VK_IMAGE_USAGE_SAMPLED_BIT |
                         VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
  constexpr auto features = VK_FORMAT_FEATURE_TRANSFER_DST_BIT |
                            VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
                            VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT;
  VkDrmFormatModifierPropertiesListEXT list{
      VK_STRUCTURE_TYPE_DRM_FORMAT_MODIFIER_PROPERTIES_LIST_EXT};
  VkFormatProperties2 properties{VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2};
  properties.pNext = &list;
  vkGetPhysicalDeviceFormatProperties2(physical, format, &properties);
  std::vector<VkDrmFormatModifierPropertiesEXT> modifiers(
      list.drmFormatModifierCount);
  list.pDrmFormatModifierProperties = modifiers.data();
  vkGetPhysicalDeviceFormatProperties2(physical, format, &properties);
  modifiers.resize(list.drmFormatModifierCount);
  std::vector<uint64_t> compatible;
  for (const auto &candidate : modifiers) {
    if (!candidate.drmFormatModifier ||
        candidate.drmFormatModifierPlaneCount != 1 ||
        (candidate.drmFormatModifierTilingFeatures & features) != features)
      continue;
    VkPhysicalDeviceExternalImageFormatInfo external{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_IMAGE_FORMAT_INFO};
    external.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
    VkPhysicalDeviceImageDrmFormatModifierInfoEXT modifierInfo{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_DRM_FORMAT_MODIFIER_INFO_EXT};
    modifierInfo.pNext = &external;
    modifierInfo.drmFormatModifier = candidate.drmFormatModifier;
    modifierInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VkPhysicalDeviceImageFormatInfo2 query{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2};
    query.pNext = &modifierInfo;
    query.format = format;
    query.type = VK_IMAGE_TYPE_2D;
    query.tiling = VK_IMAGE_TILING_DRM_FORMAT_MODIFIER_EXT;
    query.usage = usage;
    VkExternalImageFormatProperties exportProperties{
        VK_STRUCTURE_TYPE_EXTERNAL_IMAGE_FORMAT_PROPERTIES};
    VkImageFormatProperties2 supported{
        VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2};
    supported.pNext = &exportProperties;
    const auto status =
        vkGetPhysicalDeviceImageFormatProperties2(physical, &query, &supported);
    if (status == VK_ERROR_FORMAT_NOT_SUPPORTED)
      continue;
    check(status);
    if (!(exportProperties.externalMemoryProperties.externalMemoryFeatures &
          VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT) ||
        supported.imageFormatProperties.maxExtent.width < w ||
        supported.imageFormatProperties.maxExtent.height < h)
      continue;

    compatible.push_back(candidate.drmFormatModifier);
  }
  // Let the driver select a layout appropriate for the actual image extent,
  // rather than picking the first advertised modifier (which can over-tile
  // small images). Linear export remains available when no image is suitable.
  if (compatible.empty())
    return {};
  auto result = std::make_shared<DmaBufImage>();
  result->device = device;
  VkImageDrmFormatModifierListCreateInfoEXT modifierList{
      VK_STRUCTURE_TYPE_IMAGE_DRM_FORMAT_MODIFIER_LIST_CREATE_INFO_EXT};
  modifierList.drmFormatModifierCount =
      static_cast<uint32_t>(compatible.size());
  modifierList.pDrmFormatModifiers = compatible.data();
  VkExternalMemoryImageCreateInfo externalImage{
      VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO};
  externalImage.pNext = &modifierList;
  externalImage.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
  VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  info.pNext = &externalImage;
  info.imageType = VK_IMAGE_TYPE_2D;
  info.format = format;
  info.extent = {w, h, 1};
  info.mipLevels = info.arrayLayers = 1;
  info.samples = VK_SAMPLE_COUNT_1_BIT;
  info.tiling = VK_IMAGE_TILING_DRM_FORMAT_MODIFIER_EXT;
  info.usage = usage;
  check(vkCreateImage(device, &info, nullptr, &result->image));
  const auto getModifier =
      reinterpret_cast<PFN_vkGetImageDrmFormatModifierPropertiesEXT>(
          vkGetDeviceProcAddr(device,
                              "vkGetImageDrmFormatModifierPropertiesEXT"));
  VkImageDrmFormatModifierPropertiesEXT selected{
      VK_STRUCTURE_TYPE_IMAGE_DRM_FORMAT_MODIFIER_PROPERTIES_EXT};
  check(getModifier(device, result->image, &selected));
  result->modifier = selected.drmFormatModifier;
  VkMemoryRequirements requirements;
  vkGetImageMemoryRequirements(device, result->image, &requirements);
  VkMemoryDedicatedAllocateInfo dedicated{
      VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
  dedicated.image = result->image;
  VkExportMemoryAllocateInfo exportMemory{
      VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO};
  exportMemory.pNext = &dedicated;
  exportMemory.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
  VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  allocation.pNext = &exportMemory;
  allocation.allocationSize = requirements.size;
  allocation.memoryTypeIndex = memoryType(requirements.memoryTypeBits,
                                          VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
  check(vkAllocateMemory(device, &allocation, nullptr, &result->memory));
  check(vkBindImageMemory(device, result->image, result->memory, 0));
  VkImageSubresource plane{VK_IMAGE_ASPECT_MEMORY_PLANE_0_BIT_EXT, 0, 0};
  VkSubresourceLayout layout;
  vkGetImageSubresourceLayout(device, result->image, &plane, &layout);
  // The existing ABI describes one plane at offset zero. Never silently
  // truncate a layout requiring a larger or multi-plane descriptor.
  if (layout.offset != 0 || layout.rowPitch < uint64_t(w) * 4 ||
      layout.rowPitch > std::numeric_limits<uint32_t>::max() ||
      requirements.size < layout.rowPitch * h)
    return {};
  result->rowPitch = static_cast<uint32_t>(layout.rowPitch);
  result->allocationBytes = requirements.size;
  return result;
}

void VulkanBackend::Impl::recordDmaBufImage(VkCommandBuffer command,
                                            Buffer &source) {
  auto &target = *source.dmaBufImage;
  VkBufferMemoryBarrier2 bufferReady{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  bufferReady.buffer = source.handle;
  bufferReady.size = VK_WHOLE_SIZE;
  bufferReady.srcQueueFamilyIndex = bufferReady.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  bufferReady.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  bufferReady.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
  bufferReady.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  bufferReady.dstAccessMask = VK_ACCESS_2_TRANSFER_READ_BIT;
  VkImageMemoryBarrier2 imageReady{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  imageReady.image = target.image;
  imageReady.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  imageReady.oldLayout = target.externalOwner ? VK_IMAGE_LAYOUT_GENERAL
                                              : VK_IMAGE_LAYOUT_UNDEFINED;
  imageReady.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  imageReady.srcQueueFamilyIndex =
      target.externalOwner ? VK_QUEUE_FAMILY_EXTERNAL : VK_QUEUE_FAMILY_IGNORED;
  imageReady.dstQueueFamilyIndex =
      target.externalOwner ? family : VK_QUEUE_FAMILY_IGNORED;
  imageReady.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  imageReady.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &bufferReady;
  dependency.imageMemoryBarrierCount = 1;
  dependency.pImageMemoryBarriers = &imageReady;
  vkCmdPipelineBarrier2(command, &dependency);
  VkBufferImageCopy copy{};
  copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  copy.imageExtent = {outputWidth, outputHeight, 1};
  vkCmdCopyBufferToImage(command, source.handle, target.image,
                         VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
  imageReady.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
  imageReady.newLayout = VK_IMAGE_LAYOUT_GENERAL;
  imageReady.srcQueueFamilyIndex = family;
  imageReady.dstQueueFamilyIndex = VK_QUEUE_FAMILY_EXTERNAL;
  imageReady.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  imageReady.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  imageReady.dstStageMask = VK_PIPELINE_STAGE_2_NONE;
  imageReady.dstAccessMask = VK_ACCESS_2_NONE;
  dependency.bufferMemoryBarrierCount = 0;
  vkCmdPipelineBarrier2(command, &dependency);
  target.externalOwner = true;
}
} // namespace ovr
