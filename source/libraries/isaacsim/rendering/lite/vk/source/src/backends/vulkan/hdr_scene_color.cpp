// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "hdr_scene_color.h"
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("HDR scene color Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer command, VkImage image, VkImageLayout oldLayout,
             VkImageLayout newLayout, VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
             VkAccessFlags2 destinationAccess) {
  VkImageMemoryBarrier2 imageBarrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  imageBarrier.image = image;
  imageBarrier.oldLayout = oldLayout;
  imageBarrier.newLayout = newLayout;
  imageBarrier.srcStageMask = source;
  imageBarrier.srcAccessMask = sourceAccess;
  imageBarrier.dstStageMask = destination;
  imageBarrier.dstAccessMask = destinationAccess;
  imageBarrier.srcQueueFamilyIndex = imageBarrier.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  imageBarrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount = 1;
  dependency.pImageMemoryBarriers = &imageBarrier;
  vkCmdPipelineBarrier2(command, &dependency);
}
float fromHalf(uint16_t value) {
  const unsigned exponent = (value >> 10) & 31, mantissa = value & 1023;
  const float magnitude =
      exponent == 31 ? (mantissa ? std::numeric_limits<float>::quiet_NaN()
                                 : std::numeric_limits<float>::infinity())
                     : std::ldexp(float(exponent ? mantissa + 1024 : mantissa),
                                  exponent ? int(exponent) - 25 : -24);
  return value & 0x8000 ? -magnitude : magnitude;
}
} // namespace
HdrSceneColor::HdrSceneColor(VkPhysicalDevice physical, VkDevice device,
                             VkSampleCountFlagBits samples, bool storage)
    : physical_(physical), device_(device), samples_(samples),
      storage_(storage) {
  VkFormatProperties properties{};
  vkGetPhysicalDeviceFormatProperties(physical_, format, &properties);
  const VkFormatFeatureFlags features =
      VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT |
      VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BLEND_BIT |
      VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
      VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
      (storage_ ? VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT : 0);
  if ((properties.optimalTilingFeatures & features) != features)
    throw std::runtime_error("Linear HDR scene color format unsupported");
  VkImageFormatProperties supported{};
  check(vkGetPhysicalDeviceImageFormatProperties(
      physical_, format, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
      VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT |
          VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
          (storage_ ? VK_IMAGE_USAGE_STORAGE_BIT : 0),
      0, &supported));
  maximumExtent_ = supported.maxExtent;
  if (samples_ != VK_SAMPLE_COUNT_1_BIT) {
    check(vkGetPhysicalDeviceImageFormatProperties(
        physical_, format, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, 0, &supported));
    if (!(supported.sampleCounts & samples_))
      throw std::runtime_error(
          "Linear HDR scene color sample count unsupported");
  }
}
uint32_t HdrSceneColor::memoryType(uint32_t bits,
                                   VkMemoryPropertyFlags flags) const {
  VkPhysicalDeviceMemoryProperties properties{};
  vkGetPhysicalDeviceMemoryProperties(physical_, &properties);
  for (uint32_t i = 0; i < properties.memoryTypeCount; ++i)
    if ((bits & (1u << i)) &&
        (properties.memoryTypes[i].propertyFlags & flags) == flags)
      return i;
  throw std::runtime_error("No HDR scene color memory type");
}
void HdrSceneColor::release(Image &image) {
  if (image.view)
    vkDestroyImageView(device_, image.view, nullptr);
  if (image.handle)
    vkDestroyImage(device_, image.handle, nullptr);
  if (image.memory)
    vkFreeMemory(device_, image.memory, nullptr);
  image = {};
}
HdrSceneColor::Slot::~Slot() {
  owner->release(resolved);
  owner->release(multisample);
}
HdrSceneColor::~HdrSceneColor() = default;
HdrSceneColor::Image HdrSceneColor::allocate(uint32_t width, uint32_t height,
                                             VkSampleCountFlagBits samples,
                                             VkImageUsageFlags usage) {
  Image target;
  try {
    VkImageCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    create.imageType = VK_IMAGE_TYPE_2D;
    create.format = format;
    create.extent = {width, height, 1};
    create.mipLevels = create.arrayLayers = 1;
    create.samples = samples;
    create.tiling = VK_IMAGE_TILING_OPTIMAL;
    create.usage = usage;
    check(vkCreateImage(device_, &create, nullptr, &target.handle));
    VkMemoryRequirements requirements{};
    vkGetImageMemoryRequirements(device_, target.handle, &requirements);
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    target.allocationBytes = requirements.size;
    allocation.memoryTypeIndex = memoryType(
        requirements.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    check(vkAllocateMemory(device_, &allocation, nullptr, &target.memory));
    check(vkBindImageMemory(device_, target.handle, target.memory, 0));
    VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    view.image = target.handle;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = format;
    view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check(vkCreateImageView(device_, &view, nullptr, &target.view));
    return target;
  } catch (...) {
    release(target);
    throw;
  }
}
void HdrSceneColor::prepare(unsigned index, uint32_t width, uint32_t height) {
  if (!width || !height || width > maximumExtent_.width ||
      height > maximumExtent_.height)
    throw std::invalid_argument("Invalid HDR scene color extent");
  slots_.at(index).acquire(width, height, [&] {
    auto next = std::make_unique<Slot>(this);
    next->resolved = allocate(width, height, VK_SAMPLE_COUNT_1_BIT,
                              VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                  VK_IMAGE_USAGE_SAMPLED_BIT |
                                  VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                  (storage_ ? VK_IMAGE_USAGE_STORAGE_BIT : 0));
    if (samples_ != VK_SAMPLE_COUNT_1_BIT)
      next->multisample = allocate(width, height, samples_,
                                   VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT);
    next->width = width;
    next->height = height;
    return next;
  });
}

VkRenderingAttachmentInfo HdrSceneColor::attachment(unsigned index) const {
  const auto &slot = slots_.at(index).current();
  VkRenderingAttachmentInfo result{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  result.imageView = slot.resolved.view;
  result.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  result.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
  result.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  if (samples_ != VK_SAMPLE_COUNT_1_BIT) {
    result.imageView = slot.multisample.view;
    result.resolveImageView = slot.resolved.view;
    result.resolveImageLayout = result.imageLayout;
    result.resolveMode = VK_RESOLVE_MODE_AVERAGE_BIT;
    result.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
  }
  return result;
}
void HdrSceneColor::begin(VkCommandBuffer command, unsigned index) {
  auto &slot = slots_.at(index).current();
  barrier(command, slot.resolved.handle,
          slot.initialized ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
                           : VK_IMAGE_LAYOUT_UNDEFINED,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          slot.initialized ? VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT
                           : VK_PIPELINE_STAGE_2_NONE,
          slot.initialized
              ? VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT
              : 0,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
  if (slot.multisample.handle)
    barrier(command, slot.multisample.handle, VK_IMAGE_LAYOUT_UNDEFINED,
            VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_PIPELINE_STAGE_2_NONE,
            0, VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
}
void HdrSceneColor::ready(VkCommandBuffer command, unsigned index) {
  auto &slot = slots_.at(index).current();
  barrier(command, slot.resolved.handle,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  slot.initialized = true;
}
void HdrSceneColor::resume(VkCommandBuffer command, unsigned index) {
  barrier(command, slots_.at(index).current().resolved.handle,
          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
}
std::vector<std::array<float, 4>>
HdrSceneColor::read(unsigned index, VkQueue queue, VkCommandPool pool, VkImage composed) {
  const auto &slot = slots_.at(index).current();
  if (!slot.initialized)
    throw std::invalid_argument("Frame has no linear HDR color");
  const auto image=composed?composed:slot.resolved.handle;
  const size_t pixels = size_t(slot.width) * slot.height;
  std::vector<std::array<float, 4>> result(pixels);
  struct Transfer {
    VkDevice device;
    VkCommandPool pool;
    VkBuffer buffer{};
    VkDeviceMemory memory{};
    VkCommandBuffer command{};
    VkFence fence{};
    void *mapped{};
    ~Transfer() {
      if (mapped)
        vkUnmapMemory(device, memory);
      if (fence)
        vkDestroyFence(device, fence, nullptr);
      if (command)
        vkFreeCommandBuffers(device, pool, 1, &command);
      if (buffer)
        vkDestroyBuffer(device, buffer, nullptr);
      if (memory)
        vkFreeMemory(device, memory, nullptr);
    }
  } transfer{device_, pool};
  VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
  buffer.size = VkDeviceSize(pixels) * 8;
  buffer.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
  check(vkCreateBuffer(device_, &buffer, nullptr, &transfer.buffer));
  VkMemoryRequirements requirements{};
  vkGetBufferMemoryRequirements(device_, transfer.buffer, &requirements);
  VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  allocation.allocationSize = requirements.size;
  allocation.memoryTypeIndex = memoryType(
      requirements.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                       VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
  check(vkAllocateMemory(device_, &allocation, nullptr, &transfer.memory));
  check(vkBindBufferMemory(device_, transfer.buffer, transfer.memory, 0));
  check(vkMapMemory(device_, transfer.memory, 0, VK_WHOLE_SIZE, 0,
                    &transfer.mapped));
  VkCommandBufferAllocateInfo command{
      VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
  command.commandPool = pool;
  command.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  command.commandBufferCount = 1;
  check(vkAllocateCommandBuffers(device_, &command, &transfer.command));
  VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
  begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check(vkBeginCommandBuffer(transfer.command, &begin));
  barrier(transfer.command, image,
          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
  VkBufferImageCopy copy{};
  copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  copy.imageExtent = {slot.width, slot.height, 1};
  vkCmdCopyImageToBuffer(transfer.command, image,
                         VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, transfer.buffer,
                         1, &copy);
  barrier(transfer.command, image,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  VkMemoryBarrier2 host{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  host.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
  host.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
  host.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
  host.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &host;
  vkCmdPipelineBarrier2(transfer.command, &dependency);
  check(vkEndCommandBuffer(transfer.command));
  VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
  check(vkCreateFence(device_, &fence, nullptr, &transfer.fence));
  VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
  submit.commandBufferCount = 1;
  submit.pCommandBuffers = &transfer.command;
  auto status = vkQueueSubmit(queue, 1, &submit, transfer.fence);
  if (status == VK_SUCCESS)
    status = vkWaitForFences(device_, 1, &transfer.fence, VK_TRUE, UINT64_MAX);
  if (status != VK_SUCCESS) {
    vkDeviceWaitIdle(device_);
    check(status);
  }
  const auto *half = static_cast<const uint16_t *>(transfer.mapped);
  for (size_t i = 0; i < pixels; ++i)
    for (unsigned channel = 0; channel < 4; ++channel)
      result[i][channel] = fromHalf(half[i * 4 + channel]);
  return result;
}
} // namespace ovr::detail
