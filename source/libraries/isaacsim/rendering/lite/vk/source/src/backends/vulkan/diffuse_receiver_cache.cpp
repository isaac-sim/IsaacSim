// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "diffuse_receiver_cache.h"
#include "diffuse_receiver_update_comp.h"
#include "diffuse_receiver_update_pages_comp.h"
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
constexpr VkDeviceSize headerBytes = 144, queueBytes = 4096 + 65536,
                       patchBytes = 192;
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Diffuse receiver Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer command, VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
             VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = destination;
  memory.dstAccessMask = destinationAccess;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;
  info.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &info);
}
} // namespace
DiffuseReceiverCache::DiffuseReceiverCache(VkPhysicalDevice physical,
                                           VkDevice device,
                                           VkPipelineLayout layout,
                                           DiffuseReceiverOptions options,
                                           uint32_t frameCount)
    : physical_(physical), device_(device), layout_(layout), options_(options) {
  if (options.entries < 256 || options.entries > 1048576 ||
      (options.entries & (options.entries - 1)) || !options.patchesPerFrame ||
      options.patchesPerFrame > 1024 || !std::isfinite(options.patchSize) ||
      options.patchSize <= 0 ||
      (options.resolveStride != 1 && options.resolveStride != 2 &&
       options.resolveStride != 4) ||
      (options.pageLookup &&
       options.resolveStride != 1))
    throw std::invalid_argument(
        "Diffuse receiver cache requires power-of-two capacity "
        "256..1048576, budget 1..1024, finite positive patch size "
        "and resolve stride 1, 2 or 4");
  const char *profile = std::getenv("OVR_PROFILE_DIFFUSE_GI");
  profile_ = profile && !std::strcmp(profile, "1");
  bytes_ =
      headerBytes + queueBytes + VkDeviceSize(options.entries) * patchBytes;
  try {
    cache_ = allocate(bytes_, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                  VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                                  VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                                  VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    if (options.pageLookup)
      pages_ = allocate(64 + VkDeviceSize(options.entries) * 168,
                        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                            VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                            VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                            VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    createAtlas();
    if (profile_) {
      snapshots_.resize(frameCount);
      for (auto &buffer : snapshots_)
        buffer = allocate(headerBytes + (options.pageLookup ? 32 : 0),
                          VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
    }
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = options.pageLookup
                          ? sizeof(diffuse_receiver_update_pages_comp_spv)
                          : sizeof(diffuse_receiver_update_comp_spv);
    shader.pCode = options.pageLookup ? diffuse_receiver_update_pages_comp_spv
                                      : diffuse_receiver_update_comp_spv;
    VkShaderModule module{};
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout_;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    const uint32_t enabled = profile_;
    const VkSpecializationMapEntry entry{51, 0, sizeof(enabled)};
    const VkSpecializationInfo specialization{1, &entry, sizeof(enabled),
                                              &enabled};
    create.stage.pSpecializationInfo = &specialization;
    const auto result = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1,
                                                 &create, nullptr, &pipeline_);
    vkDestroyShaderModule(device_, module, nullptr);
    check(result);
  } catch (...) {
    destroy();
    throw;
  }
}
DiffuseReceiverCache::~DiffuseReceiverCache() { destroy(); }
DiffuseReceiverCache::Buffer
DiffuseReceiverCache::allocate(VkDeviceSize bytes, VkBufferUsageFlags usage,
                               bool mapped) {
  VkPhysicalDeviceProperties properties{};
  vkGetPhysicalDeviceProperties(physical_, &properties);
  if (bytes > properties.limits.maxStorageBufferRange)
    throw std::runtime_error(
        "Diffuse receiver cache exceeds device storage range");
  Buffer result;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &result.handle));
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    const VkMemoryPropertyFlags flags =
        mapped ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                     VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
               : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((requirements.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags & flags) == flags) {
        type = i;
        break;
      }
    if (type == UINT32_MAX)
      throw std::runtime_error("No diffuse receiver memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    if (mapped)
      check(vkMapMemory(device_, result.memory, 0, bytes, 0, &result.mapped));
  } catch (...) {
    release(result);
    throw;
  }
  return result;
}
void DiffuseReceiverCache::release(Buffer &buffer) {
  if (buffer.mapped)
    vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle)
    vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)
    vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void DiffuseReceiverCache::createAtlas() {
  constexpr auto format = VK_FORMAT_R16G16B16A16_SFLOAT;
  VkFormatProperties properties{};
  vkGetPhysicalDeviceFormatProperties(physical_, format, &properties);
  constexpr VkFormatFeatureFlags required =
      VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT |
      VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
      VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
  if ((properties.optimalTilingFeatures & required) != required)
    throw std::runtime_error(
        "Diffuse receiver atlas requires filtered RGBA16F storage");
  columns_ = 1;
  while (uint64_t(columns_) * columns_ < options_.entries)
    columns_ *= 2;
  // 10x10 pages: an 8x8 irradiance map (diffuse_irradiance.glsl) with a mirrored border.
  atlasWidth_ = columns_ * 10;
  atlasHeight_ = (options_.entries / columns_) * 10;
  VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
  image.imageType = VK_IMAGE_TYPE_2D;
  image.format = format;
  image.extent = {atlasWidth_, atlasHeight_, 1};
  image.mipLevels = image.arrayLayers = 1;
  image.samples = VK_SAMPLE_COUNT_1_BIT;
  image.tiling = VK_IMAGE_TILING_OPTIMAL;
  image.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
  check(vkCreateImage(device_, &image, nullptr, &atlas_));
  VkMemoryRequirements requirements{};
  vkGetImageMemoryRequirements(device_, atlas_, &requirements);
  VkPhysicalDeviceMemoryProperties memory{};
  vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
  uint32_t type = UINT32_MAX;
  for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
    if ((requirements.memoryTypeBits & (1u << i)) &&
        (memory.memoryTypes[i].propertyFlags &
         VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
      type = i;
      break;
    }
  if (type == UINT32_MAX)
    throw std::runtime_error("No diffuse receiver atlas memory type");
  VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
  allocation.allocationSize = requirements.size;
  allocation.memoryTypeIndex = type;
  check(vkAllocateMemory(device_, &allocation, nullptr, &atlasMemory_));
  check(vkBindImageMemory(device_, atlas_, atlasMemory_, 0));
  VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
  view.image = atlas_;
  view.viewType = VK_IMAGE_VIEW_TYPE_2D;
  view.format = format;
  view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  check(vkCreateImageView(device_, &view, nullptr, &atlasView_));
  VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
  sampler.magFilter = sampler.minFilter = VK_FILTER_LINEAR;
  sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
      VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
  check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
}
void DiffuseReceiverCache::destroy() {
  for (auto &buffer : snapshots_)
    release(buffer);
  release(cache_);
  release(pages_);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (atlasView_)
    vkDestroyImageView(device_, atlasView_, nullptr);
  if (atlas_)
    vkDestroyImage(device_, atlas_, nullptr);
  if (atlasMemory_)
    vkFreeMemory(device_, atlasMemory_, nullptr);
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
}
void DiffuseReceiverCache::bind(VkDescriptorSet lighting) {
  VkDescriptorBufferInfo info{cache_.handle, 0, bytes_};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = lighting;
  write.dstBinding = 23;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &info;
  vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  VkDescriptorImageInfo image{sampler_, atlasView_, VK_IMAGE_LAYOUT_GENERAL};
  VkWriteDescriptorSet images[2]{};
  for (uint32_t i = 0; i < 2; ++i) {
    images[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    images[i].dstSet = lighting;
    images[i].dstBinding = 24 + i;
    images[i].descriptorCount = 1;
    images[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                                 : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    images[i].pImageInfo = &image;
  }
  vkUpdateDescriptorSets(device_, 2, images, 0, nullptr);
  if (options_.pageLookup) {
    info = {pages_.handle, 0, VK_WHOLE_SIZE};
    write.dstBinding = 35;
    vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  }
}
void DiffuseReceiverCache::record(VkCommandBuffer command,
                                  std::span<const VkDescriptorSet> inputs,
                                  bool currentDependencies) {
  constexpr auto all = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  constexpr auto compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  constexpr auto rw = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier(command, all,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          reset_ ? VK_PIPELINE_STAGE_2_TRANSFER_BIT : compute,
          reset_ ? VK_ACCESS_2_TRANSFER_WRITE_BIT : rw);
  if (reset_) {
    vkCmdFillBuffer(command, cache_.handle, 32, bytes_ - 32, 0);
    const uint32_t config[]{options_.entries, options_.patchesPerFrame, 0, 0};
    const float params[]{options_.patchSize, 1.f / atlasWidth_,
                         1.f / atlasHeight_, float(columns_)};
    vkCmdUpdateBuffer(command, cache_.handle, 0, sizeof(config), config);
    vkCmdUpdateBuffer(command, cache_.handle, 16, sizeof(params), params);
    if (options_.pageLookup) {
      // The header update writes the first 16 bytes; keep reset writes disjoint.
      vkCmdFillBuffer(command, pages_.handle, 16, VK_WHOLE_SIZE, 0);
      const uint32_t header[]{options_.entries, options_.entries,
                              options_.entries, 0};
      vkCmdUpdateBuffer(command, pages_.handle, 0, sizeof(header), header);
    }
    barrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
            VK_ACCESS_2_TRANSFER_WRITE_BIT, compute, rw);
  }
  VkImageMemoryBarrier2 image{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  image.srcStageMask = all;
  image.srcAccessMask =
      VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
  image.dstStageMask = compute;
  image.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  image.oldLayout =
      reset_ ? VK_IMAGE_LAYOUT_UNDEFINED : VK_IMAGE_LAYOUT_GENERAL;
  image.newLayout = VK_IMAGE_LAYOUT_GENERAL;
  image.image = atlas_;
  image.srcQueueFamilyIndex = image.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  image.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkDependencyInfo imageInfo{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  imageInfo.imageMemoryBarrierCount = 1;
  imageInfo.pImageMemoryBarriers = &image;
  vkCmdPipelineBarrier2(command, &imageInfo);
  // Covers both the retained cache and field/dependency writes in this frame.
  barrier(command, all, VK_ACCESS_2_MEMORY_WRITE_BIT, compute, rw);
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0,
                          uint32_t(inputs.size()), inputs.data(), 0, nullptr);
  uint32_t push[]{0, options_.patchesPerFrame, uint32_t(currentDependencies),
                  0};
  const auto dispatch = [&](uint32_t phase, uint32_t groups) {
    push[0] = phase;
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                       sizeof(push), push);
    vkCmdDispatch(command, groups, 1, 1);
    barrier(command, compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            compute | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
            rw | VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
  };
  if (options_.pageLookup && reset_)
    dispatch(6, options_.entries / 64);
  dispatch(0, 1);
  if (options_.pageLookup) {
    push[0] = 5;
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                       sizeof(push), push);
    vkCmdDispatchIndirect(command, pages_.handle, 32);
    barrier(command, compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, compute,
            rw);
  }
  const auto indirect = [&](uint32_t phase, VkDeviceSize offset) {
    push[0] = phase;
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                       sizeof(push), push);
    vkCmdDispatchIndirect(command, cache_.handle, offset);
    barrier(command, compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            compute | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
            rw | VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
  };
  indirect(1, 128);
  dispatch(2, 1);
  indirect(3, 128);
  push[0] = 4;
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 80,
                     sizeof(push), push);
  vkCmdDispatchIndirect(command, cache_.handle, 32);
  barrier(command, compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          rw | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
void DiffuseReceiverCache::prepareImage(VkCommandBuffer command) {
  if (imageReady_)
    return;
  // Even a disabled first frame binds a pipeline with this sampler. Establish
  // its declared layout without scheduling GI evaluation or reading requests.
  VkImageMemoryBarrier2 image{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  image.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                       VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  image.dstAccessMask = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
                        VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  image.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
  image.newLayout = VK_IMAGE_LAYOUT_GENERAL;
  image.srcQueueFamilyIndex = image.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  image.image = atlas_;
  image.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.imageMemoryBarrierCount = 1;
  info.pImageMemoryBarriers = &image;
  vkCmdPipelineBarrier2(command, &info);
  imageReady_ =
      true; // Ordered on the renderer queue; a failed submit poisons it.
}
void DiffuseReceiverCache::capture(VkCommandBuffer command, uint32_t slot) {
  if (!profile_)
    return;
  barrier(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_TRANSFER_READ_BIT);
  VkBufferCopy copy{0, 0, headerBytes};
  vkCmdCopyBuffer(command, cache_.handle, snapshots_.at(slot).handle, 1, &copy);
  if (options_.pageLookup) {
    const VkBufferCopy pageCopy{0, headerBytes, 32};
    vkCmdCopyBuffer(command, pages_.handle, snapshots_.at(slot).handle, 1,
                    &pageCopy);
  }
  barrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT,
          VK_ACCESS_2_HOST_READ_BIT);
}
DiffuseReceiverCache::Statistics
DiffuseReceiverCache::statistics(uint32_t slot) const {
  if (!profile_)
    throw std::invalid_argument(
        "Receiver readback requires OVR_PROFILE_DIFFUSE_GI=1");
  Statistics result{};
  const auto *data = static_cast<const std::byte *>(snapshots_.at(slot).mapped);
  std::memcpy(result.config.data(), data, 16);
  std::memcpy(result.dispatch.data(), data + 32, 16);
  std::memcpy(result.work.data(), data + 48, 16);
  std::memcpy(result.demand.data(), data + 64, 16);
  std::memcpy(result.health.data(), data + 80, 16);
  std::memcpy(result.field.data(), data + 112, 16);
  std::memcpy(result.maintenance.data(), data + 128, 16);
  if (options_.pageLookup) {
    std::memcpy(result.pages.data(), data + headerBytes, 16);
    std::memcpy(result.pageAddress.data(), data + headerBytes + 16, 16);
  }
  return result;
}
} // namespace ovr::detail
