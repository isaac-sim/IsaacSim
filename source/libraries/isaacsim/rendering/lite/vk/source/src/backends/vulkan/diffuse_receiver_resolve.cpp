// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "diffuse_receiver_resolve.h"
#include "diffuse_receiver_resolve_comp.h"
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Diffuse resolve Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer command, VkPipelineStageFlags2 from,
             VkAccessFlags2 source, VkPipelineStageFlags2 to,
             VkAccessFlags2 target) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = from;
  memory.srcAccessMask = source;
  memory.dstStageMask = to;
  memory.dstAccessMask = target;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;
  info.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(command, &info);
}
} // namespace
DiffuseReceiverResolve::DiffuseReceiverResolve(VkPhysicalDevice physical,
                                               VkDevice device,
                                               VkPipelineLayout layout,
                                               uint32_t stride,
                                               uint32_t frameCount)
    : physical_(physical), device_(device), layout_(layout), slots_(frameCount),
      stride_(stride) {
  if (stride != 2 && stride != 4)
    throw std::invalid_argument("Diffuse resolve stride must be 2 or 4");
  const char *profile = std::getenv("OVR_PROFILE_DIFFUSE_GI");
  profile_ = profile && !std::strcmp(profile, "1");
  try {
    for (uint32_t i = 0; i < 2; ++i) {
      const VkFormat format =
          i ? VK_FORMAT_R32G32B32A32_UINT : VK_FORMAT_R32G32B32A32_SFLOAT;
      VkFormatProperties properties{};
      vkGetPhysicalDeviceFormatProperties(physical_, format, &properties);
      const VkFormatFeatureFlags needed =
          VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT |
          VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
          (i ? 0 : VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT);
      if ((properties.optimalTilingFeatures & needed) != needed)
        throw std::runtime_error("Diffuse resolve image format unsupported");
      VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
      sampler.magFilter = sampler.minFilter =
          i ? VK_FILTER_NEAREST : VK_FILTER_LINEAR;
      sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
      sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
          VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
      check(vkCreateSampler(device_, &sampler, nullptr, &samplers_[i]));
    }
    output_ = allocate(16, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                               VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    for (auto &slot : slots_) {
      slot.camera = allocate(112, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
      if (profile_)
        slot.snapshot = allocate(16, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
    }
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = sizeof(diffuse_receiver_resolve_comp_spv);
    shader.pCode = diffuse_receiver_resolve_comp_spv;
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
DiffuseReceiverResolve::~DiffuseReceiverResolve() { destroy(); }
DiffuseReceiverResolve::Buffer
DiffuseReceiverResolve::allocate(VkDeviceSize bytes, VkBufferUsageFlags usage,
                                 bool mapped) {
  Buffer buffer;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &buffer.handle));
    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(device_, buffer.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    const auto wanted =
        mapped ? VkMemoryPropertyFlags(VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                       VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)
               : VkMemoryPropertyFlags(VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    uint32_t type = memory.memoryTypeCount;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((requirements.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags & wanted) == wanted) {
        type = i;
        break;
      }
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No diffuse resolve memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &buffer.memory));
    check(vkBindBufferMemory(device_, buffer.handle, buffer.memory, 0));
    if (mapped)
      check(vkMapMemory(device_, buffer.memory, 0, bytes, 0, &buffer.mapped));
  } catch (...) {
    release(buffer);
    throw;
  }
  return buffer;
}
void DiffuseReceiverResolve::release(Buffer &buffer) {
  if (buffer.mapped)
    vkUnmapMemory(device_, buffer.memory);
  if (buffer.handle)
    vkDestroyBuffer(device_, buffer.handle, nullptr);
  if (buffer.memory)
    vkFreeMemory(device_, buffer.memory, nullptr);
  buffer = {};
}
void DiffuseReceiverResolve::destroy() {
  for (auto &slot : slots_) {
    release(slot.camera);
    release(slot.snapshot);
  }
  release(output_);
  for (auto &image : images_)
    release(image);
  for (auto sampler : samplers_)
    if (sampler)
      vkDestroySampler(device_, sampler, nullptr);
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
}
void DiffuseReceiverResolve::prepare(uint32_t slot, VkDescriptorSet lighting,
                                     uint32_t width, uint32_t height,
                                     const std::array<float, 16> &camera,
                                     uint32_t vertices, bool split,
                                     bool active) {
  const uint32_t reducedWidth = (width + stride_ - 1) / stride_,
                 reducedHeight = (height + stride_ - 1) / stride_;
  if (reducedWidth != width_ || reducedHeight != height_) {
    // Extent changes enter through renderer.resize(), which retires all frames.
    std::array<Image, 2> next{};
    try {
      for (uint32_t i = 0; i < 2; ++i)
        next[i] = allocateImage(i ? VK_FORMAT_R32G32B32A32_UINT
                                  : VK_FORMAT_R32G32B32A32_SFLOAT,
                                reducedWidth, reducedHeight);
    } catch (...) {
      for (auto &image : next)
        release(image);
      throw;
    }
    for (auto &image : images_)
      release(image);
    images_ = next;
    imagesReady_ = false;
    width_ = reducedWidth;
    height_ = reducedHeight;
  }
  const uint32_t extent[]{width, height, stride_, uint32_t(active)},
      geometry[]{vertices, uint32_t(split), width_, height_};
  auto *mapped = static_cast<char *>(slots_.at(slot).camera.mapped);
  std::memcpy(mapped, extent, 16);
  std::memcpy(mapped + 16, camera.data(), 64);
  std::memcpy(mapped + 80, geometry, 16);
  std::array<float, 4> edge{};
  for (uint32_t axis = 0; axis < 2; ++axis) {
    const float last = float(geometry[axis + 2] - 1) * stride_ + stride_ / 2;
    const float previous = last - stride_;
    const float actual = std::min(last, float(extent[axis] - 1));
    edge[axis] = 1.f / (actual - previous) - 1.f / stride_;
    edge[axis + 2] = previous;
  }
  std::memcpy(mapped + 96, edge.data(), 16);
  VkDescriptorBufferInfo buffers[]{{output_.handle, 0, 16},
                                   {slots_[slot].camera.handle, 0, 112}};
  VkWriteDescriptorSet writes[2]{};
  for (uint32_t i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = lighting;
    writes[i].dstBinding = 26 + i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                 : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);
  VkDescriptorImageInfo images[2]{};
  VkWriteDescriptorSet imageWrites[4]{};
  for (uint32_t i = 0; i < 4; ++i) {
    const uint32_t image = i % 2;
    images[image] = {samplers_[image], images_[image].view,
                     VK_IMAGE_LAYOUT_GENERAL};
    imageWrites[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    imageWrites[i].dstSet = lighting;
    imageWrites[i].dstBinding = 28 + i;
    imageWrites[i].descriptorCount = 1;
    imageWrites[i].descriptorType =
        i < 2 ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
              : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    imageWrites[i].pImageInfo = &images[image];
  }
  vkUpdateDescriptorSets(device_, 4, imageWrites, 0, nullptr);
}
DiffuseReceiverResolve::Image
DiffuseReceiverResolve::allocateImage(VkFormat format, uint32_t width,
                                      uint32_t height) {
  Image image;
  try {
    VkImageCreateInfo create{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    create.imageType = VK_IMAGE_TYPE_2D;
    create.format = format;
    create.extent = {width, height, 1};
    create.mipLevels = create.arrayLayers = 1;
    create.samples = VK_SAMPLE_COUNT_1_BIT;
    create.tiling = VK_IMAGE_TILING_OPTIMAL;
    create.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    check(vkCreateImage(device_, &create, nullptr, &image.handle));
    VkMemoryRequirements requirements{};
    vkGetImageMemoryRequirements(device_, image.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    uint32_t type = memory.memoryTypeCount;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((requirements.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags &
           VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
        type = i;
        break;
      }
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No diffuse resolve image memory");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &image.memory));
    check(vkBindImageMemory(device_, image.handle, image.memory, 0));
    VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    view.image = image.handle;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = format;
    view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    check(vkCreateImageView(device_, &view, nullptr, &image.view));
  } catch (...) {
    release(image);
    throw;
  }
  return image;
}
void DiffuseReceiverResolve::release(Image &image) {
  if (image.view)
    vkDestroyImageView(device_, image.view, nullptr);
  if (image.handle)
    vkDestroyImage(device_, image.handle, nullptr);
  if (image.memory)
    vkFreeMemory(device_, image.memory, nullptr);
  image = {};
}
void DiffuseReceiverResolve::prepareImages(VkCommandBuffer command) {
  if (imagesReady_)
    return;
  std::array<VkImageMemoryBarrier2, 2> barriers{};
  for (uint32_t i = 0; i < 2; ++i) {
    auto &barrier = barriers[i];
    barrier = {VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    barrier.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                           VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                            VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    barrier.image = images_[i].handle;
    barrier.srcQueueFamilyIndex = barrier.dstQueueFamilyIndex =
        VK_QUEUE_FAMILY_IGNORED;
    barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
  }
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.imageMemoryBarrierCount = 2;
  info.pImageMemoryBarriers = barriers.data();
  vkCmdPipelineBarrier2(command, &info);
  imagesReady_ = true;
}
void DiffuseReceiverResolve::record(VkCommandBuffer command,
                                    std::span<const VkDescriptorSet> inputs) {
  constexpr auto all = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                 compute = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  constexpr auto rw = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                      VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier(command, all,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          compute | VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          rw | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
              VK_ACCESS_2_TRANSFER_WRITE_BIT);
  if (profile_) {
    vkCmdFillBuffer(command, output_.handle, 0, 16, 0);
    barrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
            VK_ACCESS_2_TRANSFER_WRITE_BIT, compute, rw);
  }
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0,
                          uint32_t(inputs.size()), inputs.data(), 0, nullptr);
  vkCmdDispatch(command, (width_ + 7) / 8, (height_ + 7) / 8, 1);
  barrier(command, compute, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          rw | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
void DiffuseReceiverResolve::capture(VkCommandBuffer command, uint32_t slot) {
  if (!profile_)
    return;
  barrier(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_TRANSFER_READ_BIT);
  VkBufferCopy copy{0, 0, 16};
  vkCmdCopyBuffer(command, output_.handle, slots_.at(slot).snapshot.handle, 1,
                  &copy);
  barrier(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT,
          VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT,
          VK_ACCESS_2_HOST_READ_BIT);
}
std::array<uint32_t, 4>
DiffuseReceiverResolve::statistics(uint32_t slot) const {
  if (!profile_)
    throw std::invalid_argument(
        "Diffuse resolve readback requires OVR_PROFILE_DIFFUSE_GI=1");
  std::array<uint32_t, 4> result;
  std::memcpy(result.data(), slots_.at(slot).snapshot.mapped, 16);
  return result;
}
} // namespace ovr::detail
