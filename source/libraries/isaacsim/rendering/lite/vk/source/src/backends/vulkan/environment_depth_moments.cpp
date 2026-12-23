// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "environment_depth_moments.h"
#include "environment_depth_moments_comp.h"
#include <algorithm>
#include <bit>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
constexpr VkFormat format = VK_FORMAT_R32G32B32A32_SFLOAT;
// Base moment images are at most 128 square, so four byte coordinates
// hold an exclusive rectangle. Batch layers within Vulkan's 128-byte
// minimum push constant limit.
struct MomentDispatch {
  uint32_t mip, firstLayer, layerCount;
  uint32_t rectangles[24];
};
static_assert(sizeof(MomentDispatch) <= 128);
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Environment depth moments Vulkan error " +
                             std::to_string(result));
}
} // namespace
EnvironmentDepthMoments::EnvironmentDepthMoments(VkPhysicalDevice physical,
                                                 VkDevice device)
    : physical_(physical), device_(device) {
  VkFormatProperties properties{};
  vkGetPhysicalDeviceFormatProperties(physical_, format, &properties);
  const VkFormatFeatureFlags required =
      VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT;
  if ((properties.optimalTilingFeatures & required) != required)
    throw std::runtime_error(
        "Filterable RGBA32F environment depth moments are unavailable");
  VkShaderModule module{};
  try {
    const VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr}};
    VkDescriptorSetLayoutCreateInfo dl{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount = 3;
    dl.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &dl, nullptr, &descriptors_));
    const VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 9},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 18}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 9;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    for (auto &set : sets_) {
      VkDescriptorSetAllocateInfo allocate{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      allocate.descriptorPool = pool_;
      allocate.descriptorSetCount = 1;
      allocate.pSetLayouts = &descriptors_;
      check(vkAllocateDescriptorSets(device_, &allocate, &set));
    }
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod = 8;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.maxLod = 0;
    check(vkCreateSampler(device_, &sampler, nullptr, &depthSampler_));
    const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0,
                                   sizeof(MomentDispatch)};
    VkPipelineLayoutCreateInfo pl{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &descriptors_;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &pl, nullptr, &layout_));
    VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    sm.codeSize = sizeof(environment_depth_moments_comp_spv);
    sm.pCode = environment_depth_moments_comp_spv;
    check(vkCreateShaderModule(device_, &sm, nullptr, &module));
    VkComputePipelineCreateInfo p{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    p.layout = layout_;
    p.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    p.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    p.stage.module = module;
    p.stage.pName = "main";
    check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &p, nullptr,
                                   &pipeline_));
    vkDestroyShaderModule(device_, module, nullptr);
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    if (pipeline_)
      vkDestroyPipeline(device_, pipeline_, nullptr);
    if (layout_)
      vkDestroyPipelineLayout(device_, layout_, nullptr);
    if (sampler_)
      vkDestroySampler(device_, sampler_, nullptr);
    if (depthSampler_)
      vkDestroySampler(device_, depthSampler_, nullptr);
    if (pool_)
      vkDestroyDescriptorPool(device_, pool_, nullptr);
    if (descriptors_)
      vkDestroyDescriptorSetLayout(device_, descriptors_, nullptr);
    throw;
  }
}
void EnvironmentDepthMoments::releaseImage() {
  if (sampled_)
    vkDestroyImageView(device_, sampled_, nullptr);
  for (auto view : views_)
    if (view)
      vkDestroyImageView(device_, view, nullptr);
  if (image_)
    vkDestroyImage(device_, image_, nullptr);
  if (memory_)
    vkFreeMemory(device_, memory_, nullptr);
  sampled_ = {};
  views_ = {};
  image_ = {};
  memory_ = {};
  side_ = layers_ = levels_ = 0;
  bytes_ = 0;
  initialized_ = false;
}
EnvironmentDepthMoments::~EnvironmentDepthMoments() {
  releaseImage();
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (descriptors_)
    vkDestroyDescriptorSetLayout(device_, descriptors_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (depthSampler_)
    vkDestroySampler(device_, depthSampler_, nullptr);
}
void EnvironmentDepthMoments::prepare(uint32_t side, uint32_t layers,
                                      VkImageView depth,
                                      VkImageLayout depthLayout) {
  if (!side || side > 256 || !std::has_single_bit(side) || !layers || !depth)
    throw std::invalid_argument(
        "Invalid environment moment dimensions or depth view");
  // Three horizontal moment planes retain conditional geometry statistics.
  // A 2x2 base reduction keeps their memory below the original full-resolution
  // four-channel prototype, while preserving coverage and XY moments.
  side = std::max(side / 2, 1u);
  if (side_ != side || layers_ != layers) {
    releaseImage();
    side_ = side;
    layers_ = layers;
    levels_ = std::bit_width(side);
    try {
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      image.imageType = VK_IMAGE_TYPE_2D;
      image.format = format;
      image.extent = {side * 3, side, 1};
      image.mipLevels = levels_;
      image.arrayLayers = layers_;
      image.samples = VK_SAMPLE_COUNT_1_BIT;
      image.tiling = VK_IMAGE_TILING_OPTIMAL;
      image.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
      check(vkCreateImage(device_, &image, nullptr, &image_));
      VkMemoryRequirements requirements{};
      vkGetImageMemoryRequirements(device_, image_, &requirements);
      VkPhysicalDeviceMemoryProperties memory{};
      vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
      uint32_t type = 0;
      for (; type < memory.memoryTypeCount; ++type)
        if ((requirements.memoryTypeBits & (1u << type)) &&
            (memory.memoryTypes[type].propertyFlags &
             VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))
          break;
      if (type == memory.memoryTypeCount)
        throw std::runtime_error("No environment moment image memory");
      VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocate.allocationSize = requirements.size;
      allocate.memoryTypeIndex = type;
      check(vkAllocateMemory(device_, &allocate, nullptr, &memory_));
      check(vkBindImageMemory(device_, image_, memory_, 0));
      bytes_ = requirements.size;
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image = image_;
      view.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
      view.format = format;
      view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, levels_, 0,
                               layers_};
      check(vkCreateImageView(device_, &view, nullptr, &sampled_));
      for (uint32_t level = 0; level < levels_; ++level) {
        view.subresourceRange.baseMipLevel = level;
        view.subresourceRange.levelCount = 1;
        check(vkCreateImageView(device_, &view, nullptr, &views_[level]));
      }
    } catch (...) {
      releaseImage();
      throw;
    }
  }
  for (uint32_t level = 0; level < levels_; ++level) {
    const VkDescriptorImageInfo images[]{
        {depthSampler_, depth, depthLayout},
        {VK_NULL_HANDLE, views_[level], VK_IMAGE_LAYOUT_GENERAL},
        {VK_NULL_HANDLE, views_[level ? level - 1 : 0],
         VK_IMAGE_LAYOUT_GENERAL}};
    VkWriteDescriptorSet writes[3]{};
    for (uint32_t binding = 0; binding < 3; ++binding) {
      writes[binding] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[binding].dstSet = sets_[level];
      writes[binding].dstBinding = binding;
      writes[binding].descriptorCount = 1;
      writes[binding].descriptorType =
          binding ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                  : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      writes[binding].pImageInfo = &images[binding];
    }
    vkUpdateDescriptorSets(device_, 3, writes, 0, nullptr);
  }
}
void EnvironmentDepthMoments::transition(VkCommandBuffer cmd, VkImageLayout old,
                                         VkImageLayout next,
                                         VkPipelineStageFlags2 source,
                                         VkAccessFlags2 sourceAccess,
                                         VkPipelineStageFlags2 destination,
                                         VkAccessFlags2 destinationAccess,
                                         uint32_t first, uint32_t count) {
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  b.image = image_;
  b.oldLayout = old;
  b.newLayout = next;
  b.srcStageMask = source;
  b.srcAccessMask = sourceAccess;
  b.dstStageMask = destination;
  b.dstAccessMask = destinationAccess;
  b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, first,
                        count ? count : levels_, 0, layers_};
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  d.imageMemoryBarrierCount = 1;
  d.pImageMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &d);
}
void EnvironmentDepthMoments::initialize(VkCommandBuffer cmd) {
  transition(cmd, VK_IMAGE_LAYOUT_UNDEFINED,
             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_PIPELINE_STAGE_2_NONE,
             0, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
             VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
void EnvironmentDepthMoments::record(VkCommandBuffer cmd,
                                     std::span<const VkRect2D> changedDepth) {
  transition(cmd,
             initialized_ ? VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL
                          : VK_IMAGE_LAYOUT_UNDEFINED,
             VK_IMAGE_LAYOUT_GENERAL,
             initialized_ ? VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT
                          : VK_PIPELINE_STAGE_2_NONE,
             initialized_
                 ? (VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT)
                 : 0,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  for (uint32_t level = 0; level < levels_; ++level) {
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1,
                            &sets_[level], 0, nullptr);
    const uint32_t side = side_ >> level;
    MomentDispatch push{level, 0, 0, {}};
    if (!initialized_ || changedDepth.size() != layers_ || side <= 8) {
      // Small mips cost at most three workgroups per layer.
      vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                         sizeof(push), &push);
      vkCmdDispatch(cmd, (side * 3 + 7) / 8, (side + 7) / 8, layers_);
    } else {
      const uint32_t stride = 2u << level;
      for (uint32_t first = 0; first < layers_;
           first += std::size(push.rectangles)) {
        push.firstLayer = first;
        push.layerCount =
            std::min<uint32_t>(std::size(push.rectangles), layers_ - first);
        uint32_t width = 0, height = 0;
        for (uint32_t i = 0; i < push.layerCount; ++i) {
          const auto &r = changedDepth[first + i];
          push.rectangles[i] = 0;
          if (!r.extent.width || !r.extent.height)
            continue;
          // Capture scissors lie within the depth image. Round out so every
          // parent that reads a changed child is rewritten at this mip.
          const uint32_t x = uint32_t(r.offset.x) / stride;
          const uint32_t y = uint32_t(r.offset.y) / stride;
          const uint32_t endX =
              (uint32_t(r.offset.x) + r.extent.width + stride - 1) / stride;
          const uint32_t endY =
              (uint32_t(r.offset.y) + r.extent.height + stride - 1) / stride;
          push.rectangles[i] = x | y << 8 | endX << 16 | endY << 24;
          width = std::max(width, endX - x);
          height = std::max(height, endY - y);
        }
        if (!width)
          continue;
        vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                           sizeof(push), &push);
        vkCmdDispatch(cmd, (width + 7) / 8, (height + 7) / 8,
                      3 * push.layerCount);
      }
    }
    transition(cmd, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_GENERAL,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_READ_BIT, level, 1);
  }
  transition(cmd, VK_IMAGE_LAYOUT_GENERAL,
             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
} // namespace ovr::detail
