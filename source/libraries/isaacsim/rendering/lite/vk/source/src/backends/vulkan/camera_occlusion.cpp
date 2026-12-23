// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "camera_occlusion.h"
#include "camera_depth_reduce_comp.h"
#include "camera_depth_reduce_msaa_comp.h"
#include <algorithm>
#include <bit>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r == VK_ERROR_OUT_OF_HOST_MEMORY || r == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      r == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw CameraOcclusion::Unavailable("Camera occlusion unavailable: Vulkan error " +
                                       std::to_string(r));
  if (r != VK_SUCCESS)
    throw std::runtime_error("Camera occlusion Vulkan error " +
                             std::to_string(r));
}
void barrier(VkCommandBuffer cmd, VkImage image, VkImageAspectFlags aspect,
             VkImageLayout oldLayout, VkImageLayout newLayout,
             VkPipelineStageFlags2 src, VkAccessFlags2 srcAccess,
             VkPipelineStageFlags2 dst, VkAccessFlags2 dstAccess,
             uint32_t levels = 1) {
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  b.srcStageMask = src;
  b.srcAccessMask = srcAccess;
  b.dstStageMask = dst;
  b.dstAccessMask = dstAccess;
  b.oldLayout = oldLayout;
  b.newLayout = newLayout;
  b.image = image;
  b.srcQueueFamilyIndex = b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
  b.subresourceRange = {aspect, 0, levels, 0, 1};
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  d.imageMemoryBarrierCount = 1;
  d.pImageMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &d);
}
} // namespace
bool CameraOcclusion::supported(VkPhysicalDevice physical, VkSampleCountFlagBits samples) {
  if (samples != VK_SAMPLE_COUNT_1_BIT && samples != VK_SAMPLE_COUNT_4_BIT)
    return false;
  VkImageFormatProperties properties{};
  const auto supports = [&](VkFormat format, VkImageUsageFlags usage,
                            VkSampleCountFlagBits count) {
    const auto result = vkGetPhysicalDeviceImageFormatProperties(
        physical, format, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
        usage, 0, &properties);
    if (result == VK_ERROR_FORMAT_NOT_SUPPORTED) return false;
    check(result);
    return (properties.sampleCounts & count) != 0;
  };
  return supports(VK_FORMAT_D32_SFLOAT,
                  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                  samples) &&
         supports(VK_FORMAT_R32G32B32A32_SFLOAT,
                  VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                  VK_SAMPLE_COUNT_1_BIT);
}
CameraOcclusion::CameraOcclusion(VkPhysicalDevice physical, VkDevice device,
                                 VkSampleCountFlagBits samples)
    : physical_(physical), device_(device), samples_(samples) {
  if (samples != VK_SAMPLE_COUNT_1_BIT && samples != VK_SAMPLE_COUNT_4_BIT)
    throw std::invalid_argument("Camera occlusion requires 1x or 4x samples");
  if (!supported(physical, samples))
    throw Unavailable("Camera occlusion depth or hierarchy format unsupported");
  VkShaderModule module{};
  try {
    VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT,
         nullptr}};
    VkDescriptorSetLayoutCreateInfo l{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    l.bindingCount = 2;
    l.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &l, nullptr, &reduceLayout_));
    l.bindingCount = 1;
    check(vkCreateDescriptorSetLayout(device_, &l, nullptr, &cullLayout_));
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 12};
    VkPipelineLayoutCreateInfo pl{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pl.setLayoutCount = 1;
    pl.pSetLayouts = &reduceLayout_;
    pl.pushConstantRangeCount = 1;
    pl.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &pl, nullptr, &pipelineLayout_));
    VkShaderModuleCreateInfo sh{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    sh.codeSize = sizeof(camera_depth_reduce_comp_spv);
    sh.pCode = camera_depth_reduce_comp_spv;
    check(vkCreateShaderModule(device_, &sh, nullptr, &module));
    VkComputePipelineCreateInfo cp{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    cp.layout = pipelineLayout_;
    cp.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    cp.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    cp.stage.module = module;
    cp.stage.pName = "main";
    check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cp, nullptr,
                                   &pipeline_));
    vkDestroyShaderModule(device_, module, nullptr);
    module = {};
    if (samples_ != VK_SAMPLE_COUNT_1_BIT) {
      // Only the first reduction reads multisampled raster depth. Higher
      // levels use the same single-sample min/max hierarchy as the 1x path.
      sh.codeSize = sizeof(camera_depth_reduce_msaa_comp_spv);
      sh.pCode = camera_depth_reduce_msaa_comp_spv;
      check(vkCreateShaderModule(device_, &sh, nullptr, &module));
      cp.stage.module = module;
      check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cp, nullptr,
                                     &multisamplePipeline_));
      vkDestroyShaderModule(device_, module, nullptr);
      module = {};
    }
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod = 32;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    destroy();
    throw;
  }
}
CameraOcclusion::~CameraOcclusion() { destroy(); }
void CameraOcclusion::releaseTargets() {
  releaseImage();
  width_ = height_ = baseWidth_ = baseHeight_ = 0;
  cullSet_ = {};
  for (auto& sets : sets_) sets.clear();
}
void CameraOcclusion::releaseImage() {
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  pool_ = {};
  for (auto v : mips_)
    vkDestroyImageView(device_, v, nullptr);
  mips_.clear();
  if (depthView_)
    vkDestroyImageView(device_, depthView_, nullptr);
  depthView_ = {};
  if (depthImage_)
    vkDestroyImage(device_, depthImage_, nullptr);
  depthImage_ = {};
  if (depthMemory_)
    vkFreeMemory(device_, depthMemory_, nullptr);
  depthMemory_ = {};
  if (view_)
    vkDestroyImageView(device_, view_, nullptr);
  view_ = {};
  if (image_)
    vkDestroyImage(device_, image_, nullptr);
  image_ = {};
  if (memory_)
    vkFreeMemory(device_, memory_, nullptr);
  memory_ = {};
}
void CameraOcclusion::destroy() {
  releaseImage();
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (multisamplePipeline_)
    vkDestroyPipeline(device_, multisamplePipeline_, nullptr);
  if (pipelineLayout_)
    vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
  if (reduceLayout_)
    vkDestroyDescriptorSetLayout(device_, reduceLayout_, nullptr);
  if (cullLayout_)
    vkDestroyDescriptorSetLayout(device_, cullLayout_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
}
void CameraOcclusion::prepare(unsigned slot, uint32_t width, uint32_t height) {
  if (slot >= sets_.size() || !width || !height)
    throw std::invalid_argument("Invalid camera hierarchy extent/slot");
  if (width != width_ || height != height_ || !pool_) {
    releaseImage();
    width_ = width;
    height_ = height;
    baseWidth_ = std::max(1u, std::bit_ceil(width) / 8);
    baseHeight_ = std::max(1u, std::bit_ceil(height) / 8);
    const uint32_t levels = std::bit_width(std::max(baseWidth_, baseHeight_));
    const auto requireExtent = [&](VkFormat format, VkImageUsageFlags usage,
                                   uint32_t w, uint32_t h, uint32_t mipLevels,
                                   VkSampleCountFlagBits samples) {
      VkImageFormatProperties properties{};
      check(vkGetPhysicalDeviceImageFormatProperties(
          physical_, format, VK_IMAGE_TYPE_2D, VK_IMAGE_TILING_OPTIMAL,
          usage, 0, &properties));
      if (w > properties.maxExtent.width || h > properties.maxExtent.height ||
          mipLevels > properties.maxMipLevels || !(properties.sampleCounts & samples))
        throw Unavailable("Camera occlusion image extent or mip count unsupported");
    };
    requireExtent(VK_FORMAT_D32_SFLOAT,
                  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                  width, height, 1, samples_);
    requireExtent(VK_FORMAT_R32G32B32A32_SFLOAT,
                  VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                  baseWidth_, baseHeight_, levels, VK_SAMPLE_COUNT_1_BIT);
    // A host allocation failure must occur before creating a view whose handle
    // would otherwise be lost if push_back had to grow this vector.
    mips_.reserve(levels);
    VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    ci.imageType = VK_IMAGE_TYPE_2D;
    ci.format = VK_FORMAT_R32G32B32A32_SFLOAT;
    ci.extent = {baseWidth_, baseHeight_, 1};
    ci.mipLevels = levels;
    ci.arrayLayers = 1;
    ci.samples = VK_SAMPLE_COUNT_1_BIT;
    ci.tiling = VK_IMAGE_TILING_OPTIMAL;
    ci.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    check(vkCreateImage(device_, &ci, nullptr, &image_));
    VkMemoryRequirements req;
    vkGetImageMemoryRequirements(device_, image_, &req);
    VkPhysicalDeviceMemoryProperties mem;
    vkGetPhysicalDeviceMemoryProperties(physical_, &mem);
    uint32_t type = UINT32_MAX;
    for (uint32_t i = 0; i < mem.memoryTypeCount; ++i)
      if ((req.memoryTypeBits & (1u << i)) &&
          (mem.memoryTypes[i].propertyFlags &
           VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
        type = i;
        break;
      }
    if (type == UINT32_MAX)
      throw std::runtime_error("No camera hierarchy image memory");
    VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &ai, nullptr, &memory_));
    check(vkBindImageMemory(device_, image_, memory_, 0));
    VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    vi.image = image_;
    vi.viewType = VK_IMAGE_VIEW_TYPE_2D;
    vi.format = ci.format;
    vi.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, levels, 0, 1};
    check(vkCreateImageView(device_, &vi, nullptr, &view_));
    vi.subresourceRange.levelCount = 1;
    for (uint32_t i = 0; i < levels; ++i) {
      VkImageView v{};
      vi.subresourceRange.baseMipLevel = i;
      check(vkCreateImageView(device_, &vi, nullptr, &v));
      mips_.push_back(v);
    }
    ci.format = VK_FORMAT_D32_SFLOAT;
    ci.extent = {width, height, 1};
    ci.mipLevels = 1;
    ci.samples = samples_;
    ci.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT |
               VK_IMAGE_USAGE_SAMPLED_BIT;
    check(vkCreateImage(device_, &ci, nullptr, &depthImage_));
    vkGetImageMemoryRequirements(device_, depthImage_, &req);
    type = UINT32_MAX;
    for (uint32_t i = 0; i < mem.memoryTypeCount; ++i)
      if ((req.memoryTypeBits & (1u << i)) &&
          (mem.memoryTypes[i].propertyFlags &
           VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
        type = i;
        break;
      }
    if (type == UINT32_MAX)
      throw std::runtime_error("No camera occluder depth memory");
    ai.allocationSize = req.size;
    ai.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &ai, nullptr, &depthMemory_));
    check(vkBindImageMemory(device_, depthImage_, depthMemory_, 0));
    vi.image = depthImage_;
    vi.format = ci.format;
    vi.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, 0, 1};
    check(vkCreateImageView(device_, &vi, nullptr, &depthView_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, levels * 3 + 1},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, levels * 3}};
    VkDescriptorPoolCreateInfo pc{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pc.maxSets = levels * 3 + 1;
    pc.poolSizeCount = 2;
    pc.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pc, nullptr, &pool_));
    VkDescriptorSetAllocateInfo sa{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sa.descriptorPool = pool_;
    std::vector<VkDescriptorSetLayout> layouts(levels, reduceLayout_);
    sa.descriptorSetCount = levels;
    sa.pSetLayouts = layouts.data();
    for (auto &sets : sets_) {
      sets.resize(levels);
      check(vkAllocateDescriptorSets(device_, &sa, sets.data()));
    }
    sa.descriptorSetCount = 1;
    sa.pSetLayouts = &cullLayout_;
    check(vkAllocateDescriptorSets(device_, &sa, &cullSet_));
    VkDescriptorImageInfo info{sampler_, view_, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = cullSet_;
    write.dstBinding = 0;
    write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    write.descriptorCount = 1;
    write.pImageInfo = &info;
    vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  }
  for (uint32_t i = 0; i < mips_.size(); ++i) {
    VkDescriptorImageInfo images[]{
        {sampler_, i ? mips_[i - 1] : depthView_,
         i ? VK_IMAGE_LAYOUT_GENERAL : VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
        {VK_NULL_HANDLE, mips_[i], VK_IMAGE_LAYOUT_GENERAL}};
    VkWriteDescriptorSet writes[2]{};
    for (uint32_t j = 0; j < 2; ++j) {
      auto &w = writes[j];
      w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      w.dstSet = sets_[slot][i];
      w.dstBinding = j;
      w.descriptorCount = 1;
      w.descriptorType = j ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                           : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      w.pImageInfo = &images[j];
    }
    vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);
  }
}
VkImageView CameraOcclusion::beginDepth(VkCommandBuffer cmd) {
  barrier(cmd, depthImage_, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT |
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
              VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
  return depthView_;
}
void CameraOcclusion::build(VkCommandBuffer cmd, unsigned slot) {
  constexpr auto tests = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                         VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
  barrier(cmd, depthImage_, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL, tests,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  barrier(cmd, image_, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_UNDEFINED,
          VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_WRITE_BIT,
          uint32_t(mips_.size()));
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                     multisamplePipeline_ ? multisamplePipeline_ : pipeline_);
  for (uint32_t i = 0; i < mips_.size(); ++i) {
    if (i == 1 && multisamplePipeline_)
      vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
    uint32_t params[]{i ? 2u : 8u, width_, height_};
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                            pipelineLayout_, 0, 1, &sets_[slot][i], 0, nullptr);
    vkCmdPushConstants(cmd, pipelineLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(params), params);
    vkCmdDispatch(cmd, (std::max(1u, baseWidth_ >> i) + 7) / 8,
                  (std::max(1u, baseHeight_ >> i) + 7) / 8, 1);
    barrier(cmd, image_, VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_LAYOUT_GENERAL,
            VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT,
            uint32_t(mips_.size()));
  }
  barrier(cmd, depthImage_, VK_IMAGE_ASPECT_DEPTH_BIT,
          VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
          VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, tests,
          VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
}
} // namespace ovr::detail
