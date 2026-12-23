// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "spatial_resolve.h"
#include "spatial_resolve_comp.h"
#include "spatial_resolve_image_comp.h"
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Spatial resolve Vulkan error " +
                             std::to_string(result));
}
} // namespace
SpatialResolve::SpatialResolve(VkPhysicalDevice physical, VkDevice device,
                               uint32_t slots, bool imageOutput)
    : device_(device), imageOutput_(imageOutput) {
  try {
    if (slots != sets_.size())
      throw std::invalid_argument("Invalid spatial resolve slot count");
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    maxRange_ = properties.limits.maxStorageBufferRange;
    if (properties.limits.maxPerStageDescriptorStorageBuffers < 5 ||
        properties.limits.maxDescriptorSetStorageBuffers < 5)
      throw std::runtime_error(
          "Spatial resolve requires five storage descriptors");
    const uint32_t bindingCount = imageOutput_ ? 8 : 7;
    VkDescriptorSetLayoutBinding bindings[8]{};
    for (uint32_t i = 0; i < 7; ++i)
      bindings[i] = {i,
                     i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    bindings[7] = {7, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo setLayout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    setLayout.bindingCount = bindingCount;
    setLayout.pBindings = bindings;
    check(
        vkCreateDescriptorSetLayout(device_, &setLayout, nullptr, &setLayout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 * slots},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 5 * slots},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, slots}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = slots;
    pool.poolSizeCount = imageOutput_ ? 3 : 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    for (auto &set : sets_) {
      VkDescriptorSetAllocateInfo allocate{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      allocate.descriptorPool = pool_;
      allocate.descriptorSetCount = 1;
      allocate.pSetLayouts = &setLayout_;
      check(vkAllocateDescriptorSets(device_, &allocate, &set));
    }
    VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0, 20};
    VkPipelineLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = 1;
    layout.pSetLayouts = &setLayout_;
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &range;
    check(vkCreatePipelineLayout(device_, &layout, nullptr, &layout_));
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = imageOutput_ ? sizeof(spatial_resolve_image_comp_spv) : sizeof(spatial_resolve_comp_spv);
    shader.pCode = imageOutput_ ? spatial_resolve_image_comp_spv : spatial_resolve_comp_spv;
    VkShaderModule module{};
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    VkComputePipelineCreateInfo pipeline{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeline.layout = layout_;
    pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    pipeline.stage.module = module;
    pipeline.stage.pName = "main";
    const auto result = vkCreateComputePipelines(
        device_, VK_NULL_HANDLE, 1, &pipeline, nullptr, &pipeline_);
    vkDestroyShaderModule(device_, module, nullptr);
    check(result);
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
    VkBufferCreateInfo buffer{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    buffer.size = 16;
    buffer.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    check(vkCreateBuffer(device_, &buffer, nullptr, &dummy_));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, dummy_, &requirements);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical, &memory);
    uint32_t index = 0;
    while (index < memory.memoryTypeCount &&
           !(requirements.memoryTypeBits & (1u << index)))
      ++index;
    if (index == memory.memoryTypeCount)
      throw std::runtime_error("No spatial resolve memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = index;
    check(vkAllocateMemory(device_, &allocation, nullptr, &memory_));
    check(vkBindBufferMemory(device_, dummy_, memory_, 0));
  } catch (...) {
    destroy();
    throw;
  }
}
SpatialResolve::~SpatialResolve() { destroy(); }
void SpatialResolve::validate(uint32_t width, uint32_t height,
                              bool motion) const {
  if (VkDeviceSize(width) * height * (motion ? 16u : 4u) > maxRange_)
    throw std::invalid_argument("Spatial output exceeds storage buffer range");
}
void SpatialResolve::destroy() {
  if (dummy_)
    vkDestroyBuffer(device_, dummy_, nullptr);
  if (memory_)
    vkFreeMemory(device_, memory_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (setLayout_)
    vkDestroyDescriptorSetLayout(device_, setLayout_, nullptr);
}
void SpatialResolve::record(
    VkCommandBuffer cmd, uint32_t slot,
    const std::array<VkDescriptorImageInfo, 2> &sourceImages,
    const std::array<VkDescriptorBufferInfo, 5> &sourceBuffers, uint32_t width,
    uint32_t height, uint32_t outputWidth, uint32_t outputHeight,
    uint32_t flags, VkImageView output) {
  if (imageOutput_ != bool(output))
    throw std::invalid_argument("Spatial resolve image target mismatch");
  auto images = sourceImages;
  auto buffers = sourceBuffers;
  for (auto &image : images)
    image.sampler = sampler_;
  for (auto &buffer : buffers) {
    if (!buffer.buffer)
      buffer = {dummy_, 0, 16};
    if (buffer.range > maxRange_)
      throw std::runtime_error("Spatial resolve exceeds storage buffer range");
  }
  VkWriteDescriptorSet writes[8]{};
  for (uint32_t i = 0; i < 7; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = sets_.at(slot);
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = i < 2 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                             : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    if (i < 2)
      w.pImageInfo = &images[i];
    else
      w.pBufferInfo = &buffers[i - 2];
  }
  VkDescriptorImageInfo target{VK_NULL_HANDLE, output, VK_IMAGE_LAYOUT_GENERAL};
  if (imageOutput_) {
    writes[7] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[7].dstSet = sets_.at(slot);
    writes[7].dstBinding = 7;
    writes[7].descriptorCount = 1;
    writes[7].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    writes[7].pImageInfo = &target;
  }
  vkUpdateDescriptorSets(device_, imageOutput_ ? 8 : 7, writes, 0, nullptr);
  VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  barrier.srcStageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  barrier.srcAccessMask = VK_ACCESS_2_MEMORY_WRITE_BIT;
  barrier.dstStageMask = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                          VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &barrier;
  vkCmdPipelineBarrier2(cmd, &dependency);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1,
                          &sets_.at(slot), 0, nullptr);
  const uint32_t parameters[]{width, height, outputWidth, outputHeight, flags};
  vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(parameters), parameters);
  vkCmdDispatch(cmd, (outputWidth + 7) / 8, (outputHeight + 7) / 8, 1);
}
} // namespace ovr::detail
