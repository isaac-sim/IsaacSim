// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "screen_reflections.h"
#include "reflection_classify_comp.h"
#include "reflection_dispatch_comp.h"
#include "reflection_trace_comp.h"
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Screen reflection Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 target,
             VkAccessFlags2 targetAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = target;
  memory.dstAccessMask = targetAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
} // namespace
ScreenReflectionPass::ScreenReflectionPass(VkPhysicalDevice physical,
                                           VkDevice device, uint32_t samples)
    : samples_(samples), guideWords_(samples ? 12u : 8u), physical_(physical),
      device_(device) {
  if (samples > 4096)
    throw std::invalid_argument(
        "Diagnostic reflection sample limit exceeds 4096");
  const char *profile = std::getenv("OVR_PROFILE_REFLECTIONS");
  profile_ = profile && std::strcmp(profile, "0") != 0;
  try {
    VkPhysicalDeviceProperties props;
    vkGetPhysicalDeviceProperties(physical, &props);
    maxRange_ = props.limits.maxStorageBufferRange;
    maxGroups_ = props.limits.maxComputeWorkGroupCount[0];
    VkDescriptorSetLayoutBinding bindings[7]{};
    for (unsigned i = 0; i < 7; ++i)
      bindings[i] = {i,
                     i < 3   ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                     : i < 6 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                             : VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
                     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo set{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    set.bindingCount = 7;
    set.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &set, nullptr, &setLayout_));
    VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 9},
                                 {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 9},
                                 {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 3}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = 3;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    for (auto &slot : slots_) {
      VkDescriptorSetAllocateInfo a{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      a.descriptorPool = pool_;
      a.descriptorSetCount = 1;
      a.pSetLayouts = &setLayout_;
      check(vkAllocateDescriptorSets(device_, &a, &slot.set));
    }
    VkPipelineLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = 1;
    layout.pSetLayouts = &setLayout_;
    check(vkCreatePipelineLayout(device_, &layout, nullptr, &layout_));
    const uint32_t *code[]{reflection_classify_comp_spv,
                           reflection_dispatch_comp_spv,
                           reflection_trace_comp_spv};
    const size_t bytes[]{sizeof(reflection_classify_comp_spv),
                         sizeof(reflection_dispatch_comp_spv),
                         sizeof(reflection_trace_comp_spv)};
    for (unsigned i = 0; i < 3; ++i) {
      VkShaderModuleCreateInfo shader{
          VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      shader.codeSize = bytes[i];
      shader.pCode = code[i];
      VkShaderModule module;
      check(vkCreateShaderModule(device_, &shader, nullptr, &module));
      VkComputePipelineCreateInfo pipeline{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout = layout_;
      pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module = module;
      pipeline.stage.pName = "main";
      const std::array<uint32_t, 2> flags{uint32_t(profile_), guideWords_};
      const VkSpecializationMapEntry entries[]{{0, 0, 4}, {510, 4, 4}};
      const VkSpecializationInfo specialization{2, entries, sizeof(flags),
                                                flags.data()};
      pipeline.stage.pSpecializationInfo = &specialization;
      auto result = vkCreateComputePipelines(
          device_, VK_NULL_HANDLE, 1, &pipeline, nullptr, &pipelines_[i]);
      vkDestroyShaderModule(device_, module, nullptr);
      check(result);
    }
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
  } catch (...) {
    destroy();
    throw;
  }
}
ScreenReflectionPass::~ScreenReflectionPass() { destroy(); }
void ScreenReflectionPass::release(Buffer &b) {
  if (b.mapped)
    vkUnmapMemory(device_, b.memory);
  if (b.handle)
    vkDestroyBuffer(device_, b.handle, nullptr);
  if (b.memory)
    vkFreeMemory(device_, b.memory, nullptr);
  b = {};
}
void ScreenReflectionPass::destroy() {
  release(scratch_.guides);
  release(scratch_.work);
  release(scratch_.counters);
  for (auto &s : slots_) {
    release(s.parameters);
    release(s.readback);
  }
  for (auto p : pipelines_)
    if (p)
      vkDestroyPipeline(device_, p, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (setLayout_)
    vkDestroyDescriptorSetLayout(device_, setLayout_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
}
ScreenReflectionPass::Buffer
ScreenReflectionPass::allocate(VkDeviceSize bytes, VkBufferUsageFlags usage,
                               bool host) {
  Buffer result;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_, result.handle, &requirements);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    VkMemoryPropertyFlags flags = host
                                      ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                      : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = 0;
    for (; type < memory.memoryTypeCount; ++type)
      if ((requirements.memoryTypeBits & (1u << type)) &&
          (memory.memoryTypes[type].propertyFlags & flags) == flags)
        break;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No screen reflection memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = requirements.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &result.memory));
    check(vkBindBufferMemory(device_, result.handle, result.memory, 0));
    if (host)
      check(vkMapMemory(device_, result.memory, 0, VK_WHOLE_SIZE, 0,
                        &result.mapped));
  } catch (...) {
    release(result);
    throw;
  }
  return result;
}
void ScreenReflectionPass::prepare(unsigned index, uint32_t width,
                                   uint32_t height, VkImageView radiance,
                                   VkImageView depth, VkImageView ids,
                                   const std::array<float, 16> &camera,
                                   const std::array<float, 16> &inverse,
                                   const std::array<float, 4> &eye,
                                   float sourceScale) {
  const VkDeviceSize pixels = VkDeviceSize(width) * height;
  if (!pixels || pixels > maxRange_ / (guideWords_ * 4) || pixels > UINT32_MAX)
    throw std::invalid_argument(
        "Screen reflection extent exceeds storage range");
  auto &slot = slots_.at(index);
  if (!slot.parameters.handle) {
    Buffer parameters, readback;
    try {
      parameters = allocate(192, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
      if (profile_)
        readback = allocate(64, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
    } catch (...) {
      release(parameters);
      release(readback);
      throw;
    }
    slot.parameters = parameters;
    slot.readback = readback;
  }
  // Growth uses the renderer's drained resize/view boundary. Retain linear
  // capacity across smaller or reshaped views; logical extents and descriptor
  // ranges still follow this frame. Each frame overwrites the scratch before
  // reading it, so allocation reuse carries no reflection history.
  if (scratch_.pixelCapacity < pixels) {
    Scratch next;
    try {
      next.guides = allocate(pixels * guideWords_ * 4,
                             VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
      next.work =
          allocate(pixels * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false);
      next.counters = allocate(64,
                               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                   VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                                   VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                                   VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                               false);
      next.pixelCapacity = pixels;
    } catch (...) {
      release(next.guides);
      release(next.work);
      release(next.counters);
      throw;
    }
    release(scratch_.guides);
    release(scratch_.work);
    release(scratch_.counters);
    scratch_ = next;
  }
  scratch_.width = width;
  scratch_.height = height;
  struct Parameters {
    std::array<float, 16> camera, inverse;
    std::array<float, 4> eye;
    std::array<uint32_t, 4> extent;
    std::array<float, 4> control;
    std::array<float, 4> sampling;
  };
  static_assert(sizeof(Parameters) == 192);
  const Parameters parameters{
      camera,
      inverse,
      eye,
      {width, height, 64, maxGroups_},
      // Compare against the half-encoded 0.35 limit;
      // storing roughness must not exclude its boundary.
      {4, .005f, .00001f, .35009765625f},
      {float(samples_), sourceScale, 0, 0}};
  std::memcpy(slot.parameters.mapped, &parameters, sizeof(parameters));
  const VkDescriptorBufferInfo buffers[]{
      {scratch_.guides.handle, 0, pixels * guideWords_ * 4},
      {scratch_.work.handle, 0, pixels * 4},
      {scratch_.counters.handle, 0, 64},
      {slot.parameters.handle, 0, 192}};
  const VkDescriptorImageInfo images[]{
      {sampler_, radiance, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, depth, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {sampler_, ids, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL}};
  VkWriteDescriptorSet writes[7]{};
  for (unsigned i = 0; i < 7; ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = slot.set;
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = i < 3   ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER
                       : i < 6 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                               : VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
    if (i < 3)
      w.pBufferInfo = &buffers[i];
    else if (i < 6)
      w.pImageInfo = &images[i - 3];
    else
      w.pBufferInfo = &buffers[3];
  }
  vkUpdateDescriptorSets(device_, 7, writes, 0, nullptr);
}
VkDescriptorBufferInfo ScreenReflectionPass::guides(unsigned slot) const {
  slots_.at(slot);
  return {scratch_.guides.handle, 0,
          VkDeviceSize(scratch_.width) * scratch_.height * guideWords_ * 4};
}
void ScreenReflectionPass::beginGuideWrites(VkCommandBuffer cmd) {
  VkBufferMemoryBarrier2 memory{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  memory.srcStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  memory.srcAccessMask = VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                         VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  memory.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
  memory.dstAccessMask = VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                         VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  memory.srcQueueFamilyIndex = memory.dstQueueFamilyIndex =
      VK_QUEUE_FAMILY_IGNORED;
  memory.buffer = scratch_.guides.handle;
  memory.size = VK_WHOLE_SIZE;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount = 1;
  dependency.pBufferMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
void ScreenReflectionPass::record(VkCommandBuffer cmd, unsigned index) {
  const auto &slot = slots_.at(index);
  barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_CLEAR_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd, scratch_.counters.handle, 0, 64, 0);
  barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
              VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 1,
                          &slot.set, 0, nullptr);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[0]);
  vkCmdDispatch(cmd, (scratch_.width + 7) / 8, (scratch_.height + 7) / 8, 1);
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[1]);
  vkCmdDispatch(cmd, 1, 1, 1);
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
              VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[2]);
  vkCmdDispatchIndirect(cmd, scratch_.counters.handle, 0);
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
              VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_TRANSFER_READ_BIT);
  if (profile_) {
    VkBufferCopy copy{0, 0, 64};
    vkCmdCopyBuffer(cmd, scratch_.counters.handle, slot.readback.handle, 1,
                    &copy);
    barrier(cmd, VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
  }
}
ScreenReflectionPass::Statistics
ScreenReflectionPass::statistics(unsigned slot) const {
  if (!profile_)
    throw std::invalid_argument(
        "Reflection counters require OVR_PROFILE_REFLECTIONS");
  Statistics result;
  std::memcpy(&result,
              static_cast<const char *>(slots_.at(slot).readback.mapped) + 16,
              sizeof(result));
  return result;
}
} // namespace ovr::detail
