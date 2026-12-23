// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "program.h"
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r == VK_ERROR_OUT_OF_HOST_MEMORY || r == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      r == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Storage compute unavailable: Vulkan error " +
                                      std::to_string(r));
  if (r != VK_SUCCESS)
    throw std::runtime_error("Storage compute Vulkan error " +
                             std::to_string(r));
}
} // namespace
ComputeProgram::ComputeProgram(VkPhysicalDevice physical, VkDevice device,
                               std::span<const uint32_t> code, uint32_t phases,
                               uint32_t pushBytes, uint32_t storageBindings,
                               VkPipelineCache pipelineCache,
                               VkDescriptorSetLayout additionalLayout)
    : pipelines(phases), device_(device) {
  VkShaderModule module{};
  try {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical, &properties);
    limits = properties.limits;
    if (!storageBindings || !phases || !pushBytes || pushBytes % 4 ||
        limits.maxPerStageDescriptorStorageBuffers < storageBindings ||
        limits.maxDescriptorSetStorageBuffers < storageBindings ||
        limits.maxBoundDescriptorSets < (additionalLayout ? 2u : 1u) ||
        limits.maxPushConstantsSize < pushBytes ||
        limits.maxComputeWorkGroupInvocations < 64 ||
        limits.maxComputeWorkGroupSize[0] < 64)
      throw std::runtime_error("Invalid storage compute parameters/device limits");
    std::vector<VkDescriptorSetLayoutBinding> bindings(storageBindings);
    for (uint32_t i = 0; i < storageBindings; ++i)
      bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                     VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo descriptor{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptor.bindingCount = storageBindings;
    descriptor.pBindings = bindings.data();
    check(vkCreateDescriptorSetLayout(device_, &descriptor, nullptr,
                                      &descriptors_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                              storageBindings * uint32_t(sets.size())};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = uint32_t(sets.size());
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &descriptors_;
    for (auto &set : sets)
      check(vkAllocateDescriptorSets(device_, &allocate, &set));
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, pushBytes};
    VkPipelineLayoutCreateInfo layoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    const VkDescriptorSetLayout layouts[]{descriptors_, additionalLayout};
    layoutInfo.setLayoutCount = additionalLayout ? 2 : 1;
    layoutInfo.pSetLayouts = layouts;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &layoutInfo, nullptr, &layout));
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = code.size_bytes();
    shader.pCode = code.data();
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    for (uint32_t phase = 0; phase < pipelines.size(); ++phase) {
      const VkSpecializationMapEntry entry{0, 0, sizeof(phase)};
      const VkSpecializationInfo specialization{1, &entry, sizeof(phase),
                                                &phase};
      VkComputePipelineCreateInfo pipeline{
          VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
      pipeline.layout = layout;
      pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
      pipeline.stage.module = module;
      pipeline.stage.pName = "main";
      pipeline.stage.pSpecializationInfo = &specialization;
      check(vkCreateComputePipelines(device_, pipelineCache, 1, &pipeline,
                                     nullptr, &pipelines[phase]));
    }
    vkDestroyShaderModule(device_, module, nullptr);
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    destroy();
    throw;
  }
}
void ComputeProgram::destroy() {
  for (auto p : pipelines)
    if (p)
      vkDestroyPipeline(device_, p, nullptr);
  if (layout)
    vkDestroyPipelineLayout(device_, layout, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (descriptors_)
    vkDestroyDescriptorSetLayout(device_, descriptors_, nullptr);
}
ComputeProgram::~ComputeProgram() { destroy(); }
} // namespace ovr::detail
