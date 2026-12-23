// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "shadow_reuse_audit.h"
#include "shadow_reuse_prepare_comp.h"
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Shadow reuse audit Vulkan error " +
                             std::to_string(result));
}
} // namespace
ShadowReuseAudit::ShadowReuseAudit(VkDevice device,
                                   VkDescriptorSetLayout lighting,
                                   VkShaderStageFlags graphicsStages,
                                   uint32_t slots)
    : device_(device) {
  if (!device || !lighting || !slots || !graphicsStages ||
      (graphicsStages & VK_SHADER_STAGE_COMPUTE_BIT))
    throw std::invalid_argument("Invalid shadow reuse audit layout inputs");
  VkShaderModule module{};
  try {
    sets_.resize(slots);
    const VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1,
         VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo descriptorLayout{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptorLayout.bindingCount = 2;
    descriptorLayout.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &descriptorLayout, nullptr,
                                      &descriptorLayout_));
    const VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, slots},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, slots}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = slots;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &descriptorLayout_;
    for (auto &set : sets_)
      check(vkAllocateDescriptorSets(device_, &allocate, &set));
    const VkDescriptorSetLayout layouts[]{lighting, descriptorLayout_};
    const VkPushConstantRange push[]{
        {graphicsStages, 0, 80}, {VK_SHADER_STAGE_COMPUTE_BIT, 80, 32}};
    VkPipelineLayoutCreateInfo pipelineLayout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayout.setLayoutCount = 2;
    pipelineLayout.pSetLayouts = layouts;
    pipelineLayout.pushConstantRangeCount = 2;
    pipelineLayout.pPushConstantRanges = push;
    check(vkCreatePipelineLayout(device_, &pipelineLayout, nullptr,
                                 &pipelineLayout_));
    VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize = sizeof(shadow_reuse_prepare_comp_spv);
    shader.pCode = shadow_reuse_prepare_comp_spv;
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    VkComputePipelineCreateInfo pipeline{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeline.layout = pipelineLayout_;
    pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    pipeline.stage.module = module;
    pipeline.stage.pName = "main";
    check(vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &pipeline, nullptr,
                                   &preparePipeline_));
    vkDestroyShaderModule(device_, module, nullptr);
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    destroy();
    throw;
  }
}
void ShadowReuseAudit::destroy() {
  if (preparePipeline_)
    vkDestroyPipeline(device_, preparePipeline_, nullptr);
  if (pipelineLayout_)
    vkDestroyPipelineLayout(device_, pipelineLayout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (descriptorLayout_)
    vkDestroyDescriptorSetLayout(device_, descriptorLayout_, nullptr);
  preparePipeline_ = {};
  pipelineLayout_ = {};
  pool_ = {};
  descriptorLayout_ = {};
}
ShadowReuseAudit::~ShadowReuseAudit() { destroy(); }
void ShadowReuseAudit::update(unsigned slot, VkDescriptorImageInfo previousAtlas,
                              VkDescriptorBufferInfo parameters) {
  const auto set = sets_.at(slot);
  VkWriteDescriptorSet writes[2]{};
  for (unsigned i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = set;
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
  }
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  writes[0].pImageInfo = &previousAtlas;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
  writes[1].pBufferInfo = &parameters;
  vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);
}
} // namespace ovr::detail
