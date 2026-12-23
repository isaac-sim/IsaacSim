// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "hdr_display.h"
#include "hdr_display_frag.h"
#include "hdr_display_reflection_frag_hdr.h"
#include "coverage_display_frag.h"
#include "material_resolve_vert.h"
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("HDR display Vulkan error " +
                             std::to_string(result));
}
} // namespace
HdrDisplay::HdrDisplay(VkDevice device, VkDescriptorSetLayout lighting,
                       Input input, bool sampledReflections)
    : device_(device), reflections_(input==Input::Reflections), coverage_(input==Input::Coverage) {
  try {
    VkDescriptorSetLayoutBinding bindings[5]{};
    for (uint32_t i = 0; i < (reflections_ || coverage_ ? 5u : 4u); ++i)
      bindings[i] = {i,
                     i < 3 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                           : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                     1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    VkDescriptorSetLayoutCreateInfo descriptors{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptors.bindingCount = reflections_ || coverage_ ? 5 : 4;
    descriptors.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &descriptors, nullptr,
                                      &descriptorLayout_));
    VkDescriptorPoolSize sizes[]{
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 9},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, reflections_ || coverage_ ? 6u : 3u}};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3;
    pool.poolSizeCount = 2;
    pool.pPoolSizes = sizes;
    check(vkCreateDescriptorPool(device_, &pool, nullptr, &pool_));
    for (auto &set : sets_) {
      VkDescriptorSetAllocateInfo allocate{
          VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      allocate.descriptorPool = pool_;
      allocate.descriptorSetCount = 1;
      allocate.pSetLayouts = &descriptorLayout_;
      check(vkAllocateDescriptorSets(device_, &allocate, &set));
    }
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = sampler.minFilter = VK_FILTER_NEAREST;
    sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
        VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_, &sampler, nullptr, &sampler_));
    VkDescriptorSetLayout layouts[]{lighting, descriptorLayout_};
    VkPushConstantRange push{VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                             reflections_ ? 68u : 64u};
    VkPipelineLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = 2;
    layout.pSetLayouts = layouts;
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &layout, nullptr, &layout_));
    VkShaderModule modules[2]{};
    try {
      const std::array<const uint32_t *, 2> code{
          material_resolve_vert_spv, coverage_ ? coverage_display_frag_spv : reflections_
                                         ? hdr_display_reflection_frag_hdr_spv
                                         : hdr_display_frag_spv};
      const size_t sizes[]{sizeof(material_resolve_vert_spv),
                           coverage_ ? sizeof(coverage_display_frag_spv) : reflections_
                               ? sizeof(hdr_display_reflection_frag_hdr_spv)
                               : sizeof(hdr_display_frag_spv)};
      VkPipelineShaderStageCreateInfo stages[2]{};
      for (unsigned i = 0; i < 2; ++i) {
        VkShaderModuleCreateInfo shader{
            VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        shader.codeSize = sizes[i];
        shader.pCode = code[i];
        check(vkCreateShaderModule(device_, &shader, nullptr, &modules[i]));
        stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        stages[i].stage =
            i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
        stages[i].module = modules[i];
        stages[i].pName = "main";
      }
      const uint32_t guideWords = sampledReflections ? 12u : 8u;
      const VkSpecializationMapEntry entry{510, 0, sizeof(guideWords)};
      const VkSpecializationInfo specialization{1, &entry, sizeof(guideWords),
                                                &guideWords};
      if (reflections_)
        stages[1].pSpecializationInfo = &specialization;
      VkPipelineVertexInputStateCreateInfo vertices{
          VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
      VkPipelineInputAssemblyStateCreateInfo assembly{
          VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
      assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
      VkPipelineViewportStateCreateInfo viewport{
          VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
      viewport.viewportCount = viewport.scissorCount = 1;
      VkPipelineRasterizationStateCreateInfo raster{
          VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
      raster.polygonMode = VK_POLYGON_MODE_FILL;
      raster.lineWidth = 1;
      VkPipelineMultisampleStateCreateInfo samples{
          VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
      samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
      VkPipelineColorBlendAttachmentState attachment{};
      // Preserve exact authored alpha already written by opaque shading.
      attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT |
                                  VK_COLOR_COMPONENT_G_BIT |
                                  VK_COLOR_COMPONENT_B_BIT;
      if(coverage_)attachment.colorWriteMask|=VK_COLOR_COMPONENT_A_BIT;
      VkPipelineColorBlendStateCreateInfo blend{
          VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
      blend.attachmentCount = 1;
      blend.pAttachments = &attachment;
      VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT,
                              VK_DYNAMIC_STATE_SCISSOR};
      VkPipelineDynamicStateCreateInfo dynamic{
          VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
      dynamic.dynamicStateCount = 2;
      dynamic.pDynamicStates = states;
      const VkFormat format = VK_FORMAT_R8G8B8A8_UNORM;
      VkPipelineRenderingCreateInfo rendering{
          VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
      rendering.colorAttachmentCount = 1;
      rendering.pColorAttachmentFormats = &format;
      VkGraphicsPipelineCreateInfo pipeline{
          VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
      pipeline.pNext = &rendering;
      pipeline.stageCount = 2;
      pipeline.pStages = stages;
      pipeline.pVertexInputState = &vertices;
      pipeline.pInputAssemblyState = &assembly;
      pipeline.pViewportState = &viewport;
      pipeline.pRasterizationState = &raster;
      pipeline.pMultisampleState = &samples;
      pipeline.pColorBlendState = &blend;
      pipeline.pDynamicState = &dynamic;
      pipeline.layout = layout_;
      check(vkCreateGraphicsPipelines(device_, VK_NULL_HANDLE, 1, &pipeline,
                                      nullptr, &pipeline_));
    } catch (...) {
      for (auto module : modules)
        if (module)
          vkDestroyShaderModule(device_, module, nullptr);
      throw;
    }
    for (auto module : modules)
      vkDestroyShaderModule(device_, module, nullptr);
  } catch (...) {
    destroy();
    throw;
  }
}
HdrDisplay::~HdrDisplay() { destroy(); }
void HdrDisplay::destroy() {
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (pool_)
    vkDestroyDescriptorPool(device_, pool_, nullptr);
  if (descriptorLayout_)
    vkDestroyDescriptorSetLayout(device_, descriptorLayout_, nullptr);
  if (sampler_)
    vkDestroySampler(device_, sampler_, nullptr);
}
void HdrDisplay::prepare(unsigned slot, VkImageView radiance,
                         VkImageView identities, VkImageView depth,
                         VkDescriptorBufferInfo instances,
                         VkDescriptorBufferInfo reflections) {
  const VkDescriptorImageInfo images[]{
      {sampler_, radiance, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, identities, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_, depth, VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL}};
  VkWriteDescriptorSet writes[5]{};
  for (unsigned i = 0; i < (reflections_ || coverage_ ? 5u : 4u); ++i) {
    auto &w = writes[i];
    w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = sets_.at(slot);
    w.dstBinding = i;
    w.descriptorCount = 1;
    w.descriptorType = i < 3 ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                             : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    if (i < 3)
      w.pImageInfo = &images[i];
    else
      w.pBufferInfo = i == 3 ? &instances : &reflections;
  }
  vkUpdateDescriptorSets(device_, reflections_ || coverage_ ? 5 : 4, writes, 0, nullptr);
}
void HdrDisplay::prepareCoverage(unsigned slot,VkImageView radiance,VkImageView depth,
    VkDescriptorBufferInfo control,VkDescriptorBufferInfo heads) {
  if(!coverage_)throw std::logic_error("Coverage inputs require the coverage display pipeline");
  prepare(slot,radiance,radiance,depth,control,heads);
}
void HdrDisplay::record(VkCommandBuffer cmd, unsigned slot,
                        VkDescriptorSet lighting, VkImageView output,
                        uint32_t width, uint32_t height,
                        const std::array<float, 16> &inverseCamera,
                        bool reflectionsEnabled) {
  VkRenderingAttachmentInfo color{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  color.imageView = output;
  color.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  color.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
  color.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea = {{0, 0}, {width, height}};
  rendering.layerCount = 1;
  rendering.colorAttachmentCount = 1;
  rendering.pColorAttachments = &color;
  vkCmdBeginRendering(cmd, &rendering);
  VkViewport viewport{0, float(height), float(width), -float(height), 0, 1};
  VkRect2D scissor{{0, 0}, {width, height}};
  vkCmdSetViewport(cmd, 0, 1, &viewport);
  vkCmdSetScissor(cmd, 0, 1, &scissor);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_);
  const VkDescriptorSet sets[]{lighting, sets_.at(slot)};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2,
                          sets, 0, nullptr);
  vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_FRAGMENT_BIT, 0, 64,
                     inverseCamera.data());
  if (reflections_) {
    const uint32_t enabled = reflectionsEnabled;
    vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_FRAGMENT_BIT, 64, 4,
                       &enabled);
  }
  vkCmdDraw(cmd, 3, 1, 0, 0);
  vkCmdEndRendering(cmd);
}
} // namespace ovr::detail
