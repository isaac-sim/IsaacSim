// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

// Edge-aware anti-aliasing of the final colour (shaders/edge_aa.comp, guide
// H36). The colour target is copied to a per-slot scratch image, and the pass
// writes the filtered result back into it, so every output path (readback,
// GPU outputs, spatial output) sees the same image. OVR_EDGE_AA=0 disables it.
#include "renderer_state.h"
#include "edge_aa_comp.h"
#include <cstdlib>
#include <cstring>

namespace ovr {

bool VulkanBackend::Impl::edgeAaEnabled() const {
  static const bool enabled = [] {
    const char *value = std::getenv("OVR_EDGE_AA");
    return !value || std::strcmp(value, "0") != 0;
  }();
  return enabled;
}

void VulkanBackend::Impl::createEdgeAa() {
  if (edgeAaPipeline) return;
  VkDescriptorSetLayoutBinding bindings[]{
      {0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
      {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}};
  VkDescriptorSetLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  layoutInfo.bindingCount = 2;
  layoutInfo.pBindings = bindings;
  check(vkCreateDescriptorSetLayout(device, &layoutInfo, nullptr, &edgeAaLayout));
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 16};
  VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  pipelineLayout.setLayoutCount = 1;
  pipelineLayout.pSetLayouts = &edgeAaLayout;
  pipelineLayout.pushConstantRangeCount = 1;
  pipelineLayout.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &pipelineLayout, nullptr, &edgeAaPipelineLayout));
  VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  shader.codeSize = sizeof(edge_aa_comp_spv);
  shader.pCode = edge_aa_comp_spv;
  VkShaderModule module{};
  check(vkCreateShaderModule(device, &shader, nullptr, &module));
  VkComputePipelineCreateInfo compute{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  compute.layout = edgeAaPipelineLayout;
  compute.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  compute.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  compute.stage.module = module;
  compute.stage.pName = "main";
  const VkResult created =
      vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &compute, nullptr, &edgeAaPipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(created);
  VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 2 * frameCount}};
  VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frameCount;
  pool.poolSizeCount = 1;
  pool.pPoolSizes = sizes;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &edgeAaPool));
}

void VulkanBackend::Impl::destroyEdgeAa() {
  for (auto &s : slots) {
    if (s.edgeAaScratch.handle) destroy(s.edgeAaScratch);
    s.edgeAaSet = VK_NULL_HANDLE;
    s.edgeAaWidth = s.edgeAaHeight = 0;
  }
  if (edgeAaPool) vkDestroyDescriptorPool(device, edgeAaPool, nullptr);
  if (edgeAaPipeline) vkDestroyPipeline(device, edgeAaPipeline, nullptr);
  if (edgeAaPipelineLayout) vkDestroyPipelineLayout(device, edgeAaPipelineLayout, nullptr);
  if (edgeAaLayout) vkDestroyDescriptorSetLayout(device, edgeAaLayout, nullptr);
  edgeAaPool = VK_NULL_HANDLE;
  edgeAaPipeline = VK_NULL_HANDLE;
  edgeAaPipelineLayout = VK_NULL_HANDLE;
  edgeAaLayout = VK_NULL_HANDLE;
}

// After every pass that writes the colour target and before its outputs; the
// colour image is in COLOR_ATTACHMENT_OPTIMAL before and after.
void VulkanBackend::Impl::recordEdgeAa(Slot &s) {
  createEdgeAa();
  if (s.edgeAaWidth != width || s.edgeAaHeight != height || !s.edgeAaScratch.handle) {
    if (s.edgeAaScratch.handle) destroy(s.edgeAaScratch);
    image(s.edgeAaScratch, VK_FORMAT_R8G8B8A8_UNORM,
          VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
          VK_IMAGE_ASPECT_COLOR_BIT, width, height);
    s.edgeAaWidth = width;
    s.edgeAaHeight = height;
  }
  if (!s.edgeAaSet) {
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = edgeAaPool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &edgeAaLayout;
    check(vkAllocateDescriptorSets(device, &allocate, &s.edgeAaSet));
  }
  VkDescriptorImageInfo images[2]{{VK_NULL_HANDLE, s.edgeAaScratch.view, VK_IMAGE_LAYOUT_GENERAL},
                                  {VK_NULL_HANDLE, s.color.view, VK_IMAGE_LAYOUT_GENERAL}};
  VkWriteDescriptorSet writes[2]{};
  for (int i = 0; i < 2; ++i) {
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = s.edgeAaSet;
    writes[i].dstBinding = uint32_t(i);
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    writes[i].pImageInfo = &images[i];
  }
  vkUpdateDescriptorSets(device, 2, writes, 0, nullptr);
  barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
  barrier(s.cmd, s.edgeAaScratch.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
  VkImageCopy copy{};
  copy.srcSubresource = copy.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
  copy.extent = {width, height, 1};
  vkCmdCopyImage(s.cmd, s.color.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                 s.edgeAaScratch.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);
  barrier(s.cmd, s.edgeAaScratch.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
  barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
          VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, edgeAaPipeline);
  vkCmdBindDescriptorSets(s.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, edgeAaPipelineLayout, 0, 1,
                          &s.edgeAaSet, 0, nullptr);
  struct { uint32_t size[2]; float threshold, strength; } parameters{{width, height}, .05f, .75f};
  vkCmdPushConstants(s.cmd, edgeAaPipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                     sizeof(parameters), &parameters);
  vkCmdDispatch(s.cmd, (width + 15) / 16, (height + 15) / 16, 1);
  barrier(s.cmd, s.color.handle, VK_IMAGE_ASPECT_COLOR_BIT,
          VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_2_COPY_BIT |
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT |
              VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}

} // namespace ovr
