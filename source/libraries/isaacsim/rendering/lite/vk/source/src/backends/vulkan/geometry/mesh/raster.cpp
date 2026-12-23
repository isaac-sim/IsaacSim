// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "raster.h"
#include "../../compute/program.h"
#include "regional_mesh_fragment.h"
#include "regional_mesh_surface_coverage.h"
#include "regional_mesh_surface_opaque.h"
#include <algorithm>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      result == VK_ERROR_OUT_OF_HOST_MEMORY ||
      result == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Optional mesh pipeline unavailable: " +
                                      std::to_string(result));
  if (result != VK_SUCCESS)
    throw std::runtime_error("Mesh pipeline Vulkan error: " +
                             std::to_string(result));
}
} // namespace
RegionalMeshRaster::RegionalMeshRaster(
    VkDevice device, VkPipelineCache cache,
    std::span<const VkDescriptorSetLayout> prefix,
    VkSampleCountFlagBits samples)
    : device_(device), commands_(MeshCommands::load(device)) {
  std::array<VkShaderModule, 3> modules{};
  try {
    if (prefix.size() != 5 ||
        (samples != VK_SAMPLE_COUNT_1_BIT && samples != VK_SAMPLE_COUNT_4_BIT))
      throw std::invalid_argument("Invalid mesh surface layout or samples");
    VkDescriptorSetLayoutBinding binding{0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                         1, VK_SHADER_STAGE_MESH_BIT_EXT,
                                         nullptr};
    VkDescriptorSetLayoutCreateInfo dl{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount = 1;
    dl.pBindings = &binding;
    check(vkCreateDescriptorSetLayout(device, &dl, nullptr, &workLayout_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                    uint32_t(sets_.size())};
    VkDescriptorPoolCreateInfo pool{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = uint32_t(sets_.size());
    pool.poolSizeCount = 1;
    pool.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device, &pool, nullptr, &pool_));
    const std::array<VkDescriptorSetLayout, 3> workLayouts{
        workLayout_, workLayout_, workLayout_};
    VkDescriptorSetAllocateInfo a{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    a.descriptorPool = pool_;
    a.descriptorSetCount = uint32_t(sets_.size());
    a.pSetLayouts = workLayouts.data();
    check(vkAllocateDescriptorSets(device, &a, sets_.data()));
    std::array<VkDescriptorSetLayout, 6> layouts;
    std::copy(prefix.begin(), prefix.end(), layouts.begin());
    layouts[5] = workLayout_;
    const VkPushConstantRange push{VK_SHADER_STAGE_MESH_BIT_EXT, 0, 80};
    VkPipelineLayoutCreateInfo l{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    l.setLayoutCount = uint32_t(layouts.size());
    l.pSetLayouts = layouts.data();
    l.pushConstantRangeCount = 1;
    l.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device, &l, nullptr, &layout_));
    const std::array<std::span<const uint32_t>, 3> code{
        regional_mesh_surface_opaque_spv, regional_mesh_surface_coverage_spv,
        regional_mesh_fragment_spv};
    for (unsigned i = 0; i < modules.size(); ++i) {
      VkShaderModuleCreateInfo m{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      m.codeSize = code[i].size_bytes();
      m.pCode = code[i].data();
      check(vkCreateShaderModule(device, &m, nullptr, &modules[i]));
    }
    VkPipelineViewportStateCreateInfo viewport{
        VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{
        VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo ms{
        VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = samples;
    VkPipelineDepthStencilStateCreateInfo depth{
        VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable = depth.depthWriteEnable = VK_TRUE;
    depth.depthCompareOp = VK_COMPARE_OP_GREATER;
    VkPipelineColorBlendAttachmentState attachment{};
    attachment.colorWriteMask = 15;
    VkPipelineColorBlendStateCreateInfo blend{
        VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &attachment;
    const VkDynamicState states[]{
        VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR,
        VK_DYNAMIC_STATE_CULL_MODE, VK_DYNAMIC_STATE_FRONT_FACE};
    VkPipelineDynamicStateCreateInfo dynamic{
        VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 4;
    dynamic.pDynamicStates = states;
    const VkFormat format = VK_FORMAT_R32G32_UINT;
    VkPipelineRenderingCreateInfo rendering{
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachmentFormats = &format;
    rendering.depthAttachmentFormat = VK_FORMAT_D32_SFLOAT;
    for (uint32_t coverage = 0; coverage < 2; ++coverage) {
      const VkBool32 opacity = coverage;
      const VkSpecializationMapEntry entry{0, 0, sizeof(opacity)};
      const VkSpecializationInfo specialization{1, &entry, sizeof(opacity),
                                                &opacity};
      VkPipelineShaderStageCreateInfo stages[2]{};
      for (unsigned i = 0; i < 2; ++i) {
        stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        stages[i].pName = "main";
        stages[i].stage =
            i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_MESH_BIT_EXT;
        stages[i].module = modules[i ? 2 : coverage];
      }
      stages[1].pSpecializationInfo = &specialization;
      VkGraphicsPipelineCreateInfo p{
          VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
      p.pNext = &rendering;
      p.stageCount = 2;
      p.pStages = stages;
      p.pViewportState = &viewport;
      p.pRasterizationState = &raster;
      p.pMultisampleState = &ms;
      p.pDepthStencilState = &depth;
      p.pColorBlendState = &blend;
      p.pDynamicState = &dynamic;
      p.layout = layout_;
      check(vkCreateGraphicsPipelines(device, cache, 1, &p, nullptr,
                                      &pipelines_[coverage]));
    }
  } catch (...) {
    for (auto module : modules)
      vkDestroyShaderModule(device, module, nullptr);
    destroy();
    throw;
  }
  for (auto module : modules)
    vkDestroyShaderModule(device, module, nullptr);
}
void RegionalMeshRaster::destroy() {
  for (auto p : pipelines_)
    vkDestroyPipeline(device_, p, nullptr);
  vkDestroyPipelineLayout(device_, layout_, nullptr);
  vkDestroyDescriptorPool(device_, pool_, nullptr);
  vkDestroyDescriptorSetLayout(device_, workLayout_, nullptr);
}
RegionalMeshRaster::~RegionalMeshRaster() { destroy(); }
void RegionalMeshRaster::prepare(unsigned slot, VkDescriptorBufferInfo pairs) {
  VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  w.dstSet = sets_.at(slot);
  w.descriptorCount = 1;
  w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  w.pBufferInfo = &pairs;
  vkUpdateDescriptorSets(device_, 1, &w, 0, nullptr);
}
void RegionalMeshRaster::bind(VkCommandBuffer cmd, unsigned slot,
                              std::span<const VkDescriptorSet> prefix,
                              bool coverage) const {
  if (prefix.size() != 5)
    throw std::invalid_argument("Invalid mesh surface descriptors");
  // Set 3 can be an empty layout and have no allocated set. Only bindings
  // actually read by mesh/coverage need sets: material records and geometry.
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 1, 1,
                          &prefix[1], 0, nullptr);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 4, 1,
                          &prefix[4], 0, nullptr);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 5, 1,
                          &sets_.at(slot), 0, nullptr);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelines_[coverage]);
}
void RegionalMeshRaster::draw(VkCommandBuffer cmd,
                              std::span<const float, 16> matrix, uint32_t first,
                              uint32_t count, uint32_t vertices,
                              uint32_t control, VkBuffer dispatches,
                              VkDeviceSize offset) const {
  struct Push {
    std::array<float, 16> matrix;
    uint32_t first, count, vertices, control;
  } p;
  static_assert(sizeof(p) == 80);
  std::copy(matrix.begin(), matrix.end(), p.matrix.begin());
  p.first = first;
  p.count = count;
  p.vertices = vertices;
  p.control = control;
  vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_MESH_BIT_EXT, 0, sizeof(p),
                     &p);
  commands_.indirect(cmd, dispatches, offset, 1,
                     sizeof(VkDrawMeshTasksIndirectCommandEXT));
}
} // namespace ovr::detail
