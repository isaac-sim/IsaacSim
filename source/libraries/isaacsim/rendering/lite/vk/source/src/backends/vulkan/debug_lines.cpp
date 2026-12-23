// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "debug_lines.h"
#include "camera_work.h"
#include "debug_lines_frag.h"
#include "debug_lines_vert.h"
#include "wireframe_vert.h"
#include <algorithm>
#include <stdexcept>
namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r != VK_SUCCESS)
    throw std::runtime_error("Debug line Vulkan failure");
}
struct Push {
  std::array<float, 16> camera;
  std::array<float, 4> extent;
};
} // namespace
DebugLines::DebugLines(VkDevice device, bool wireframe)
    : wireframe_(wireframe), device_(device) {
  VkShaderModule shaders[2]{};
  try {
    VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
         nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1,
         VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
         nullptr},
        {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT,
         nullptr}};
    VkDescriptorSetLayoutCreateInfo si{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    si.bindingCount = wireframe ? 4 : 2;
    si.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device_, &si, nullptr, &setLayout_));
    VkPushConstantRange range{VK_SHADER_STAGE_VERTEX_BIT, 0,
                              uint32_t(wireframe ? 128 : sizeof(Push))};
    VkPipelineLayoutCreateInfo li{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    li.setLayoutCount = 1;
    li.pSetLayouts = &setLayout_;
    li.pushConstantRangeCount = 1;
    li.pPushConstantRanges = &range;
    check(vkCreatePipelineLayout(device_, &li, nullptr, &layout_));
    const uint32_t *code[]{wireframe ? wireframe_vert_spv
                                     : debug_lines_vert_spv,
                           debug_lines_frag_spv};
    const size_t bytes[]{wireframe ? sizeof(wireframe_vert_spv)
                                   : sizeof(debug_lines_vert_spv),
                         sizeof(debug_lines_frag_spv)};
    VkPipelineShaderStageCreateInfo stages[2]{};
    for (unsigned i = 0; i < 2; ++i) {
      VkShaderModuleCreateInfo mi{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      mi.codeSize = bytes[i];
      mi.pCode = code[i];
      check(vkCreateShaderModule(device_, &mi, nullptr, &shaders[i]));
      stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage =
          i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module = shaders[i];
      stages[i].pName = "main";
    }
    VkPipelineVertexInputStateCreateInfo vertex{
        VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo input{
        VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    input.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{
        VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{
        VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = VK_CULL_MODE_NONE;
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo samples{
        VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    samples.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineColorBlendAttachmentState blend{};
    blend.blendEnable = VK_TRUE;
    blend.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
    blend.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blend.colorBlendOp = VK_BLEND_OP_ADD;
    blend.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    blend.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
    blend.alphaBlendOp = VK_BLEND_OP_ADD;
    blend.colorWriteMask = 15;
    VkPipelineColorBlendStateCreateInfo blends{
        VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blends.attachmentCount = 1;
    blends.pAttachments = &blend;
    const VkDynamicState dynamic[]{VK_DYNAMIC_STATE_VIEWPORT,
                                   VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dyn{
        VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dyn.dynamicStateCount = 2;
    dyn.pDynamicStates = dynamic;
    const VkFormat format = VK_FORMAT_R8G8B8A8_UNORM;
    VkPipelineRenderingCreateInfo rendering{
        VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachmentFormats = &format;
    VkGraphicsPipelineCreateInfo pi{
        VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pi.pNext = &rendering;
    pi.stageCount = 2;
    pi.pStages = stages;
    pi.pVertexInputState = &vertex;
    pi.pInputAssemblyState = &input;
    pi.pViewportState = &viewport;
    pi.pRasterizationState = &raster;
    pi.pMultisampleState = &samples;
    pi.pColorBlendState = &blends;
    pi.pDynamicState = &dyn;
    pi.layout = layout_;
    check(vkCreateGraphicsPipelines(device_, {}, 1, &pi, nullptr, &pipeline_));
    for (auto shader : shaders)
      vkDestroyShaderModule(device_, shader, nullptr);
  } catch (...) {
    for (auto shader : shaders)
      if (shader)
        vkDestroyShaderModule(device_, shader, nullptr);
    destroy();
    throw;
  }
}
DebugLines::~DebugLines() { destroy(); }
void DebugLines::destroy() {
  if (pipeline_)
    vkDestroyPipeline(device_, pipeline_, nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (setLayout_)
    vkDestroyDescriptorSetLayout(device_, setLayout_, nullptr);
}
void DebugLines::record(VkCommandBuffer cmd, VkDescriptorSet set,
                        VkImageView color, VkExtent2D extent, VkExtent2D output,
                        const std::array<float, 16> &camera,
                        uint32_t count) const {
  if (!cmd || !set || !color || !extent.width || !extent.height ||
      !output.width || !output.height)
    throw std::invalid_argument("Invalid debug line target");
  if (wireframe_)
    throw std::invalid_argument("Debug-line call on wireframe pipeline");
  if (!count)
    return;
  begin(cmd, set, color, extent);
  Push push{camera, {float(output.width), float(output.height), 0, 0}};
  vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(push),
                     &push);
  vkCmdDraw(cmd, 6, count, 0, 0);
  vkCmdEndRendering(cmd);
}
void DebugLines::begin(VkCommandBuffer cmd, VkDescriptorSet set,
                       VkImageView color, VkExtent2D extent) const {
  VkRenderingAttachmentInfo attachment{
      VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  attachment.imageView = color;
  attachment.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
  attachment.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
  attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
  VkRenderingInfo render{VK_STRUCTURE_TYPE_RENDERING_INFO};
  render.renderArea.extent = extent;
  render.layerCount = 1;
  render.colorAttachmentCount = 1;
  render.pColorAttachments = &attachment;
  vkCmdBeginRendering(cmd, &render);
  VkViewport viewport{
      0, float(extent.height), float(extent.width), -float(extent.height), 0,
      1};
  vkCmdSetViewport(cmd, 0, 1, &viewport);
  vkCmdSetScissor(cmd, 0, 1, &render.renderArea);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1,
                          &set, 0, nullptr);
}
void DebugLines::recordWireframe(
    VkCommandBuffer cmd, VkDescriptorSet set, VkImageView color,
    VkExtent2D extent, VkExtent2D output, const std::array<float, 16> &camera,
    std::span<const Draw> draws, const Wireframe &settings,
    uint32_t vertexStride, uint32_t instanceStride, const CameraWork* work, unsigned slot,
    float edgeMode, float creaseCosine) const {
  if (!wireframe_ || !cmd || !set || !color || !extent.width ||
      !extent.height || !output.width || !output.height)
    throw std::invalid_argument("Invalid wireframe target");
  struct WirePush {
    std::array<float, 16> camera;
    std::array<float, 4> extent, color;
    std::array<uint32_t, 4> control;
    std::array<float, 4> edges;
  };
  static_assert(sizeof(WirePush) == 128);
  begin(cmd, set, color, extent);
  WirePush push{
      camera,
      {float(output.width), float(output.height), settings.width,
       settings.depthBias},
      settings.color,
      {0, vertexStride, instanceStride, uint32_t(settings.depthTest)},
      {edgeMode,creaseCosine,0,0}};
  if (work) {
    vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(push), &push);
    const auto batches=work->batches(slot);
    for(size_t i=0;i<batches.size();++i)
      vkCmdDrawIndirectCount(cmd, work->commands(slot),
          VkDeviceSize(batches[i].firstCommand)*sizeof(VkDrawIndexedIndirectCommand),
          work->counts(slot), VkDeviceSize(batches[i].countIndex)*sizeof(uint32_t), batches[i].maxCommands,
          sizeof(VkDrawIndexedIndirectCommand));
  } else for (const auto &draw : draws) {
    // Keep signed gl_VertexIndex arithmetic bounded, including huge meshes.
    for (uint32_t first = 0; first < draw.indexCount;) {
      const uint32_t count = std::min(draw.indexCount - first, 1048575u);
      push.control[0] = draw.firstIndex + first;
      vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_VERTEX_BIT, 0,
                         sizeof(push), &push);
      vkCmdDraw(cmd, count * 6, draw.instanceCount, 0, draw.firstInstance);
      first += count;
    }
  }
  vkCmdEndRendering(cmd);
}
} // namespace ovr::detail
