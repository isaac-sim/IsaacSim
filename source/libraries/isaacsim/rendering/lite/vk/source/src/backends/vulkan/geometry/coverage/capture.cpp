// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "capture.h"
#include "coverage_capture_comp.h"
#include "coverage_capture_vert.h"
#include "coverage_capture_frag.h"
#include "coverage_surface_vert.h"
#include "coverage_surface_frag.h"
#include "coverage_clear_vert.h"
#include <algorithm>
#include <cstddef>
#include <ovr/scene.h>
#include <string>

namespace ovr::detail {
static_assert(sizeof(Vertex) == 44 && offsetof(Vertex, uv) == 36 && sizeof(Instance) == 208);
namespace {
void check(VkResult r) {
  if (r == VK_ERROR_OUT_OF_HOST_MEMORY || r == VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      r == VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Coverage triangle capture unavailable");
  if (r != VK_SUCCESS) throw std::runtime_error("Coverage capture Vulkan " + std::to_string(r));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER}; b.srcAccessMask = from; b.dstAccessMask = to;
  vkCmdPipelineBarrier(cmd, source, destination, 0, 1, &b, 0, nullptr, 0, nullptr);
}
bool overlap(VkDescriptorBufferInfo a, VkDescriptorBufferInfo b) {
  return a.buffer == b.buffer && a.offset < b.offset + b.range && b.offset < a.offset + a.range;
}
} // namespace
std::array<VkDeviceSize, CoverageCapture::BindingCount> CoverageCapture::bufferBytes(Limits l) {
  if (l.budget > CoverageViewCache::maxBudget || !l.slots || l.slots > CoverageViewCache::maxSlots ||
      !l.prototypes || !l.directions || !l.instances)
    throw std::invalid_argument("Invalid coverage capture limits");
  const VkDeviceSize jobs = std::max(1u, l.budget);
  return {VkDeviceSize(l.prototypes) * sizeof(Prototype), VkDeviceSize(l.directions) * 16,
          jobs * sizeof(CoverageViewCache::Job), l.slots * sizeof(CoverageViewCache::Entry),
          jobs * sizeof(View), jobs * sizeof(CoverageLayerPreparation::Capture)};
}
CoverageCapture::CoverageCapture(VkPhysicalDevice physical, VkDevice device, VkPipelineCache cache,
    VkDescriptorSetLayout materials, bool split, bool common, Output output)
    : device_(device), split_(split), output_(output) {
  std::array<VkShaderModule, 3> modules{};
  try {
    if (!materials) throw std::invalid_argument("Coverage capture requires scene material bindings");
    if(output_==Output::DiffuseSurface) {
      VkFormatProperties properties;vkGetPhysicalDeviceFormatProperties(physical,VK_FORMAT_R16G16B16A16_SFLOAT,&properties);
      if(!(properties.optimalTilingFeatures&VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT))
        throw ComputeProgram::Unavailable("Diffuse coverage capture requires RGBA16F attachments");
    }
    program_ = std::make_unique<ComputeProgram>(physical, device, coverage_capture_comp_spv,
        2, sizeof(Limits), BindingCount, cache);
    const VkDescriptorSetLayoutBinding bindings[]{
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT, nullptr}};
    VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount = 2; dl.pBindings = bindings;
    check(vkCreateDescriptorSetLayout(device, &dl, nullptr, &rasterDescriptors_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 6};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets = 3; pool.poolSizeCount = 1; pool.pPoolSizes = &size;
    check(vkCreateDescriptorPool(device, &pool, nullptr, &pool_));
    const VkDescriptorSetLayout layouts[]{rasterDescriptors_, rasterDescriptors_, rasterDescriptors_};
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = pool_; allocate.descriptorSetCount = 3; allocate.pSetLayouts = layouts;
    check(vkAllocateDescriptorSets(device, &allocate, sets_.data()));
    const VkDescriptorSetLayout rasterLayouts[]{rasterDescriptors_, materials};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = 2; layout.pSetLayouts = rasterLayouts;
    check(vkCreatePipelineLayout(device, &layout, nullptr, &layout_));
    const bool surface = output == Output::DiffuseSurface;
    const std::span<const uint32_t> code[]{coverage_clear_vert_spv,
        surface ? (common ? std::span<const uint32_t>(coverage_surface_vert_enabled_spv) : coverage_surface_vert_spv) :
                  (common ? std::span<const uint32_t>(coverage_capture_vert_enabled_spv) : coverage_capture_vert_spv),
        surface ? (common ? std::span<const uint32_t>(coverage_surface_frag_enabled_spv) : coverage_surface_frag_spv) :
                  (common ? std::span<const uint32_t>(coverage_capture_frag_enabled_spv) : coverage_capture_frag_spv)};
    for (unsigned i = 0; i < 3; ++i) {
      VkShaderModuleCreateInfo m{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      m.codeSize = code[i].size_bytes(); m.pCode = code[i].data();
      check(vkCreateShaderModule(device, &m, nullptr, &modules[i]));
    }
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    const VkVertexInputBindingDescription vertexBindings[]{
        {0, split ? 12u : 44u, VK_VERTEX_INPUT_RATE_VERTEX},
        {1, 20u, VK_VERTEX_INPUT_RATE_VERTEX}};
    const VkVertexInputAttributeDescription attributes[]{
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {10, split ? 1u : 0u, VK_FORMAT_R32G32_SFLOAT, split ? 12u : 36u},
        {1, split ? 1u : 0u, VK_FORMAT_R32G32B32_SFLOAT, split ? 0u : 12u}};
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL; raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE; raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable = depth.depthWriteEnable = VK_TRUE;
    depth.depthCompareOp = VK_COMPARE_OP_ALWAYS;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    VkPipelineColorBlendAttachmentState colorAttachments[2]{};
    blend.attachmentCount = surface ? 2 : 0; blend.pAttachments = colorAttachments;
    const VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 2; dynamic.pDynamicStates = states;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.depthAttachmentFormat = VK_FORMAT_D32_SFLOAT;
    const VkFormat formats[]{VK_FORMAT_R16G16B16A16_SFLOAT,VK_FORMAT_R16G16B16A16_SFLOAT};
    rendering.colorAttachmentCount = blend.attachmentCount; rendering.pColorAttachmentFormats = formats;
    VkPipelineShaderStageCreateInfo stages[2]{};
    for (unsigned i = 0; i < 2; ++i) {
      stages[i] = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage = i ? VK_SHADER_STAGE_FRAGMENT_BIT : VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].pName = "main"; stages[i].module = modules[i ? 2 : 0];
    }
    VkGraphicsPipelineCreateInfo p{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    p.pNext = &rendering; p.stageCount = 1; p.pStages = stages;
    p.pVertexInputState = &vi; p.pInputAssemblyState = &ia; p.pViewportState = &viewport;
    p.pRasterizationState = &raster; p.pMultisampleState = &ms; p.pDepthStencilState = &depth;
    p.pColorBlendState = &blend; p.pDynamicState = &dynamic; p.layout = layout_;
    check(vkCreateGraphicsPipelines(device, cache, 1, &p, nullptr, &clear_));
    stages[0].module = modules[1]; p.stageCount = 2;
    for(auto& attachment : colorAttachments) attachment.colorWriteMask = 0xf;
    depth.depthCompareOp = VK_COMPARE_OP_LESS;
    vi.vertexBindingDescriptionCount = split ? 2 : 1; vi.pVertexBindingDescriptions = vertexBindings;
    vi.vertexAttributeDescriptionCount = surface ? 3 : 2; vi.pVertexAttributeDescriptions = attributes;
    check(vkCreateGraphicsPipelines(device, cache, 1, &p, nullptr, &raster_));
  } catch (...) {
    for (auto module : modules) vkDestroyShaderModule(device_, module, nullptr);
    destroy(); throw;
  }
  for (auto module : modules) vkDestroyShaderModule(device_, module, nullptr);
}
CoverageCapture::~CoverageCapture() { destroy(); }
void CoverageCapture::destroy() {
  vkDestroyPipeline(device_, clear_, nullptr); vkDestroyPipeline(device_, raster_, nullptr);
  vkDestroyPipelineLayout(device_, layout_, nullptr); vkDestroyDescriptorPool(device_, pool_, nullptr);
  vkDestroyDescriptorSetLayout(device_, rasterDescriptors_, nullptr); program_.reset();
}
void CoverageCapture::prepare(unsigned frame, const std::array<VkDescriptorBufferInfo, BindingCount>& buffers,
    VkDescriptorBufferInfo instances, VkDescriptorSet materials, Geometry geometry,
    std::span<const VkImageView> targets, Limits limits, std::span<const SurfaceTarget> surfaces) {
  auto& slot = frames_.at(frame); slot.ready = false;
  const auto bytes = bufferBytes(limits); const auto& device = program_->limits;
  auto valid = [&](VkDescriptorBufferInfo b) {
    return b.buffer && b.range && b.range <= device.maxStorageBufferRange &&
        !(b.offset % device.minStorageBufferOffsetAlignment) && b.offset <= UINT64_MAX - b.range;
  };
  if (!valid(instances) || instances.range != VkDeviceSize(limits.instances) * 208 || !materials ||
      !geometry.vertices || !geometry.indices || geometry.positionOffset % 4 || geometry.attributeOffset % 4 ||
      geometry.indexOffset % 4 || targets.size() != limits.budget ||
      std::any_of(targets.begin(), targets.end(), [](auto v) { return !v; }) ||
      surfaces.size() != (output_ == Output::DiffuseSurface ? limits.budget : 0) ||
      std::any_of(surfaces.begin(), surfaces.end(), [](auto v) { return !v.albedo || !v.normal || v.albedo == v.normal; }))
    throw std::invalid_argument("Invalid coverage capture geometry/materials/targets");
  for (unsigned i = 0; i < BindingCount; ++i) {
    if (!valid(buffers[i]) || buffers[i].range < bytes[i] || overlap(buffers[i], instances))
      throw std::invalid_argument("Invalid coverage capture buffer");
    for (unsigned j = 0; j < i; ++j)
      if (overlap(buffers[i], buffers[j])) throw std::invalid_argument("Aliased coverage capture buffers");
  }
  std::array<VkWriteDescriptorSet, BindingCount + 2> writes{};
  for (unsigned i = 0; i < writes.size(); ++i) {
    auto& w = writes[i]; w = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = i < BindingCount ? program_->sets[frame] : sets_[frame];
    w.dstBinding = i < BindingCount ? i : i - BindingCount;
    w.descriptorCount = 1; w.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo = i < BindingCount ? &buffers[i] : i == BindingCount ? &buffers[Views] : &instances;
  }
  vkUpdateDescriptorSets(device_, uint32_t(writes.size()), writes.data(), 0, nullptr);
  slot = {buffers, materials, geometry, {}, {}, limits, true};
  std::copy(targets.begin(), targets.end(), slot.targets.begin());
  std::copy(surfaces.begin(), surfaces.end(), slot.surfaces.begin());
}
void CoverageCapture::record(VkCommandBuffer cmd, unsigned frame) {
  const auto& slot = frames_.at(frame);
  if (!slot.ready) throw std::logic_error("Unprepared coverage capture");
  if (!slot.limits.budget) return;
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_READ_BIT | VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  auto dispatch = [&](unsigned phase) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->pipelines[phase]);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, program_->layout, 0, 1, &program_->sets[frame], 0, nullptr);
    vkCmdPushConstants(cmd, program_->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Limits), &slot.limits);
    vkCmdDispatch(cmd, 1, 1, 1);
  };
  dispatch(0);
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT | VK_PIPELINE_STAGE_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT |
          VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT |
          VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
          VK_ACCESS_INDIRECT_COMMAND_READ_BIT | VK_ACCESS_SHADER_READ_BIT |
          VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
          VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT);
  const VkDescriptorSet sets[]{sets_[frame], slot.materials};
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0, nullptr);
  const VkBuffer vertices[]{slot.geometry.vertices, slot.geometry.vertices};
  const VkDeviceSize offsets[]{slot.geometry.positionOffset, slot.geometry.attributeOffset};
  vkCmdBindVertexBuffers(cmd, 0, split_ ? 2 : 1, vertices, offsets);
  vkCmdBindIndexBuffer(cmd, slot.geometry.indices, slot.geometry.indexOffset, VK_INDEX_TYPE_UINT32);
  const VkViewport viewport{0, 512, 512, -512, 0, 1}; const VkRect2D scissor{{0, 0}, {512, 512}};
  vkCmdSetViewport(cmd, 0, 1, &viewport); vkCmdSetScissor(cmd, 0, 1, &scissor);
  const auto& work = slot.buffers[Views];
  for (uint32_t i = 0; i < slot.limits.budget; ++i) {
    VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    depth.imageView = slot.targets[i]; depth.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD; depth.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
    rendering.renderArea = scissor; rendering.layerCount = 1; rendering.pDepthAttachment = &depth;
    std::array<VkRenderingAttachmentInfo,2> colors{};
    if(output_ == Output::DiffuseSurface) {
      const VkImageView views[]{slot.surfaces[i].albedo,slot.surfaces[i].normal};
      for(unsigned k=0;k<2;++k) {
        colors[k] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
        colors[k].imageView=views[k]; colors[k].imageLayout=VK_IMAGE_LAYOUT_GENERAL;
        colors[k].loadOp=VK_ATTACHMENT_LOAD_OP_LOAD; colors[k].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
      }
      rendering.colorAttachmentCount=2; rendering.pColorAttachments=colors.data();
    }
    vkCmdBeginRendering(cmd, &rendering);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, clear_);
    vkCmdDrawIndirect(cmd, work.buffer, work.offset + i * sizeof(View) + offsetof(View, clear), 1, sizeof(VkDrawIndirectCommand));
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, raster_);
    vkCmdDrawIndexedIndirect(cmd, work.buffer, work.offset + i * sizeof(View) + offsetof(View, draw), 1, sizeof(VkDrawIndexedIndirectCommand));
    vkCmdEndRendering(cmd);
  }
  barrier(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
  dispatch(1);
  barrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT);
}
} // namespace ovr::detail
