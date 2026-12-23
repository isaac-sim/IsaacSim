// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "source_raster.h"
#include "coverage_source_vert.h"
#include "coverage_source_legacy_vert.h"
#include "coverage_source_frag.h"
#include "coverage_source_legacy_frag.h"
#include <ovr/detail/camera_depth.h>
#include <cmath>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY || r==VK_ERROR_OUT_OF_DEVICE_MEMORY || r==VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Aggregate source raster allocation/pipeline unavailable");
  if(r!=VK_SUCCESS)throw std::runtime_error("Aggregate source Vulkan error "+std::to_string(r));
}
struct Push {std::array<float,16> matrix;uint32_t firstDraw{},reserved[3]{};};
}
CoverageSourceRaster::CoverageSourceRaster(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache,
    VkDescriptorSetLayout lighting,VkDescriptorSetLayout materials,std::array<VkFormat,2> colors,
    bool split,bool common):device_(device),split_(split) {
  VkShaderModule modules[2]{};
  try {
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);limits_=properties.limits;
    VkPhysicalDeviceVulkan12Features f12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceVulkan11Features f11{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES};f11.pNext=&f12;
    VkPhysicalDeviceFeatures2 features{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};features.pNext=&f11;
    vkGetPhysicalDeviceFeatures2(physical,&features);
    if(!f11.shaderDrawParameters || !f12.drawIndirectCount || !features.features.multiDrawIndirect ||
       !features.features.drawIndirectFirstInstance || limits_.maxPushConstantsSize<sizeof(Push))
      throw ComputeProgram::Unavailable("Aggregate source indirect draw features unavailable");
    if(!lighting || !materials || colors[0]==VK_FORMAT_UNDEFINED)
      throw std::invalid_argument("Invalid aggregate source raster layouts/targets");
    const uint32_t colorCount=colors[1]==VK_FORMAT_UNDEFINED?1:2;
    for(auto format:std::span(colors.data(),colorCount)) {
      VkFormatProperties p;vkGetPhysicalDeviceFormatProperties(physical,format,&p);
      if(!(p.optimalTilingFeatures&VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT))
        throw ComputeProgram::Unavailable("Aggregate source color attachment unsupported");
    }
    std::array<VkDescriptorSetLayoutBinding,BindingCount> bindings;
    for(unsigned i=0;i<BindingCount;++i)bindings[i]={i,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_VERTEX_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount=BindingCount;dl.pBindings=bindings.data();check(vkCreateDescriptorSetLayout(device,&dl,nullptr,&descriptors_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,BindingCount*3};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=3;pool.poolSizeCount=1;pool.pPoolSizes=&size;check(vkCreateDescriptorPool(device,&pool,nullptr,&pool_));
    const VkDescriptorSetLayout slots[]{descriptors_,descriptors_,descriptors_};
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=pool_;allocate.descriptorSetCount=3;allocate.pSetLayouts=slots;
    check(vkAllocateDescriptorSets(device,&allocate,sets_.data()));
    const VkDescriptorSetLayout layouts[]{lighting,materials,descriptors_};
    const VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT,0,sizeof(Push)};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount=3;layout.pSetLayouts=layouts;layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device,&layout,nullptr,&layout_));
    const std::span<const uint32_t> code[]{common?std::span<const uint32_t>(coverage_source_vert_spv):coverage_source_legacy_vert_spv,
        common?std::span<const uint32_t>(coverage_source_frag_spv):coverage_source_legacy_frag_spv};
    VkPipelineShaderStageCreateInfo stages[2]{};
    for(unsigned i=0;i<2;++i) {
      VkShaderModuleCreateInfo module{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};module.codeSize=code[i].size_bytes();module.pCode=code[i].data();
      check(vkCreateShaderModule(device,&module,nullptr,&modules[i]));
      stages[i]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module=modules[i];stages[i].pName="main";
    }
    const VkVertexInputBindingDescription vertexBindings[]{
        {0,split?12u:44u,VK_VERTEX_INPUT_RATE_VERTEX},{1,20,VK_VERTEX_INPUT_RATE_VERTEX}};
    const VkVertexInputAttributeDescription attributes[]{
        {0,0,VK_FORMAT_R32G32B32_SFLOAT,0},
        {1,split?1u:0u,VK_FORMAT_R32G32B32_SFLOAT,split?0u:12u},
        {10,split?1u:0u,VK_FORMAT_R32G32_SFLOAT,split?12u:36u}};
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount=split?2:1;vi.pVertexBindingDescriptions=vertexBindings;
    vi.vertexAttributeDescriptionCount=3;vi.pVertexAttributeDescriptions=attributes;
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};ia.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};viewport.viewportCount=viewport.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode=VK_POLYGON_MODE_FILL;raster.lineWidth=1;raster.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};ms.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable=depth.depthWriteEnable=VK_TRUE;depth.depthCompareOp=VK_COMPARE_OP_GREATER;
    VkPipelineColorBlendAttachmentState attachments[2]{};for(auto& a:attachments)a.colorWriteMask=0xf;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount=colorCount;blend.pAttachments=attachments;
    const VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};dynamic.dynamicStateCount=2;dynamic.pDynamicStates=states;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount=colorCount;rendering.pColorAttachmentFormats=colors.data();rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo p{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    p.pNext=&rendering;p.stageCount=2;p.pStages=stages;p.pVertexInputState=&vi;p.pInputAssemblyState=&ia;p.pViewportState=&viewport;
    p.pRasterizationState=&raster;p.pMultisampleState=&ms;p.pDepthStencilState=&depth;p.pColorBlendState=&blend;
    p.pDynamicState=&dynamic;p.layout=layout_;check(vkCreateGraphicsPipelines(device,cache,1,&p,nullptr,&pipeline_));
  }catch(...){for(auto m:modules)vkDestroyShaderModule(device,m,nullptr);destroy();throw;}
  for(auto m:modules)vkDestroyShaderModule(device,m,nullptr);
}
CoverageSourceRaster::~CoverageSourceRaster(){destroy();}
void CoverageSourceRaster::destroy() {
  vkDestroyPipeline(device_,pipeline_,nullptr);vkDestroyPipelineLayout(device_,layout_,nullptr);
  vkDestroyDescriptorPool(device_,pool_,nullptr);vkDestroyDescriptorSetLayout(device_,descriptors_,nullptr);
}
void CoverageSourceRaster::prepare(unsigned slot,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,
    CoverageCapture::Geometry geometry,Limits l) {
  auto& f=frames_.at(slot);f.ready=false;
  if(!l.instances || !l.nodes || l.instances>(1u<<20) || l.nodes>(1u<<20) ||
     l.drawsPerBatch>limits_.maxDrawIndirectCount || !geometry.vertices || !geometry.indices ||
     geometry.positionOffset%4 || geometry.attributeOffset%4 || geometry.indexOffset%4)
    throw std::invalid_argument("Invalid aggregate source raster geometry/limits");
  const CoverageFootprintWork::Limits work{0,l.nodes,l.instances,0,l.sources,0,l.drawsPerBatch};
  const auto sizes=CoverageFootprintWork::bufferBytes(work);
  const VkDeviceSize bytes[]{VkDeviceSize(l.instances)*sizeof(Instance),VkDeviceSize(l.nodes)*sizeof(CoverageCapture::Prototype),
      sizes[CoverageFootprintWork::Commands],sizes[CoverageFootprintWork::ControlBuffer]};
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>limits_.maxStorageBufferRange ||
       b.offset%limits_.minStorageBufferOffsetAlignment || b.offset%4 || b.offset>UINT64_MAX-b.range ||
       (i==Instances && b.range!=bytes[i]))throw std::invalid_argument("Invalid aggregate source descriptor");
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=sets_[slot];w.dstBinding=i;
    w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.descriptorCount=1;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);f={buffers,geometry,l,true};
}
void CoverageSourceRaster::draw(VkCommandBuffer cmd,unsigned slot,VkDescriptorSet lighting,VkDescriptorSet materials,
    std::span<const float,16> matrix) const {
  const auto& f=frames_.at(slot);
  if(!cmd || !f.ready || !lighting || !materials || !std::all_of(matrix.begin(),matrix.end(),[](float x){return std::isfinite(x);}))
    throw std::invalid_argument("Invalid aggregate source raster draw");
  const VkDescriptorSet sets[]{lighting,materials,sets_[slot]};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline_);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,layout_,0,3,sets,0,nullptr);
  const VkBuffer vertices[]{f.geometry.vertices,f.geometry.vertices};
  const VkDeviceSize offsets[]{f.geometry.positionOffset,f.geometry.attributeOffset};
  vkCmdBindVertexBuffers(cmd,0,split_?2:1,vertices,offsets);
  vkCmdBindIndexBuffer(cmd,f.geometry.indices,f.geometry.indexOffset,VK_INDEX_TYPE_UINT32);
  Push push;std::copy(matrix.begin(),matrix.end(),push.matrix.begin());push.matrix=reverseCameraDepth(push.matrix);
  for(uint32_t first=0,batch=0;first<f.limits.sources;first+=f.limits.drawsPerBatch,++batch) {
    push.firstDraw=first;vkCmdPushConstants(cmd,layout_,VK_SHADER_STAGE_VERTEX_BIT,0,sizeof(push),&push);
    const auto commands=f.buffers[Commands],control=f.buffers[Control];
    vkCmdDrawIndexedIndirectCount(cmd,commands.buffer,commands.offset+VkDeviceSize(first)*sizeof(CoverageFootprintWork::SourceDraw),
        control.buffer,control.offset+sizeof(CoverageFootprintWork::Control)+batch*4,
        std::min(f.limits.drawsPerBatch,f.limits.sources-first),sizeof(CoverageFootprintWork::SourceDraw));
  }
}
} // namespace ovr::detail
