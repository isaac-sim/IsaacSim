// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "software_depth_capture.h"
#include "software_depth_capture_vert.h"
#include "software_depth_capture_frag.h"
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if(result!=VK_SUCCESS)
    throw std::runtime_error("Software depth capture Vulkan error " + std::to_string(result));
}
VkShaderModule shader(VkDevice device,const uint32_t *code,size_t bytes) {
  VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  info.codeSize=bytes;info.pCode=code;
  VkShaderModule result{};
  check(vkCreateShaderModule(device,&info,nullptr,&result));
  return result;
}
}
SoftwareDepthCapture::SoftwareDepthCapture(VkDevice device,VkDescriptorSetLayout scene,
                                           VkDescriptorSetLayout textures,
                                           VkPipelineCache pipelineCache):device_(device) {
  if(!device || !scene || !textures)
    throw std::invalid_argument("Software depth capture needs scene and texture layouts");
  VkShaderModule vertex{},fragment{};
  try {
    const VkDescriptorSetLayout sets[]{scene,textures};
    const VkPushConstantRange push{VK_SHADER_STAGE_FRAGMENT_BIT,0,80};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount=2;layout.pSetLayouts=sets;
    layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device_,&layout,nullptr,&layout_));
    vertex=shader(device_,software_depth_capture_vert_spv,
                  sizeof(software_depth_capture_vert_spv));
    fragment=shader(device_,software_depth_capture_frag_spv,
                    sizeof(software_depth_capture_frag_spv));
    VkPipelineShaderStageCreateInfo stages[2]{};
    stages[0]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stages[0].stage=VK_SHADER_STAGE_VERTEX_BIT;stages[0].module=vertex;stages[0].pName="main";
    stages[1]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stages[1].stage=VK_SHADER_STAGE_FRAGMENT_BIT;stages[1].module=fragment;stages[1].pName="main";
    VkPipelineVertexInputStateCreateInfo input{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount=1;viewport.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode=VK_POLYGON_MODE_FILL;raster.cullMode=VK_CULL_MODE_NONE;
    raster.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE;raster.lineWidth=1;
    VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable=VK_TRUE;depth.depthWriteEnable=VK_TRUE;
    depth.depthCompareOp=VK_COMPARE_OP_ALWAYS;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    const VkDynamicState dynamicStates[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount=2;dynamic.pDynamicStates=dynamicStates;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pipeline.pNext=&rendering;pipeline.stageCount=2;pipeline.pStages=stages;
    pipeline.pVertexInputState=&input;pipeline.pInputAssemblyState=&assembly;
    pipeline.pViewportState=&viewport;pipeline.pRasterizationState=&raster;
    pipeline.pMultisampleState=&multisample;pipeline.pDepthStencilState=&depth;
    pipeline.pColorBlendState=&blend;pipeline.pDynamicState=&dynamic;
    pipeline.layout=layout_;
    check(vkCreateGraphicsPipelines(device_,pipelineCache,1,&pipeline,nullptr,&pipeline_));
    vkDestroyShaderModule(device_,fragment,nullptr);
    vkDestroyShaderModule(device_,vertex,nullptr);
  } catch(...) {
    if(fragment)vkDestroyShaderModule(device_,fragment,nullptr);
    if(vertex)vkDestroyShaderModule(device_,vertex,nullptr);
    if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
    if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
    throw;
  }
}
SoftwareDepthCapture::~SoftwareDepthCapture() {
  if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
  if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
}
void SoftwareDepthCapture::record(VkCommandBuffer cmd,VkDescriptorSet scene,
    VkDescriptorSet textures,VkImageView layer,uint32_t width,uint32_t height,
    VkRect2D region,const std::array<float,16>& inverseViewProjection) const {
  if(!region.extent.width || !region.extent.height)return;
  if(!cmd || !scene || !textures || !layer || !width || !height ||
     region.offset.x<0 || region.offset.y<0 ||
     uint64_t(region.offset.x)+region.extent.width>width ||
     uint64_t(region.offset.y)+region.extent.height>height)
    throw std::invalid_argument("Invalid software depth capture region");
  const VkViewport viewport{0,float(height),float(width),-float(height),0,1};
  vkCmdSetViewport(cmd,0,1,&viewport);
  vkCmdSetScissor(cmd,0,1,&region);
  VkRenderingAttachmentInfo attachment{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  attachment.imageView=layer;
  attachment.imageLayout=VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  attachment.loadOp=VK_ATTACHMENT_LOAD_OP_LOAD;
  attachment.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea=region;rendering.layerCount=1;
  rendering.pDepthAttachment=&attachment;
  vkCmdBeginRendering(cmd,&rendering);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline_);
  const VkDescriptorSet sets[]{scene,textures};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,layout_,0,2,sets,0,nullptr);
  struct Push {std::array<float,16> inverse;std::array<float,4> extent;};
  const Push push{inverseViewProjection,{float(width),float(height),0,0}};
  static_assert(sizeof(push)==80);
  vkCmdPushConstants(cmd,layout_,VK_SHADER_STAGE_FRAGMENT_BIT,0,sizeof(push),&push);
  vkCmdDraw(cmd,3,1,0,0);
  vkCmdEndRendering(cmd);
}
} // namespace ovr::detail
