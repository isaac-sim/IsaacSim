// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "raster.h"
#include "coverage_proxy_vert.h"
#include "coverage_proxy_frag.h"
#include "coverage_field_proxy_frag.h"
#include <algorithm>
#include <cmath>
#include <ovr/detail/camera_depth.h>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY || r==VK_ERROR_OUT_OF_DEVICE_MEMORY || r==VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Coverage raster allocation/pipeline unavailable");
  if(r!=VK_SUCCESS)throw std::runtime_error("Coverage raster Vulkan error "+std::to_string(r));
}
} // namespace
CoverageRaster::CoverageRaster(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache,
    VkDescriptorSetLayout lighting,std::array<VkFormat,2> colors,VkSampleCountFlagBits samples,bool field) :device_(device),lightField_(field) {
  VkShaderModule modules[2]{};
  try {
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);limits_=properties.limits;
    if(!lighting || (samples!=VK_SAMPLE_COUNT_1_BIT && samples!=VK_SAMPLE_COUNT_4_BIT))
      throw std::invalid_argument("Invalid coverage raster configuration");
    const uint32_t colorCount=colors[1]==VK_FORMAT_UNDEFINED?1:2;
    for(auto format:std::span(colors.data(),colorCount)) {
      VkFormatProperties p;vkGetPhysicalDeviceFormatProperties(physical,format,&p);
      if(!(p.optimalTilingFeatures&VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BLEND_BIT))
        throw ComputeProgram::Unavailable("Coverage color target does not support blending");
    }
    std::vector<VkDescriptorSetLayoutBinding> bindings(BufferCount+(field?5:3));
    for(unsigned i=0;i<bindings.size();++i)bindings[i]={i,i<BufferCount?VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:
      VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VkShaderStageFlags(i<BufferCount?VK_SHADER_STAGE_VERTEX_BIT:VK_SHADER_STAGE_FRAGMENT_BIT),nullptr};
    if(field)bindings[10]={10,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_FRAGMENT_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount=bindings.size();dl.pBindings=bindings.data();check(vkCreateDescriptorSetLayout(device,&dl,nullptr,&descriptors_));
    const VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,(BufferCount+unsigned(field))*3},
      {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,field?12u:9u}};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=3;pool.poolSizeCount=2;pool.pPoolSizes=sizes;check(vkCreateDescriptorPool(device,&pool,nullptr,&pool_));
    const VkDescriptorSetLayout layouts[]{descriptors_,descriptors_,descriptors_};
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=pool_;allocate.descriptorSetCount=3;allocate.pSetLayouts=layouts;
    check(vkAllocateDescriptorSets(device,&allocate,sets_.data()));
    const VkDescriptorSetLayout prefix[]{lighting,descriptors_};
    const VkPushConstantRange push{VK_SHADER_STAGE_VERTEX_BIT,0,64};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount=2;layout.pSetLayouts=prefix;layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device,&layout,nullptr,&layout_));
    const std::span<const uint32_t> code[]{coverage_proxy_vert_spv,field?std::span<const uint32_t>(coverage_field_proxy_frag_spv):std::span<const uint32_t>(coverage_proxy_frag_spv)};
    VkPipelineShaderStageCreateInfo stages[2]{};
    for(unsigned i=0;i<2;++i) {
      VkShaderModuleCreateInfo m{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};m.codeSize=code[i].size_bytes();m.pCode=code[i].data();
      check(vkCreateShaderModule(device,&m,nullptr,&modules[i]));stages[i]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;stages[i].module=modules[i];stages[i].pName="main";
    }
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};ia.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};viewport.viewportCount=viewport.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode=VK_POLYGON_MODE_FILL;raster.lineWidth=1;raster.cullMode=VK_CULL_MODE_NONE;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};ms.rasterizationSamples=samples;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable=VK_TRUE;depth.depthCompareOp=VK_COMPARE_OP_GREATER;
    VkPipelineColorBlendAttachmentState attachments[2]{};
    for(auto& a:attachments) {
      a.colorWriteMask=0xf;a.blendEnable=VK_TRUE;a.srcColorBlendFactor=VK_BLEND_FACTOR_SRC_ALPHA;
      a.dstColorBlendFactor=VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;a.colorBlendOp=VK_BLEND_OP_ADD;
      a.srcAlphaBlendFactor=VK_BLEND_FACTOR_ONE;a.dstAlphaBlendFactor=VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;a.alphaBlendOp=VK_BLEND_OP_ADD;
    }
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount=colorCount;blend.pAttachments=attachments;
    const VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};dynamic.dynamicStateCount=2;dynamic.pDynamicStates=states;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount=colorCount;rendering.pColorAttachmentFormats=colors.data();rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo p{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    p.pNext=&rendering;p.stageCount=2;p.pStages=stages;p.pVertexInputState=&vi;p.pInputAssemblyState=&ia;p.pViewportState=&viewport;
    p.pRasterizationState=&raster;p.pMultisampleState=&ms;p.pDepthStencilState=&depth;p.pColorBlendState=&blend;p.pDynamicState=&dynamic;p.layout=layout_;
    check(vkCreateGraphicsPipelines(device,cache,1,&p,nullptr,&pipeline_));
  } catch(...) {for(auto module:modules)vkDestroyShaderModule(device,module,nullptr);destroy();throw;}
  for(auto module:modules)vkDestroyShaderModule(device,module,nullptr);
}
CoverageRaster::~CoverageRaster(){destroy();}
void CoverageRaster::destroy() {
  vkDestroyPipeline(device_,pipeline_,nullptr);vkDestroyPipelineLayout(device_,layout_,nullptr);
  vkDestroyDescriptorPool(device_,pool_,nullptr);vkDestroyDescriptorSetLayout(device_,descriptors_,nullptr);
}
void CoverageRaster::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BufferCount>& buffers,
    const std::array<VkDescriptorImageInfo,3>& images,VkDescriptorImageInfo field,VkDescriptorBufferInfo fieldState) {
  ready_.at(frame)=false;std::array<VkWriteDescriptorSet,BufferCount+5> writes{};
  const unsigned count=BufferCount+(lightField_?5:3);
  for(unsigned i=0;i<count;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=sets_[frame];w.dstBinding=i;w.descriptorCount=1;
    if(i<BufferCount || i==10) {
      const auto& b=i==10?fieldState:buffers[i];
      if(!b.buffer || !b.range || b.range>limits_.maxStorageBufferRange || b.offset%limits_.minStorageBufferOffsetAlignment ||
          b.offset>UINT64_MAX-b.range)throw std::invalid_argument("Invalid coverage raster buffer");
      w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&b;
    } else {
      const auto& image=i==9?field:images[i-BufferCount];
      if(!image.imageView || !image.sampler || (image.imageLayout!=VK_IMAGE_LAYOUT_GENERAL &&
          image.imageLayout!=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL))throw std::invalid_argument("Invalid coverage raster image");
      w.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;w.pImageInfo=&image;
    }
  }
  vkUpdateDescriptorSets(device_,count,writes.data(),0,nullptr);ready_[frame]=true;
}
void CoverageRaster::draw(VkCommandBuffer cmd,unsigned frame,VkDescriptorSet lighting,std::span<const float,16> matrix,
    VkDescriptorBufferInfo control) const {
  if(!cmd || !ready_.at(frame) || !lighting || !control.buffer || control.range<sizeof(VkDrawIndirectCommand) ||
      control.offset%4 || control.offset>UINT64_MAX-control.range ||
      !std::all_of(matrix.begin(),matrix.end(),[](float v){return std::isfinite(v);}))
    throw std::invalid_argument("Invalid coverage raster draw");
  const VkDescriptorSet sets[]{lighting,sets_[frame]};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline_);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,layout_,0,2,sets,0,nullptr);
  std::array<float,16> forward;std::copy(matrix.begin(),matrix.end(),forward.begin());
  const auto reversed=reverseCameraDepth(forward);
  vkCmdPushConstants(cmd,layout_,VK_SHADER_STAGE_VERTEX_BIT,0,64,reversed.data());
  vkCmdDrawIndirect(cmd,control.buffer,control.offset,1,sizeof(VkDrawIndirectCommand));
}
} // namespace ovr::detail
