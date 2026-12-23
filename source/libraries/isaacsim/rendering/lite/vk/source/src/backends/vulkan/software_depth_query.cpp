// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "software_depth_query.h"
#include "software_depth_query_comp.h"
#include <algorithm>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if(result!=VK_SUCCESS)
    throw std::runtime_error("Software depth query Vulkan error " + std::to_string(result));
}
}
SoftwareDepthQuery::SoftwareDepthQuery(VkPhysicalDevice physical,VkDevice device,
    VkDescriptorSetLayout scene,VkDescriptorSetLayout textures,uint32_t frameCount)
    :device_(device) {
  if(!scene || !textures || !frameCount)
    throw std::invalid_argument("Software depth query needs scene, textures and frame slots");
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical,&properties);
  maxGroupsX_=properties.limits.maxComputeWorkGroupCount[0];
  maxGroupsY_=properties.limits.maxComputeWorkGroupCount[1];
  maxRange_=properties.limits.maxStorageBufferRange;
  if(properties.limits.maxPerStageDescriptorStorageBuffers<8 ||
     properties.limits.maxDescriptorSetStorageBuffers<8 || !maxGroupsX_ || !maxGroupsY_)
    throw std::runtime_error("Software depth query exceeds device compute limits");
  try {
    const VkDescriptorSetLayoutBinding bindings[]{
      {0,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {1,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr}};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount=2;layout.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&layout,nullptr,&layout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,frameCount*2};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=frameCount;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    sets_.resize(frameCount);
    std::vector<VkDescriptorSetLayout> layouts(frameCount,layout_);
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=pool_;allocate.descriptorSetCount=frameCount;
    allocate.pSetLayouts=layouts.data();
    check(vkAllocateDescriptorSets(device_,&allocate,sets_.data()));
    const VkDescriptorSetLayout sets[]{scene,textures,layout_};
    const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(uint32_t)};
    VkPipelineLayoutCreateInfo pipelineLayout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayout.setLayoutCount=3;pipelineLayout.pSetLayouts=sets;
    pipelineLayout.pushConstantRangeCount=1;pipelineLayout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device_,&pipelineLayout,nullptr,&pipelineLayout_));
    VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize=sizeof(software_depth_query_comp_spv);
    shader.pCode=software_depth_query_comp_spv;
    VkShaderModule module{};
    check(vkCreateShaderModule(device_,&shader,nullptr,&module));
    VkComputePipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeline.layout=pipelineLayout_;
    pipeline.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    pipeline.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;
    pipeline.stage.module=module;pipeline.stage.pName="main";
    const auto result=vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&pipeline,nullptr,&pipeline_);
    vkDestroyShaderModule(device_,module,nullptr);
    check(result);
  } catch(...) {destroy();throw;}
}
SoftwareDepthQuery::~SoftwareDepthQuery() {destroy();}
void SoftwareDepthQuery::destroy() {
  if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
  if(pipelineLayout_)vkDestroyPipelineLayout(device_,pipelineLayout_,nullptr);
  if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(layout_)vkDestroyDescriptorSetLayout(device_,layout_,nullptr);
  pipeline_=VK_NULL_HANDLE;pipelineLayout_=VK_NULL_HANDLE;
  pool_=VK_NULL_HANDLE;layout_=VK_NULL_HANDLE;
}
void SoftwareDepthQuery::record(VkCommandBuffer cmd,uint32_t slot,VkDescriptorSet scene,
    VkDescriptorSet textures,VkBuffer queries,VkBuffer results,uint32_t count) {
  if(slot>=sets_.size() || !scene || !textures || !queries || !results)
    throw std::invalid_argument("Invalid software depth query inputs");
  if(!count)return;
  if(uint64_t(count)*sizeof(Query)>maxRange_ ||
     uint64_t(count)*sizeof(Result)>maxRange_)
    throw std::runtime_error("Software depth query exceeds device storage range");
  const uint64_t groups=(uint64_t(count)+63)/64;
  const uint32_t x=uint32_t(std::min<uint64_t>(groups,maxGroupsX_));
  const uint64_t y=(groups+x-1)/x;
  if(y>maxGroupsY_)throw std::runtime_error("Software depth query dispatch exceeds device limits");
  const VkDescriptorBufferInfo buffers[]{
    {queries,0,uint64_t(count)*sizeof(Query)},
    {results,0,uint64_t(count)*sizeof(Result)}};
  VkWriteDescriptorSet writes[2]{};
  for(uint32_t i=0;i<2;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet=sets_[slot];writes[i].dstBinding=i;
    writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,2,writes,0,nullptr);
  const VkDescriptorSet inputs[]{scene,textures,sets_[slot]};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipeline_);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelineLayout_,0,3,inputs,0,nullptr);
  vkCmdPushConstants(cmd,pipelineLayout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(count),&count);
  vkCmdDispatch(cmd,x,uint32_t(y),1);
}
} // namespace ovr::detail
