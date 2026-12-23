// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "edge_compact.h"
#include "edge_compact_comp.h"
#include <stdexcept>
namespace ovr::detail {
namespace { void check(VkResult r) { if(r!=VK_SUCCESS) throw std::runtime_error("Edge compaction Vulkan failure"); } }
EdgeCompact::EdgeCompact(VkDevice device):device_(device) {
  VkShaderModule module{};
  try {
    VkDescriptorSetLayoutBinding bindings[4]{};
    for(uint32_t i=0;i<4;++i) bindings[i]={i,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    info.bindingCount=4;info.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&info,nullptr,&setLayout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,12};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=3;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=pool_;allocate.descriptorSetCount=1;allocate.pSetLayouts=&setLayout_;
    for(auto &set:sets_) check(vkAllocateDescriptorSets(device_,&allocate,&set));
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,20};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount=1;layout.pSetLayouts=&setLayout_;layout.pushConstantRangeCount=1;layout.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device_,&layout,nullptr,&layout_));
    VkShaderModuleCreateInfo shader{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shader.codeSize=sizeof(edge_compact_comp_spv);shader.pCode=edge_compact_comp_spv;
    check(vkCreateShaderModule(device_,&shader,nullptr,&module));
    VkComputePipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipeline.layout=layout_;pipeline.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    pipeline.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;pipeline.stage.module=module;pipeline.stage.pName="main";
    const VkSpecializationMapEntry entry{0,0,sizeof(uint32_t)};
    for(uint32_t stage=0;stage<pipelines_.size();++stage) {
      const VkSpecializationInfo specialization{1,&entry,sizeof(stage),&stage};
      pipeline.stage.pSpecializationInfo=&specialization;
      check(vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&pipeline,nullptr,&pipelines_[stage]));
    }
    vkDestroyShaderModule(device_,module,nullptr);
  } catch(...) { if(module)vkDestroyShaderModule(device_,module,nullptr);destroy();throw; }
}
void EdgeCompact::destroy() {
  for(auto pipeline:pipelines_)if(pipeline)vkDestroyPipeline(device_,pipeline,nullptr);
  if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
  if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(setLayout_)vkDestroyDescriptorSetLayout(device_,setLayout_,nullptr);
}
EdgeCompact::~EdgeCompact(){destroy();}
void EdgeCompact::prepare(unsigned slot,const std::array<VkDescriptorBufferInfo,4>& buffers) {
  VkWriteDescriptorSet writes[4]{};
  for(uint32_t i=0;i<4;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=sets_.at(slot);
    writes[i].dstBinding=i;writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,4,writes,0,nullptr);
}
void EdgeCompact::record(VkCommandBuffer cmd,unsigned slot,std::span<const std::array<uint32_t,3>> ranges,float cosine,bool unique) {
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,layout_,0,1,&sets_.at(slot),0,nullptr);
  struct Push { uint32_t first,count;float cosine;uint32_t unique,countIndex; };
  auto dependency=[&](bool final) {
    VkMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    barrier.srcStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    barrier.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
    barrier.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    barrier.dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    if(final)barrier.dstStageMask|=VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};info.memoryBarrierCount=1;info.pMemoryBarriers=&barrier;
    vkCmdPipelineBarrier2(cmd,&info);
  };
  for(const auto &range:ranges) {
    Push push{range[0],range[1],cosine,uint32_t(unique),range[2]};
    vkCmdPushConstants(cmd,layout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
    const uint32_t blocks=(range[1]+255)/256;
    if(blocks==1) {
      vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelines_[3]);
      vkCmdDispatch(cmd,1,1,1);
    } else {
      for(unsigned stage=0;stage<3;++stage) {
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelines_[stage]);
        const uint32_t x=blocks<4096?blocks:4096;
        vkCmdDispatch(cmd,stage==1?1:x,stage==1?1:(blocks+x-1)/x,1);
        if(stage<2)dependency(false);
      }
    }
    // Reusing scratch for another topology needs both WAR and RAW ordering.
    dependency(true);
  }
}
}
