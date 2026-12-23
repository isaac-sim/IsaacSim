// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "radiance.h"
#include "coverage_radiance_comp.h"
#include <ovr/detail/cluster.h>
#include <ovr/scene.h>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY||r==VK_ERROR_OUT_OF_DEVICE_MEMORY)
    throw ComputeProgram::Unavailable("Coverage radiance allocation unavailable");
  if(r!=VK_SUCCESS)throw std::runtime_error("Coverage radiance Vulkan error "+std::to_string(r));
}
void dependency(VkCommandBuffer cmd) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&b,0,nullptr,0,nullptr);
}
bool overlap(VkDescriptorBufferInfo a,VkDescriptorBufferInfo b) {
  return a.buffer==b.buffer&&a.offset<b.offset+b.range&&b.offset<a.offset+a.range;
}
}
std::array<VkDeviceSize,CoverageRadiance::BindingCount> CoverageRadiance::bufferBytes(Limits l) {
  if(l.footprints>(1u<<24)||l.cuts>(1u<<24)||l.nodes>(1u<<24)||l.instances>(1u<<24)||l.lights>65535||
     !l.cells||l.cells>(1u<<24)||l.lightIndices>(1u<<26))
    throw std::invalid_argument("Invalid coverage radiance limits");
  const auto n=[](uint32_t x){return VkDeviceSize(std::max(1u,x));};
  return {n(l.footprints)*sizeof(CoverageFootprintWork::Footprint),sizeof(CoverageFootprintWork::Control),
      n(l.cuts)*sizeof(CoverageHierarchyWork::Cut),n(l.nodes)*sizeof(geometry::HierarchyNode),
      n(l.instances)*sizeof(Instance),n(l.lights)*sizeof(LightRecord),n(l.footprints)*16,16,
      (VkDeviceSize(l.cells)*2+(l.cells+255)/256)*4,n(l.lightIndices)*4};
}
CoverageRadiance::CoverageRadiance(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache):device_(device) {
  try {
    VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);const auto& l=properties.limits;
    if(l.maxComputeWorkGroupInvocations<64||l.maxComputeWorkGroupSize[0]<64||l.maxComputeSharedMemorySize<2048||
       l.maxBoundDescriptorSets<2||l.maxPushConstantsSize<32||l.maxPerStageDescriptorStorageBuffers<BindingCount||
       l.maxDescriptorSetStorageBuffers<BindingCount||l.maxPerStageDescriptorUniformBuffers<2||l.maxDescriptorSetUniformBuffers<2||
       l.maxPerStageResources<BindingCount+2)
      throw ComputeProgram::Unavailable("Coverage radiance device limits");
    const VkDescriptorSetLayoutBinding bindings[]{{0,VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {1,VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr}};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};layout.bindingCount=2;layout.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device,&layout,nullptr,&lighting_));
    const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,6};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};pool.maxSets=3;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device,&pool,nullptr,&pool_));
    const VkDescriptorSetLayout layouts[]{lighting_,lighting_,lighting_};
    VkDescriptorSetAllocateInfo a{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};a.descriptorPool=pool_;a.descriptorSetCount=3;a.pSetLayouts=layouts;
    check(vkAllocateDescriptorSets(device,&a,sets_.data()));
    program_=std::make_unique<ComputeProgram>(physical,device,coverage_radiance_comp_spv,2,32,BindingCount,cache,lighting_);
  } catch(...){destroy();throw;}
}
CoverageRadiance::~CoverageRadiance(){destroy();}
void CoverageRadiance::destroy(){program_.reset();vkDestroyDescriptorPool(device_,pool_,nullptr);vkDestroyDescriptorSetLayout(device_,lighting_,nullptr);}
void CoverageRadiance::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,
    VkDescriptorBufferInfo lighting,VkDescriptorBufferInfo clusters,Limits l) {
  auto& f=frames_.at(frame);f.ready=false;const auto bytes=bufferBytes(l);const auto& limits=program_->limits;
  if((uint64_t(l.footprints)+1)/2>uint64_t(std::min(65535u,limits.maxComputeWorkGroupCount[0]))*limits.maxComputeWorkGroupCount[1])
    throw ComputeProgram::Unavailable("Coverage radiance dispatch limits");
  // The matrices follow ovr::Lighting in the normal frame block. Even though
  // this shader does not use them, bind the entire declared UBO consistently.
  const std::array uniforms{lighting,clusters};
  for(unsigned i=0;i<2;++i) {
    const auto b=uniforms[i];
    if(!b.buffer||b.range<(i?sizeof(ClusterParams):sizeof(Lighting)+128)||b.range>limits.maxUniformBufferRange||
       b.offset%limits.minUniformBufferOffsetAlignment||b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage radiance uniform buffer");
  }
  for(unsigned i=0;i<BindingCount;++i) {
    const auto b=buffers[i];
    if(!b.buffer||b.range<bytes[i]||b.range>limits.maxStorageBufferRange||b.offset%4||
       b.offset%limits.minStorageBufferOffsetAlignment||b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage radiance buffer");
  }
  for(unsigned i:{unsigned(Control),unsigned(Radiance),unsigned(Dispatch)}) {
    for(unsigned j=0;j<BindingCount;++j)if(i!=j&&overlap(buffers[i],buffers[j]))
      throw std::invalid_argument("Aliased coverage radiance output");
    for(const auto b:uniforms)if(overlap(buffers[i],b))throw std::invalid_argument("Aliased coverage radiance uniform");
  }
  std::array<VkWriteDescriptorSet,BindingCount+2> writes{};
  for(unsigned i=0;i<writes.size();++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.descriptorCount=1;
    w.dstSet=i>=BindingCount?sets_[frame]:program_->sets[frame];w.dstBinding=i>=BindingCount?i-BindingCount:i;
    w.descriptorType=i>=BindingCount?VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    w.pBufferInfo=i>=BindingCount?&uniforms[i-BindingCount]:&buffers[i];
  }
  vkUpdateDescriptorSets(device_,writes.size(),writes.data(),0,nullptr);f={buffers,l,true};
}
void CoverageRadiance::record(VkCommandBuffer cmd,unsigned frame) {
  const auto& f=frames_.at(frame);const auto& l=f.limits;if(!cmd||!f.ready)throw std::logic_error("Unprepared coverage radiance");
  const std::array<uint32_t,8> push{l.footprints,l.cuts,l.nodes,l.instances,l.lights,
      std::min(65535u,program_->limits.maxComputeWorkGroupCount[0]),l.cells,l.lightIndices};
  dependency(cmd);const VkDescriptorSet sets[]{program_->sets[frame],sets_[frame]};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_->layout,0,2,sets,0,nullptr);
  vkCmdPushConstants(cmd,program_->layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push.data());
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_->pipelines[0]);vkCmdDispatch(cmd,1,1,1);dependency(cmd);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_->pipelines[1]);
  vkCmdDispatchIndirect(cmd,f.buffers[Dispatch].buffer,f.buffers[Dispatch].offset);dependency(cmd);
}
} // namespace ovr::detail
