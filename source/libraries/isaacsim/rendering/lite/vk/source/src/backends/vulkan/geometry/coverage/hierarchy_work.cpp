// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "hierarchy_work.h"
#include "coverage_hierarchy_work_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/scene.h>

namespace ovr::detail {
namespace {
struct Push {
  std::array<float,16> matrix;
  std::array<float,4> viewport;
  std::array<uint32_t,4> inputs,outputs,residency;
};
static_assert(sizeof(Push)==128);
std::span<const uint32_t> workCode(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);
  const auto& l=properties.limits;
  if(l.maxComputeWorkGroupInvocations<64 || l.maxComputeWorkGroupSize[0]<64 ||
     l.maxComputeSharedMemorySize<16*1024 || l.maxPushConstantsSize<sizeof(Push) ||
     l.maxBoundDescriptorSets<1 || l.maxPerStageDescriptorStorageBuffers<CoverageHierarchyWork::BindingCount ||
     l.maxDescriptorSetStorageBuffers<CoverageHierarchyWork::BindingCount)
    throw ComputeProgram::Unavailable("Coverage hierarchy work device limits");
  return coverage_hierarchy_work_comp_spv;
}
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags from,VkAccessFlags read,
             VkPipelineStageFlags to,VkAccessFlags write) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=read;b.dstAccessMask=write;
  vkCmdPipelineBarrier(cmd,from,to,0,1,&b,0,nullptr,0,nullptr);
}
}
std::array<VkDeviceSize,CoverageHierarchyWork::BindingCount>
CoverageHierarchyWork::bufferBytes(Limits l) {
  if(l.candidates>(1u<<20) || l.nodes>(1u<<20) || l.instances>(1u<<20) ||
     l.directions<5 || l.directions>4096 || l.records>(1u<<24) ||
     l.cuts>(1u<<24) || l.requests>(1u<<20) || (l.ways&&!l.epoch))
    throw std::invalid_argument("Invalid coverage hierarchy work limits");
  const auto n=[](uint32_t x){return VkDeviceSize(std::max(1u,x));};
  return {n(l.candidates)*sizeof(Candidate),n(l.nodes)*sizeof(geometry::HierarchyNode),
      n(l.instances)*sizeof(Instance),n(l.directions)*16,n(l.nodes)*sizeof(CoverageMomentTable::Range),
      n(l.records)*sizeof(CoverageMomentTable::Record),n(l.cuts)*sizeof(Cut),
      n(l.requests)*sizeof(CoverageViewCache::Request),16,CoverageMomentTable::usageBytes(l.records,l.ways),
      n(l.candidates)*4};
}
CoverageHierarchyWork::CoverageHierarchyWork(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    :device_(device),program_(physical,device,workCode(physical),2,sizeof(Push),BindingCount,cache){}
void CoverageHierarchyWork::prepare(unsigned frame,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits limits) {
  auto& s=frames_.at(frame);s.ready=false;const auto bytes=bufferBytes(limits);
  const uint32_t width=std::min(std::max(1u,limits.candidates),program_.limits.maxComputeWorkGroupCount[0]);
  if((uint64_t(limits.candidates)+width-1)/width>program_.limits.maxComputeWorkGroupCount[1] ||
     program_.limits.maxComputeSharedMemorySize<16*1024)
    throw ComputeProgram::Unavailable("Coverage hierarchy dispatch exceeds device limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
       b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment ||
       b.offset>UINT64_MAX-b.range || (i==Instances && b.range!=bytes[i]))
      throw std::invalid_argument("Invalid coverage hierarchy buffer");
  }
  for(unsigned i=Cuts;i<BindingCount;++i)for(unsigned j=0;j<i;++j) {
    const auto a=buffers[i],b=buffers[j];
    if(a.buffer==b.buffer && a.offset<b.offset+b.range && b.offset<a.offset+a.range)
      throw std::invalid_argument("Aliased coverage hierarchy output");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet=program_.sets[frame];w.dstBinding=i;w.descriptorCount=1;
    w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  s={buffers,limits,true};
}
void CoverageHierarchyWork::record(VkCommandBuffer cmd,unsigned frame,const Camera& camera) {
  const auto& s=frames_.at(frame);const auto& l=s.limits;
  const auto finite=[](float x){return std::isfinite(x);};
  if(!cmd || !s.ready || !std::all_of(camera.viewProjection.begin(),camera.viewProjection.end(),finite) ||
     !finite(camera.width) || !finite(camera.height) || !finite(camera.maxSourcePixels) ||
     !finite(camera.maxNodePixels) || camera.width<=0 || camera.height<=0 ||
     camera.maxSourcePixels<=0 || camera.maxNodePixels<=0)
    throw std::invalid_argument("Invalid coverage hierarchy recording");
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT);
  const auto bytes=bufferBytes(l);
  // Cache acquisition reads the complete bounded request span, including unused
  // records. Cuts beyond State.x are never consumed and need no initialization.
  for(unsigned b:{unsigned(Requests),unsigned(State)})
    vkCmdFillBuffer(cmd,s.buffers[b].buffer,s.buffers[b].offset,bytes[b],0);
  barrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  if(l.candidates) {
    const uint32_t width=std::min(l.candidates,program_.limits.maxComputeWorkGroupCount[0]);
    const Push push{camera.viewProjection,{camera.width,camera.height,camera.maxSourcePixels,camera.maxNodePixels},
        {l.candidates,l.nodes,l.instances,l.directions},{l.records,l.cuts,l.requests,width},{l.ways,l.epoch,0,0}};
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
    vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
    vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
    vkCmdDispatch(cmd,width,(l.candidates+width-1)/width,1);
    barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[1]);
    vkCmdDispatch(cmd,1,1,1);
  }
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT);
}
} // namespace ovr::detail
