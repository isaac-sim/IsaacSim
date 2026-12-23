// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "footprint_work.h"
#include "coverage_footprint_work_comp.h"
#include <ovr/scene.h>
#include <algorithm>
#include <cmath>

namespace ovr::detail {
namespace {
struct Push {std::array<float,16> matrix;std::array<float,4> viewport;std::array<uint32_t,4> inputs,outputs;};
static_assert(sizeof(Push)==112);
std::span<const uint32_t> code(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);const auto& l=p.limits;
  if(l.maxComputeWorkGroupInvocations<64 || l.maxComputeWorkGroupSize[0]<64 ||
     l.maxPushConstantsSize<sizeof(Push) || l.maxPerStageDescriptorStorageBuffers<CoverageFootprintWork::BindingCount ||
     l.maxDescriptorSetStorageBuffers<CoverageFootprintWork::BindingCount)
    throw ComputeProgram::Unavailable("Coverage footprint work device limits");
  return coverage_footprint_work_comp_spv;
}
void dependency(VkCommandBuffer cmd) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&b,0,nullptr,0,nullptr);
}
}
uint32_t CoverageFootprintWork::sourceBatches(Limits l) {
  if(!l.drawsPerBatch)throw std::invalid_argument("Empty aggregate source batch");
  return uint32_t((uint64_t(l.sources)+l.drawsPerBatch-1)/l.drawsPerBatch);
}
VkDeviceSize CoverageFootprintWork::controlBytes(Limits l) {
  return sizeof(Control)+VkDeviceSize(sourceBatches(l))*4;
}
std::array<VkDeviceSize,CoverageFootprintWork::BindingCount> CoverageFootprintWork::bufferBytes(Limits l) {
  if(l.candidates>(1u<<20) || l.nodes>(1u<<20) || l.instances>(1u<<20) ||
      l.cuts>(1u<<24) || l.sources>(1u<<24) || l.footprints>(1u<<24) ||
      !l.drawsPerBatch || sourceBatches(l)>65535)
    throw std::invalid_argument("Invalid coverage footprint limits");
  const auto n=[](uint32_t x){return VkDeviceSize(std::max(1u,x));};
  return {n(l.candidates)*sizeof(CoverageHierarchyWork::Candidate),n(l.nodes)*sizeof(geometry::HierarchyNode),
      n(l.instances)*sizeof(Instance),n(l.cuts)*sizeof(CoverageHierarchyWork::Cut),16,
      n(l.sources)*sizeof(SourceDraw),n(l.footprints)*sizeof(Footprint),controlBytes(l),n(l.candidates)*4,n(l.candidates)*4};
}
CoverageFootprintWork::CoverageFootprintWork(VkPhysicalDevice p,VkDevice d,VkPipelineCache cache)
    :device_(d),program_(p,d,code(p),5,sizeof(Push),BindingCount,cache){}
void CoverageFootprintWork::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits l) {
  auto& f=frames_.at(frame);f.ready=false;const auto bytes=bufferBytes(l);
  const auto count=std::max({l.candidates,l.cuts,l.footprints});
  if((uint64_t(count)+63)/64>uint64_t(dispatchWidth())*program_.limits.maxComputeWorkGroupCount[1])
    throw ComputeProgram::Unavailable("Coverage footprint dispatch limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
       b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment || b.offset>UINT64_MAX-b.range ||
       (i==Instances && b.range!=bytes[i]))throw std::invalid_argument("Invalid coverage footprint buffer");
  }
  for(unsigned i=Commands;i<BindingCount;++i)for(unsigned j=0;j<i;++j) {
    const auto a=buffers[i],b=buffers[j];
    if(a.buffer==b.buffer && a.offset<b.offset+b.range && b.offset<a.offset+a.range)
      throw std::invalid_argument("Aliased coverage footprint output");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=program_.sets[frame];
    w.dstBinding=i;w.descriptorCount=1;w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);f={buffers,l,true};
}
void CoverageFootprintWork::record(VkCommandBuffer cmd,unsigned frame,const Camera& c,const ListRecorder& lists) {
  const auto& f=frames_.at(frame);const auto& l=f.limits;
  if(!cmd || !f.ready || !std::all_of(c.viewProjection.begin(),c.viewProjection.end(),[](float x){return std::isfinite(x);}) ||
     !std::isfinite(c.width) || !std::isfinite(c.height) || c.width<=0 || c.height<=0 ||
     (c.ySign!=-1 && c.ySign!=1) || !std::isfinite(c.sampleVariance) || c.sampleVariance<=0)
    throw std::invalid_argument("Invalid coverage footprint camera");
  const Push push{c.viewProjection,{c.width,c.height,c.ySign,c.sampleVariance},
      {l.candidates,l.nodes,l.instances,l.cuts},{l.sources,l.footprints,dispatchWidth(),l.drawsPerBatch}};
  dependency(cmd);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
  const auto phase=[&](unsigned p,uint32_t count,bool indirect=false) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[p]);
    if(indirect)vkCmdDispatchIndirect(cmd,f.buffers[ControlBuffer].buffer,f.buffers[ControlBuffer].offset+(p==3?32:16));
    else {const auto groups=std::max(1u,(count+63)/64);vkCmdDispatch(cmd,std::min(groups,dispatchWidth()),(groups+dispatchWidth()-1)/dispatchWidth(),1);}
    dependency(cmd);
  };
  phase(0,l.candidates);phase(1,0,true);phase(2,1);
  if(lists){
    lists(cmd);dependency(cmd);
    vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
    vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
    phase(2,1);
  }
  // Publish ownership only after list and lighting failures are visible.
  phase(4,l.candidates);
}
} // namespace ovr::detail
