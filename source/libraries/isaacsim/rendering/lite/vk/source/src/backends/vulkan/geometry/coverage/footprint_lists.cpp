// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "footprint_lists.h"
#include "coverage_footprint_lists_comp.h"
#include <algorithm>

namespace ovr::detail {
namespace {
struct Push {std::array<uint32_t,4> sizes,work;};
std::span<const uint32_t> code(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);const auto& l=p.limits;
  if(l.maxComputeWorkGroupInvocations<64 || l.maxComputeWorkGroupSize[0]<64 ||
     l.maxPushConstantsSize<sizeof(Push) || l.maxPerStageDescriptorStorageBuffers<CoverageFootprintLists::BindingCount ||
     l.maxDescriptorSetStorageBuffers<CoverageFootprintLists::BindingCount)
    throw ComputeProgram::Unavailable("Coverage pixel list device limits");
  return coverage_footprint_lists_comp_spv;
}
void dependency(VkCommandBuffer cmd) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&b,0,nullptr,0,nullptr);
}
}
std::array<VkDeviceSize,CoverageFootprintLists::BindingCount> CoverageFootprintLists::bufferBytes(Limits l) {
  if(!l.width || !l.height || uint64_t(l.width)*l.height>(1u<<26) ||
     l.footprints>(1u<<24) || l.entries>(1u<<26))throw std::invalid_argument("Invalid coverage pixel list limits");
  return {VkDeviceSize(std::max(1u,l.footprints))*sizeof(CoverageFootprintWork::Footprint),
      sizeof(CoverageFootprintWork::Control),VkDeviceSize(l.width)*l.height*4,
      VkDeviceSize(std::max(1u,l.entries))*8,4};
}
CoverageFootprintLists::CoverageFootprintLists(VkPhysicalDevice p,VkDevice d,VkPipelineCache cache)
    :device_(d),program_(p,d,code(p),2,sizeof(Push),BindingCount,cache){}
void CoverageFootprintLists::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits l) {
  auto& f=frames_.at(frame);f.ready=false;const auto bytes=bufferBytes(l);
  const uint64_t groups=(std::max(uint64_t(l.width)*l.height,uint64_t(l.footprints))+63)/64;
  if(groups>uint64_t(std::min(65535u,program_.limits.maxComputeWorkGroupCount[0]))*program_.limits.maxComputeWorkGroupCount[1])
    throw ComputeProgram::Unavailable("Coverage pixel list dispatch limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
       b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment || b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage pixel list buffer");
    for(unsigned j=0;j<i;++j) {
      const auto a=buffers[j];
      if(a.buffer==b.buffer && a.offset<b.offset+b.range && b.offset<a.offset+a.range)
        throw std::invalid_argument("Aliased coverage pixel list output");
    }
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=program_.sets[frame];
    w.dstBinding=i;w.descriptorCount=1;w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);f={buffers,l,true};
}
void CoverageFootprintLists::record(VkCommandBuffer cmd,unsigned frame) {
  const auto& f=frames_.at(frame);const auto& l=f.limits;
  if(!cmd || !f.ready)throw std::logic_error("Unprepared coverage pixel lists");
  const uint32_t width=std::min(65535u,program_.limits.maxComputeWorkGroupCount[0]);
  const Push push{{l.width,l.height,l.footprints,l.entries},{width,0,0,0}};
  dependency(cmd);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
  const uint32_t groups=(l.width*l.height+63)/64;
  vkCmdDispatch(cmd,std::min(groups,width),(groups+width-1)/width,1);dependency(cmd);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[1]);
  vkCmdDispatchIndirect(cmd,f.buffers[Control].buffer,f.buffers[Control].offset+16);dependency(cmd);
}
} // namespace ovr::detail
