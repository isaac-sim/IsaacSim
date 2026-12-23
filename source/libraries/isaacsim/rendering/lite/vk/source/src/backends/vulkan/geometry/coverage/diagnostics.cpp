// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "diagnostics.h"
#include "coverage_diagnostics_comp.h"
#include <algorithm>

namespace ovr::detail {
std::array<VkDeviceSize,CoverageDiagnostics::BindingCount> CoverageDiagnostics::bufferBytes(Limits l) {
  if(l.candidates>(1u<<20) || l.prototypes>(1u<<20) || l.slots>CoverageViewCache::maxSlots)
    throw std::invalid_argument("Invalid coverage diagnostic limits");
  const VkDeviceSize n=std::max(1u,l.candidates);
  return {n*16,n*16,VkDeviceSize(std::max(1u,l.prototypes))*sizeof(CoverageCapture::Prototype),
    l.aggregates?16:n*sizeof(CoverageViewCache::Request),l.aggregates?16:n*sizeof(CoverageViewCache::Result),n*4,ReasonCount*sizeof(Count)};
}
CoverageDiagnostics::CoverageDiagnostics(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    :device_(device),program_(physical,device,coverage_diagnostics_comp_spv,1,16,BindingCount,cache) {}
void CoverageDiagnostics::prepare(unsigned slot,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits limits) {
  auto& s=slots_.at(slot);s.ready=false;const auto bytes=bufferBytes(limits);
  if((limits.candidates+63)/64>program_.limits.maxComputeWorkGroupCount[0])
    throw ComputeProgram::Unavailable("Coverage diagnostic dispatch exceeds device limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];const auto& out=buffers[Counts];
    if(!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
       b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment || b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage diagnostic buffer");
    if(i!=Counts && b.buffer==out.buffer && b.offset<out.offset+out.range && out.offset<b.offset+b.range)
      throw std::invalid_argument("Aliased coverage diagnostic output");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=program_.sets[slot];
    w.dstBinding=i;w.descriptorCount=1;w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);s={limits,buffers[Counts],true};
}
void CoverageDiagnostics::record(VkCommandBuffer cmd,unsigned slot) const {
  const auto& s=slots_.at(slot);if(!cmd || !s.ready)throw std::invalid_argument("Unprepared coverage diagnostics");
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_TRANSFER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,0,1,&b,0,nullptr,0,nullptr);
  vkCmdFillBuffer(cmd,s.counts.buffer,s.counts.offset,ReasonCount*sizeof(Count),0);
  b.srcAccessMask=VK_ACCESS_MEMORY_WRITE_BIT;b.dstAccessMask=VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,0,1,&b,0,nullptr,0,nullptr);
  if(s.limits.candidates) {
    const std::array<uint32_t,4> push{s.limits.candidates,s.limits.prototypes,s.limits.slots,uint32_t(s.limits.aggregates)};
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
    vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[slot],0,nullptr);
    vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push.data());
    vkCmdDispatch(cmd,(s.limits.candidates+63)/64,1,1);
  }
  b.srcAccessMask=VK_ACCESS_MEMORY_WRITE_BIT;b.dstAccessMask=VK_ACCESS_TRANSFER_READ_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,0,1,&b,0,nullptr,0,nullptr);
}
} // namespace ovr::detail
