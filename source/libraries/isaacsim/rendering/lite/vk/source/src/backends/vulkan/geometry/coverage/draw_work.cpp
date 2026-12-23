// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "draw_work.h"
#include "coverage_draw_work_comp.h"
#include <algorithm>
#include <bit>
#include <cmath>

namespace ovr::detail {
namespace {
struct Push {
  std::array<float,16> matrix;
  std::array<uint32_t,4> sizes;
  std::array<uint32_t,4> work;
};
static_assert(sizeof(Push) == 96);
uint32_t capacity(uint32_t count) { return std::bit_ceil(std::max(64u,count*4)); }
bool oddMerges(uint32_t count) { return (std::countr_zero(count)-6)%2; }
std::span<const uint32_t> code(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties properties;vkGetPhysicalDeviceProperties(physical,&properties);
  const auto& l=properties.limits;
  if(l.maxPerStageDescriptorStorageBuffers<CoverageDrawWork::BindingCount ||
     l.maxDescriptorSetStorageBuffers<CoverageDrawWork::BindingCount)
    throw ComputeProgram::Unavailable("Coverage draw storage bindings exceed device limits");
  return coverage_draw_work_comp_spv;
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER}; b.srcAccessMask=from; b.dstAccessMask=to;
  vkCmdPipelineBarrier(cmd,source,destination,0,1,&b,0,nullptr,0,nullptr);
}
} // namespace
std::array<VkDeviceSize,CoverageDrawWork::BindingCount> CoverageDrawWork::bufferBytes(Limits l) {
  if (l.candidates>(1u<<20) || l.prototypes>(1u<<20) || l.instances>(1u<<20) ||
      l.directions>4096 || !l.slots || l.slots>CoverageViewCache::maxSlots)
    throw std::invalid_argument("Invalid coverage draw limits");
  const auto size=[](uint32_t n, size_t stride) {return VkDeviceSize(std::max(1u,n))*stride;};
  return {size(l.candidates,sizeof(CoverageViewRequests::Candidate)),
    size(l.prototypes,sizeof(CoverageCapture::Prototype)),size(l.instances,208),size(l.directions,16),
    size(l.candidates,sizeof(CoverageViewCache::Request)),size(l.slots,sizeof(CoverageViewCache::Entry)),
    size(l.slots,sizeof(CoverageLayerPreparation::Metadata)),size(l.candidates,sizeof(CoverageViewCache::Result)),
    size(capacity(l.candidates),sizeof(Record)),size(capacity(l.candidates),sizeof(Record)),
    sizeof(Control),size(l.candidates,4)};
}
CoverageDrawWork::CoverageDrawWork(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    : device_(device),program_(physical,device,code(physical),5,sizeof(Push),BindingCount,cache) {}
void CoverageDrawWork::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits limits) {
  auto& slot=frames_.at(frame);slot.ready=false;
  const auto bytes=bufferBytes(limits);const auto& device=program_.limits;
  for (unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if (!b.buffer || b.range<bytes[i] || b.range>device.maxStorageBufferRange ||
        b.offset%4 || b.offset%device.minStorageBufferOffsetAlignment || b.offset>UINT64_MAX-b.range ||
        (i==Instances && b.range!=bytes[i]))
      throw std::invalid_argument("Invalid coverage draw buffer");
  }
  for (unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    for (unsigned output=Work;output<BindingCount;++output) if (output!=i) {
      const auto& other=buffers[output];
      if (b.buffer==other.buffer && b.offset<other.offset+other.range && other.offset<b.offset+b.range)
        throw std::invalid_argument("Aliased coverage draw output");
    }
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for (unsigned i=0;i<BindingCount;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=program_.sets[frame];
    writes[i].dstBinding=i;writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  slot={buffers,limits,capacity(limits.candidates),true};
}
VkDescriptorBufferInfo CoverageDrawWork::sorted(unsigned frame) const {
  const auto& slot=frames_.at(frame);
  if (!slot.ready) throw std::logic_error("Unprepared coverage draw output");
  return slot.buffers[oddMerges(slot.capacity)?Temporary:Work];
}
void CoverageDrawWork::record(VkCommandBuffer cmd,unsigned frame,std::span<const float,16> matrix) {
  const auto& slot=frames_.at(frame);const auto& l=slot.limits;
  if (!cmd || !slot.ready || !std::all_of(matrix.begin(),matrix.end(),[](float v){return std::isfinite(v);}))
    throw std::invalid_argument("Invalid coverage draw recording");
  Push push{};std::copy(matrix.begin(),matrix.end(),push.matrix.begin());
  push.sizes={l.candidates,l.prototypes,l.instances,l.directions};push.work={l.slots,slot.capacity,0,0};
  const auto dependency=[&] {
    barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  };
  const auto dispatch=[&](uint32_t phase,uint32_t groups,bool indirect=false) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[phase]);
    vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
    if (indirect) vkCmdDispatchIndirect(cmd,slot.buffers[ControlBuffer].buffer,slot.buffers[ControlBuffer].offset+16);
    else vkCmdDispatch(cmd,groups,1,1);
    dependency();
  };
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
  dispatch(0,1);
  if (l.candidates) dispatch(1,(l.candidates+63)/64);
  dispatch(2,1);dispatch(3,0,true);
  for (uint32_t span=64,parity=0;span<slot.capacity;span*=2,parity^=1) {
    push.work[2]=span;push.work[3]=parity;dispatch(4,0,true);
  }
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
    VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT);
}
} // namespace ovr::detail
