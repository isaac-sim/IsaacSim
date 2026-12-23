// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "moment_table.h"
#include "coverage_moment_publish_comp.h"
#include <algorithm>
#include <bit>
#include <vector>

namespace ovr::detail {
namespace {
std::span<const uint32_t> publishCode(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);
  const auto& l=p.limits;
  if(l.maxComputeWorkGroupInvocations<64 || l.maxComputeWorkGroupSize[0]<64 ||
     l.maxComputeWorkGroupCount[1]<CoverageViewCache::maxBudget || l.maxBoundDescriptorSets<1 ||
     l.maxPushConstantsSize<sizeof(CoverageMomentTable::Limits) ||
     l.maxPerStageDescriptorStorageBuffers<CoverageMomentTable::BindingCount ||
     l.maxDescriptorSetStorageBuffers<CoverageMomentTable::BindingCount)
    throw ComputeProgram::Unavailable("Aggregate moment publication device limits");
  return coverage_moment_publish_comp_spv;
}
bool overlap(VkDescriptorBufferInfo a, VkDescriptorBufferInfo b) {
  return a.buffer == b.buffer && a.offset < b.offset + b.range && b.offset < a.offset + a.range;
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags source, VkAccessFlags from,
             VkPipelineStageFlags destination, VkAccessFlags to) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=from;b.dstAccessMask=to;
  vkCmdPipelineBarrier(cmd,source,destination,0,1,&b,0,nullptr,0,nullptr);
}
} // namespace
VkDeviceSize CoverageMomentTable::usageBytes(uint32_t records,uint32_t ways) {
  if(ways && ((ways!=4 && ways!=8) || records<ways || records%ways || !std::has_single_bit(records/ways)))
    throw std::invalid_argument("Invalid sparse aggregate moment capacity");
  return VkDeviceSize(ways?records:1)*4;
}
std::array<VkDeviceSize, CoverageMomentTable::BindingCount>
CoverageMomentTable::bufferBytes(Limits l) {
  if(l.budget>CoverageViewCache::maxBudget || !l.slots || l.slots>CoverageViewCache::maxSlots || !l.nodes || !l.records || (l.ways&&!l.epoch))
    throw std::invalid_argument("Invalid aggregate moment table limits");
  const VkDeviceSize jobs=std::max(1u,l.budget);
  return {VkDeviceSize(l.nodes)*sizeof(Range),jobs*sizeof(CoverageViewCache::Job),
          VkDeviceSize(l.slots)*sizeof(CoverageViewCache::Entry),jobs*sizeof(Record),
          VkDeviceSize(l.records)*sizeof(Record),jobs*4,usageBytes(l.records,l.ways)};
}
void CoverageMomentTable::validateLayout(std::span<const Range> ranges,uint32_t capacity,uint32_t ways) {
  if(ranges.empty() || ranges.size()>UINT32_MAX || !capacity)
    throw std::invalid_argument("Empty aggregate moment layout");
  usageBytes(capacity,ways);
  if(ways) {
    for(const auto& r:ranges)if(r.first || r.count>4096)
      throw std::invalid_argument("Invalid sparse aggregate node directions");
    return;
  }
  std::vector<std::pair<uint32_t,uint32_t>> intervals;
  intervals.reserve(ranges.size());
  for(const auto& r:ranges) {
    if(r.first>capacity || r.count>capacity-r.first)
      throw std::invalid_argument("Aggregate moment range exceeds storage");
    if(r.count)intervals.emplace_back(r.first,r.first+r.count);
  }
  std::sort(intervals.begin(),intervals.end());
  for(size_t i=1;i<intervals.size();++i)
    if(intervals[i].first<intervals[i-1].second)
      throw std::invalid_argument("Overlapping aggregate moment ranges");
}
CoverageMomentTable::CoverageMomentTable(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    :device_(device),program_(physical,device,publishCode(physical),1,sizeof(Limits),BindingCount,cache) {}
void CoverageMomentTable::prepare(unsigned frame,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,VkDescriptorBufferInfo work,Limits limits) {
  auto& f=frames_.at(frame);f.ready=false;
  const auto bytes=bufferBytes(limits);
  const auto valid=[](VkDescriptorBufferInfo b){return b.buffer && b.range && b.range!=VK_WHOLE_SIZE && b.offset<=UINT64_MAX-b.range;};
  if(!valid(work) || work.offset%4 || work.range<CoverageViewCache::headerWords*4)
    throw std::invalid_argument("Invalid aggregate moment work range");
  for(unsigned i=0;i<buffers.size();++i) {
    auto b=buffers[i];
    if(!valid(b) || b.offset%program_.limits.minStorageBufferOffsetAlignment ||
       b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange || overlap(b,work))
      throw std::invalid_argument("Invalid aggregate moment buffer range");
    for(unsigned j=0;j<i;++j)if(overlap(b,buffers[j]))
      throw std::invalid_argument("Aliased aggregate moment buffers");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<writes.size();++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=program_.sets[frame];
    writes[i].dstBinding=i;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].descriptorCount=1;writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,writes.size(),writes.data(),0,nullptr);
  f={buffers[Resident],buffers[Usage],work,limits,true};
}
void CoverageMomentTable::recordReset(VkCommandBuffer cmd,unsigned frame) const {
  const auto& f=frames_.at(frame);
  if(!cmd || !f.ready)throw std::logic_error("Unprepared aggregate moment reset");
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd,f.resident.buffer,f.resident.offset,VkDeviceSize(f.limits.records)*sizeof(Record),0);
  vkCmdFillBuffer(cmd,f.usage.buffer,f.usage.offset,usageBytes(f.limits.records,f.limits.ways),0);
  barrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT);
}
void CoverageMomentTable::record(VkCommandBuffer cmd,unsigned frame) {
  const auto& f=frames_.at(frame);
  if(!cmd || !f.ready)throw std::logic_error("Unprepared aggregate moment publication");
  if(!f.limits.budget)return;
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
          VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[frame],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(f.limits),&f.limits);
  if(f.limits.ways)vkCmdDispatch(cmd,1,1,1);
  else vkCmdDispatchIndirect(cmd,f.work.buffer,f.work.offset+CoverageViewCache::Single);
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT);
}
} // namespace ovr::detail
