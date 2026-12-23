// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "source_mask.h"
#include "coverage_source_mask_comp.h"
#include <algorithm>
#include <vector>

namespace ovr::detail {
std::array<VkDeviceSize,CoverageSourceMask::BindingCount> CoverageSourceMask::bufferBytes(Limits l) {
  if (l.sources>(1u<<20) || l.regional>l.sources || l.regionalFlagsFirst>UINT32_MAX-l.regional ||
      l.requests>(1u<<20) || l.requestSourcesFirst>UINT32_MAX-l.requests)
    throw std::invalid_argument("Invalid coverage source mask limits");
  const VkDeviceSize sources=std::max(1u,l.sources), regional=std::max(1u,l.regional);
  return {sources*4,sources*4,regional*sizeof(RegionalAdmission::Candidate),
          VkDeviceSize(std::max({1u,l.regionalFlagsFirst+l.regional,l.requestSourcesFirst+l.requests}))*4,
          regional*sizeof(RegionalAdmission::Candidate),sources*4,sources*(l.hierarchyCandidates?16:32),
          VkDeviceSize(16+l.requests)*4};
}
void CoverageSourceMask::validateMapping(std::span<const uint32_t> map,uint32_t regional) {
  if (map.size()>(1u<<20)) throw std::invalid_argument("Coverage source map exceeds capacity");
  bufferBytes({uint32_t(map.size()),regional});
  std::vector<bool> seen(regional);
  uint32_t count=0;
  for (auto index : map) if (index!=UINT32_MAX) {
    if (index>=regional || seen[index])
      throw std::invalid_argument("Invalid or duplicate coverage regional mapping");
    seen[index]=true;++count;
  }
  if (count!=regional) throw std::invalid_argument("Incomplete coverage regional mapping");
}
CoverageSourceMask::CoverageSourceMask(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    : device_(device),program_(physical,device,coverage_source_mask_comp_spv,4,32,BindingCount,cache) {}
void CoverageSourceMask::prepare(unsigned slot,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits limits) {
  auto& s=slots_.at(slot);s.ready=false;
  const auto bytes=bufferBytes(limits);
  for (unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if (!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
        b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment ||
        b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage source mask buffer");
    const auto output=[](unsigned b){return b==MaskedCandidates || b==SourceFlags || b==SelectionControl;};
    for (unsigned j=0;j<i;++j) if (output(i) || output(j)) {
      const auto& other=buffers[j];
      if (b.buffer==other.buffer && b.offset<other.offset+other.range && other.offset<b.offset+b.range)
        throw std::invalid_argument("Aliased coverage source mask output");
    }
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for (unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet=program_.sets[slot];w.dstBinding=i;w.descriptorCount=1;
    w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  s={limits,true};
}
void CoverageSourceMask::recordRegional(VkCommandBuffer cmd,unsigned slot) const { record(cmd,slot,0); }
void CoverageSourceMask::recordFlags(VkCommandBuffer cmd,unsigned slot) const { record(cmd,slot,1); }
void CoverageSourceMask::recordSelection(VkCommandBuffer cmd,unsigned slot) const { record(cmd,slot,2); }
void CoverageSourceMask::recordSeedFlags(VkCommandBuffer cmd,unsigned slot) const { record(cmd,slot,3); }
void CoverageSourceMask::record(VkCommandBuffer cmd,unsigned slot,unsigned phase) const {
  const auto& s=slots_.at(slot);
  if (!cmd || !s.ready) throw std::invalid_argument("Unprepared coverage source mask");
  const auto count=phase==2?s.limits.requests:s.limits.sources;
  if (!count || (!phase && !s.limits.regional)) return;
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                       0,1,&b,0,nullptr,0,nullptr);
  const std::array<uint32_t,8> push{s.limits.sources,s.limits.regional,
    RegionalAdmission::externalReplacement,s.limits.regionalFlagsFirst,
    s.limits.requests,s.limits.requestSourcesFirst,uint32_t(s.limits.hierarchyCandidates),0};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[phase]);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[slot],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push.data());
  vkCmdDispatch(cmd,std::min((count+63)/64,program_.limits.maxComputeWorkGroupCount[0]),1,1);
  b.srcAccessMask=VK_ACCESS_SHADER_WRITE_BIT;b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                       0,1,&b,0,nullptr,0,nullptr);
}
} // namespace ovr::detail
