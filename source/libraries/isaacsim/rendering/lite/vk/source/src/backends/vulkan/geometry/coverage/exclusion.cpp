// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "exclusion.h"
#include "coverage_exclusion_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/scene.h>

namespace ovr::detail {
namespace {
struct Push { std::array<float,16> matrix; std::array<uint32_t,4> sizes,viewport; };
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags from,VkAccessFlags reads,
             VkPipelineStageFlags to,VkAccessFlags writes) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=reads;b.dstAccessMask=writes;
  vkCmdPipelineBarrier(cmd,from,to,0,1,&b,0,nullptr,0,nullptr);
}
}
std::array<VkDeviceSize,CoverageExclusion::BindingCount> CoverageExclusion::bufferBytes(Limits l) {
  if(l.candidates>(1u<<20) || l.prototypes>(1u<<20) || l.instances>(1u<<20) ||
     l.blockers>(1u<<20) || !l.width || !l.height || l.width>16384 || l.height>16384 ||
     l.firstMip>=CoverageLayerPreparation::levels)
    throw std::invalid_argument("Invalid coverage exclusion limits");
  const VkDeviceSize candidates=std::max(1u,l.candidates);
  return {candidates*sizeof(CoverageViewRequests::Candidate),
    VkDeviceSize(std::max(1u,l.prototypes))*sizeof(CoverageCapture::Prototype),
    VkDeviceSize(std::max(1u,l.instances))*sizeof(Instance),
    VkDeviceSize(std::max(1u,l.blockers))*sizeof(Blocker),
    VkDeviceSize(1+((l.width+tileSide-1)/tileSide)*((l.height+tileSide-1)/tileSide))*4,
    candidates*sizeof(CoverageViewRequests::Candidate)};
}
CoverageExclusion::CoverageExclusion(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    :device_(device),program_(physical,device,coverage_exclusion_comp_spv,2,sizeof(Push),BindingCount,cache) {}
void CoverageExclusion::prepare(unsigned slot,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits limits) {
  auto& s=slots_.at(slot);s.ready=false;
  const auto bytes=bufferBytes(limits);
  if((limits.candidates+63)/64>program_.limits.maxComputeWorkGroupCount[0] ||
     std::min(limits.blockers,65535u)>program_.limits.maxComputeWorkGroupCount[0] ||
     (limits.blockers+65534)/65535>program_.limits.maxComputeWorkGroupCount[1])
    throw ComputeProgram::Unavailable("Coverage exclusion dispatch exceeds device limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>program_.limits.maxStorageBufferRange ||
       b.offset%4 || b.offset%program_.limits.minStorageBufferOffsetAlignment ||
       b.offset>UINT64_MAX-b.range || (i==Instances && b.range!=bytes[i]))
      throw std::invalid_argument("Invalid coverage exclusion buffer");
    for(unsigned j=0;j<i;++j)if(i>=Mask || j>=Mask) {
      const auto& other=buffers[j];
      if(b.buffer==other.buffer && b.offset<other.offset+other.range && other.offset<b.offset+b.range)
        throw std::invalid_argument("Aliased coverage exclusion output");
    }
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=program_.sets[slot];
    w.dstBinding=i;w.descriptorCount=1;w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  s={limits,buffers[Mask],true};
}
void CoverageExclusion::record(VkCommandBuffer cmd,unsigned slot,std::span<const float,16> matrix) const {
  const auto& s=slots_.at(slot);const auto& l=s.limits;
  if(!cmd || !s.ready || !std::all_of(matrix.begin(),matrix.end(),[](float v){return std::isfinite(v);}))
    throw std::invalid_argument("Unprepared coverage exclusion");
  Push push;std::copy(matrix.begin(),matrix.end(),push.matrix.begin());
  push.sizes={l.candidates,l.prototypes,l.instances,l.blockers};
  push.viewport={l.width,l.height,tileSide,l.aggregates?0u:CoverageLayerPreparation::side>>l.firstMip};
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
    VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd,s.mask.buffer,s.mask.offset,bufferBytes(l)[Mask],0);
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[slot],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
  if(l.blockers) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
    vkCmdDispatch(cmd,std::min(l.blockers,65535u),(l.blockers+65534)/65535,1);
    barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT);
  }
  if(l.candidates) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[1]);
    vkCmdDispatch(cmd,(l.candidates+63)/64,1,1);
  }
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
    VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT);
}
} // namespace ovr::detail
