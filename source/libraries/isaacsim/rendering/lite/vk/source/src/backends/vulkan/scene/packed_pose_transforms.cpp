// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "packed_pose_transforms.h"
#include "packed_pose_transforms_comp.h"
#include <algorithm>
#include <stdexcept>

namespace ovr::detail {
namespace {
std::span<const uint32_t> shader(VkPhysicalDevice physical) {
  if(!PackedPoseTransforms::supported(physical)) throw std::invalid_argument("Unsupported packed pose arithmetic");
  return packed_pose_transforms_comp_spv;
}
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags2 source,VkAccessFlags2 sourceAccess,
             VkPipelineStageFlags2 destination,VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask=source;memory.srcAccessMask=sourceAccess;
  memory.dstStageMask=destination;memory.dstAccessMask=destinationAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount=1;dependency.pMemoryBarriers=&memory;
  vkCmdPipelineBarrier2(cmd,&dependency);
}
constexpr bool writable(unsigned binding) {
  return binding==PackedPoseTransforms::Rows || binding>=PackedPoseTransforms::Worlds;
}
}
bool PackedPoseTransforms::supported(VkPhysicalDevice physical) {
  if(!physical) return false;
  VkPhysicalDeviceFloatControlsProperties controls{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FLOAT_CONTROLS_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext=&controls;vkGetPhysicalDeviceProperties2(physical,&properties);
  const auto& limits=properties.properties.limits;
  return controls.shaderRoundingModeRTEFloat32 && controls.shaderSignedZeroInfNanPreserveFloat32 &&
      limits.maxPerStageDescriptorStorageBuffers>=BindingCount && limits.maxDescriptorSetStorageBuffers>=BindingCount &&
      limits.maxPushConstantsSize>=40 && limits.maxComputeWorkGroupInvocations>=64 && limits.maxComputeWorkGroupSize[0]>=64;
}
PackedPoseTransforms::PackedPoseTransforms(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache)
    :device_(device),program_(physical,device,shader(physical),2,40,BindingCount,cache) {}
void PackedPoseTransforms::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Counts count) {
  auto& slot=slots_.at(index);slot.ready=false;
  if(!count.words || !count.sources || !count.rows || !count.placements || !count.prototypes || !count.parents ||
      uint64_t(count.prototypes)+count.parents>UINT32_MAX)
    throw std::invalid_argument("Invalid packed pose table counts");
  const std::array<VkDeviceSize,BindingCount> sizes{VkDeviceSize(count.words)*4,VkDeviceSize(count.sources)*32,
      VkDeviceSize(count.rows)*48,VkDeviceSize(count.placements)*16,
      (VkDeviceSize(count.prototypes)+count.parents)*64,VkDeviceSize(count.placements)*64,
      VkDeviceSize(count.placements)*4,sizeof(Diagnostics)};
  for(unsigned i=0;i<BindingCount;++i) {
    const auto& buffer=buffers[i];
    if(!buffer.buffer || buffer.range<sizes[i] || (i!=Status && buffer.range!=sizes[i]) ||
        buffer.range>program_.limits.maxStorageBufferRange || buffer.offset%program_.limits.minStorageBufferOffsetAlignment ||
        (i==Status && buffer.offset%4) || buffer.offset>UINT64_MAX-buffer.range)
      throw std::invalid_argument("Invalid packed pose descriptor");
    for(unsigned j=0;j<i;++j)
      if((writable(i)||writable(j)) && buffer.buffer==buffers[j].buffer &&
          buffer.offset<buffers[j].offset+buffers[j].range && buffers[j].offset<buffer.offset+buffer.range)
        throw std::invalid_argument("Aliased packed pose descriptors");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=program_.sets[index];writes[i].dstBinding=i;
    writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  slot={buffers[Status],count,true};
}
bool PackedPoseTransforms::record(VkCommandBuffer cmd,unsigned index,std::span<const SourceRange> rows,
                                  std::span<const Range> placements) const {
  const auto& slot=slots_.at(index);
  if(!slot.ready) throw std::logic_error("Unprepared packed pose slot");
  const auto validate=[](auto ranges,uint32_t size) {
    uint64_t end=0;
    for(auto range:ranges) {
      if(!range.count || range.first<end || range.first>=size || range.count>size-range.first)
        throw std::invalid_argument("Invalid packed pose work ranges");
      end=uint64_t(range.first)+range.count;
    }
  };
  validate(rows,slot.counts.rows);validate(placements,slot.counts.placements);
  for(auto range:rows) if(range.source>=slot.counts.sources) throw std::invalid_argument("Invalid packed pose source ID");
  if(rows.empty() && placements.empty()) return false;
  barrier(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd,slot.status.buffer,slot.status.offset,sizeof(Diagnostics),0);
  barrier(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[index],0,nullptr);
  const auto dispatch=[&](uint32_t first,uint32_t count,uint32_t source) {
    const auto& c=slot.counts;
    const uint64_t maximum=uint64_t(program_.limits.maxComputeWorkGroupCount[0])*64;
    while(count) {
      const uint32_t n=uint32_t(std::min<uint64_t>(count,maximum));
      const uint32_t push[]{first,n,source,c.words,c.sources,c.rows,c.placements,c.prototypes,c.parents,0};
      vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push);
      vkCmdDispatch(cmd,uint32_t((uint64_t(n)+63)/64),1,1);first+=n;count-=n;
    }
  };
  if(!rows.empty()) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
    for(auto range:rows) dispatch(range.first,range.count,range.source);
  }
  if(!rows.empty() && !placements.empty())
    barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  if(!placements.empty()) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[1]);
    for(auto range:placements) dispatch(range.first,range.count,0);
  }
  barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT|VK_PIPELINE_STAGE_2_HOST_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT|VK_ACCESS_2_HOST_READ_BIT);
  return true;
}
} // namespace ovr::detail
