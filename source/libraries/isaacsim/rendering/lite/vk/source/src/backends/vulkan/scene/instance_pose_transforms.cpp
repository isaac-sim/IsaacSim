// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "instance_pose_transforms.h"
#include "instance_pose_transforms_comp.h"
#include <algorithm>
#include <stdexcept>

namespace ovr::detail {
namespace {
std::span<const uint32_t> shader(VkPhysicalDevice physical) {
  if (!InstancePoseTransforms::supported(physical))
    throw std::invalid_argument("Unsupported GPU pose arithmetic");
  return instance_pose_transforms_comp_spv;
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
} // namespace
bool InstancePoseTransforms::supported(VkPhysicalDevice physical) {
  if (!physical) return false;
  VkPhysicalDeviceFloatControlsProperties controls{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FLOAT_CONTROLS_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext=&controls;vkGetPhysicalDeviceProperties2(physical,&properties);
  return controls.shaderRoundingModeRTEFloat32 && controls.shaderSignedZeroInfNanPreserveFloat32;
}
InstancePoseTransforms::InstancePoseTransforms(VkPhysicalDevice physical,VkDevice device,VkPipelineCache pipelineCache)
    :device_(device),program_(physical,device,shader(physical),1,16,BindingCount,pipelineCache) {}
void InstancePoseTransforms::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,uint32_t poses,uint32_t prototypes) {
  auto& slot=slots_.at(index);slot.ready=false;
  if (!poses || !prototypes) throw std::invalid_argument("Empty GPU pose storage");
  const std::array<VkDeviceSize,BindingCount> sizes{
      VkDeviceSize(prototypes)*128,VkDeviceSize(poses)*sizeof(InstancePose),VkDeviceSize(poses)*128,4};
  for (unsigned i=0;i<BindingCount;++i) {
    const auto& buffer=buffers[i];
    if (!buffer.buffer || buffer.range<sizes[i] ||
        buffer.range>program_.limits.maxStorageBufferRange ||
        (i!=Status && buffer.range!=sizes[i]) ||
        buffer.offset%program_.limits.minStorageBufferOffsetAlignment ||
        (i==Status && buffer.offset%4) ||
        buffer.offset>UINT64_MAX-buffer.range)
      throw std::invalid_argument("Invalid GPU pose buffer");
    for (unsigned j=0;j<i;++j)
      if ((i>=Locals || j>=Locals) && buffer.buffer==buffers[j].buffer &&
          buffer.offset<buffers[j].offset+buffers[j].range &&
          buffers[j].offset<buffer.offset+buffer.range)
        throw std::invalid_argument("Overlapping GPU pose buffers");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for (unsigned i=0;i<BindingCount;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet=program_.sets[index];writes[i].dstBinding=i;
    writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  slot={buffers[Status],poses,prototypes,true};
}
bool InstancePoseTransforms::record(VkCommandBuffer cmd,unsigned index,std::span<const Range> ranges) const {
  const auto& slot=slots_.at(index);
  if (!slot.ready) throw std::logic_error("Unprepared GPU pose slot");
  uint64_t end=0;
  for (auto range:ranges) {
    if (!range.count || range.first<end || range.first>=slot.poses || range.count>slot.poses-range.first)
      throw std::invalid_argument("Invalid/overlapping GPU pose work");
    end=uint64_t(range.first)+range.count;
  }
  if (ranges.empty()) return false;
  barrier(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd,slot.status.buffer,slot.status.offset,4,0);
  barrier(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,&program_.sets[index],0,nullptr);
  const uint64_t maximum=uint64_t(program_.limits.maxComputeWorkGroupCount[0])*64;
  for (auto range:ranges) while (range.count) {
    const uint32_t count=uint32_t(std::min<uint64_t>(range.count,maximum));
    const uint32_t push[]{range.first,count,slot.poses,slot.prototypes};
    vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push);
    vkCmdDispatch(cmd,uint32_t((uint64_t(count)+63)/64),1,1);
    range.first+=count;range.count-=count;
  }
  barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT);
  return true;
}
} // namespace ovr::detail
