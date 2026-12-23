// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_triangle_profile.h"
#include "regional_triangle_profile_comp.h"
#include <algorithm>
#include <cmath>
#include <ovr/scene.h>

namespace ovr::detail {
namespace {
struct Push {
  std::array<float,16> matrix;
  std::array<uint32_t,4> limits; // requests, mask words, bins, mask first
  std::array<uint32_t,4> source; // vertices, stride words, classes, GPU count
  std::array<uint32_t,4> viewport;
};
static_assert(sizeof(Push)==112);
std::span<const uint32_t> requireSupport(VkPhysicalDevice physical) {
  if(!RegionalTriangleProfile::supported(physical))
    throw ComputeProgram::Unavailable("Regional triangle profiling unavailable");
  return regional_triangle_profile_comp_spv;
}
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags from,VkAccessFlags read,
             VkPipelineStageFlags to,VkAccessFlags write) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=read;b.dstAccessMask=write;
  vkCmdPipelineBarrier(cmd,from,to,0,1,&b,0,nullptr,0,nullptr);
}
}
bool RegionalTriangleProfile::supported(VkPhysicalDevice physical) {
  VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);
  const auto& l=p.limits;
  return l.maxPerStageDescriptorStorageBuffers>=BindingCount &&
      l.maxDescriptorSetStorageBuffers>=BindingCount && l.maxPerStageResources>=BindingCount &&
      l.maxPushConstantsSize>=sizeof(Push) && l.maxComputeWorkGroupInvocations>=64 &&
      l.maxComputeWorkGroupSize[0]>=64 && l.maxComputeWorkGroupCount[0]>0 &&
      l.maxComputeSharedMemorySize>=8192;
}
RegionalTriangleProfile::RegionalTriangleProfile(VkPhysicalDevice physical,VkDevice device)
    :device_(device),program_(physical,device,requireSupport(physical),1,sizeof(Push),BindingCount) {
  VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);
  timestampPeriod_=p.limits.timestampPeriod;
  // No queue family is assumed by this private component. Only enable timing
  // when every eligible graphics+compute family supports it; the minimum bit
  // width is sufficient for a bounded diagnostic interval on any such family.
  uint32_t count=0;vkGetPhysicalDeviceQueueFamilyProperties(physical,&count,nullptr);
  std::vector<VkQueueFamilyProperties> families(count);
  vkGetPhysicalDeviceQueueFamilyProperties(physical,&count,families.data());
  uint32_t bits=64;bool found=false;
  for(const auto& family:families)
    if((family.queueFlags&(VK_QUEUE_GRAPHICS_BIT|VK_QUEUE_COMPUTE_BIT))==
        (VK_QUEUE_GRAPHICS_BIT|VK_QUEUE_COMPUTE_BIT)) {
      bits=std::min(bits,family.timestampValidBits);found=true;
    }
  if(!found || !bits || !p.limits.timestampComputeAndGraphics || !(timestampPeriod_>0))return;
  VkQueryPoolCreateInfo info{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
  info.queryType=VK_QUERY_TYPE_TIMESTAMP;info.queryCount=6;
  const auto result=vkCreateQueryPool(device_,&info,nullptr,&queries_);
  if(result==VK_ERROR_OUT_OF_HOST_MEMORY || result==VK_ERROR_OUT_OF_DEVICE_MEMORY)return;
  if(result!=VK_SUCCESS)throw std::runtime_error("Regional triangle timestamp pool failure");
  timestampBits_=bits;
}
RegionalTriangleProfile::~RegionalTriangleProfile() {
  if(queries_)vkDestroyQueryPool(device_,queries_,nullptr);
}
void RegionalTriangleProfile::prepare(unsigned index,
    const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,Limits l) {
  auto& s=slots_.at(index);s.ready=s.recorded=false;
  if(!l.requests || l.requests>(1u<<20) || !l.maskWords || l.maskWords>(4u<<20) ||
      !l.bins || uint64_t(l.bins)+l.requests>UINT32_MAX || !l.vertexCount ||
      (l.positionStrideWords!=3 && l.positionStrideWords!=11))
    throw std::invalid_argument("Invalid regional triangle profile limits");
  const uint32_t maskFirst=RegionalWork::headerWords+l.requests*(l.transformClasses?2u:1u);
  const VkDeviceSize minimum[]{48, VkDeviceSize(l.vertexCount)*l.positionStrideWords*4,
      sizeof(Instance),VkDeviceSize(l.requests)*sizeof(RegionalDraw::Request),
      VkDeviceSize(maskFirst+l.maskWords)*4,(VkDeviceSize(l.bins)+l.requests)*16,
      VkDeviceSize(l.bins)*4,counterBytes};
  for(uint32_t i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if(!b.buffer || b.range<minimum[i] || b.range==VK_WHOLE_SIZE ||
        b.range>program_.limits.maxStorageBufferRange || b.range%4 ||
        b.offset%program_.limits.minStorageBufferOffsetAlignment || b.offset%4 ||
        b.offset>UINT64_MAX-b.range || b.range/4>UINT32_MAX)
      throw std::invalid_argument("Invalid regional triangle profile buffer");
    if(i!=Counters && b.buffer==buffers[Counters].buffer &&
        b.offset<buffers[Counters].offset+buffers[Counters].range &&
        buffers[Counters].offset<b.offset+b.range)
      throw std::invalid_argument("Aliased regional triangle counters");
  }
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(uint32_t i=0;i<BindingCount;++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet=program_.sets[index];w.dstBinding=i;w.descriptorCount=1;
    w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,BindingCount,writes.data(),0,nullptr);
  s={buffers[Control],buffers[Counters],l,true,false};
}
void RegionalTriangleProfile::record(VkCommandBuffer cmd,unsigned index,
                                     const RegionalWork::Camera& camera) {
  auto& s=slots_.at(index);
  if(!s.ready || s.recorded || !std::isfinite(camera.width) || !std::isfinite(camera.height) ||
      camera.width<1 || camera.height<1 || double(camera.width)>INT32_MAX ||
      double(camera.height)>INT32_MAX || !std::all_of(camera.viewProjection.begin(),
      camera.viewProjection.end(),[](float x){return std::isfinite(x);}))
    throw std::invalid_argument("Unprepared regional triangle profile or invalid camera");
  if(queries_) {
    vkCmdResetQueryPool(cmd,queries_,index*2,2);
    vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,queries_,index*2);
  }
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
      VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd,s.counters.buffer,s.counters.offset,counterBytes,0);
  barrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
      VK_ACCESS_MEMORY_WRITE_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  const auto& l=s.limits;
  const Push push{camera.viewProjection,
      {l.requests,l.maskWords,l.bins,16u+l.requests*(l.transformClasses?2u:1u)},
      {l.vertexCount,l.positionStrideWords,uint32_t(l.transformClasses),uint32_t(l.gpuRequestCount)},
      {uint32_t(camera.width),uint32_t(camera.height),0,0}};
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.pipelines[0]);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_.layout,0,1,
      &program_.sets[index],0,nullptr);
  vkCmdPushConstants(cmd,program_.layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),&push);
  if(l.gpuRequestCount)vkCmdDispatchIndirect(cmd,s.control.buffer,
      s.control.offset+RegionalWork::finalDispatchWord*4);
  else vkCmdDispatch(cmd,std::min(l.requests,program_.limits.maxComputeWorkGroupCount[0]),1,1);
  // Include the fill explicitly: an empty indirect dispatch issues no shader
  // writes, but the zeroed counters must still reach the readback/host consumer.
  barrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_TRANSFER_WRITE_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT|VK_PIPELINE_STAGE_HOST_BIT,
      VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_HOST_READ_BIT);
  if(queries_)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,queries_,index*2+1);
  s.recorded=true;
}
std::optional<double> RegionalTriangleProfile::milliseconds(unsigned index) const {
  if(!queries_ || !slots_.at(index).recorded)return {};
  uint64_t values[4]{};
  const auto result=vkGetQueryPoolResults(device_,queries_,index*2,2,sizeof(values),values,
      2*sizeof(uint64_t),VK_QUERY_RESULT_64_BIT|VK_QUERY_RESULT_WITH_AVAILABILITY_BIT);
  if(result==VK_NOT_READY || !values[1] || !values[3])return {};
  if(result!=VK_SUCCESS)throw std::runtime_error("Regional triangle timestamp read failure");
  const uint64_t mask=timestampBits_==64?UINT64_MAX:((uint64_t(1)<<timestampBits_)-1);
  return double((values[2]-values[0])&mask)*timestampPeriod_/1e6;
}
const char* RegionalTriangleProfile::counterName(uint32_t i) {
  static constexpr const char* names[]{"requests","failed-requests","invalid-requests","clusters",
      "invalid-clusters","real-triangles","padding-triangles","invalid-triangles","degenerate-3d",
      "nonfinite","eye-crossing","outside","clipped","inside","projected-degenerate",
      "front-facing","back-facing","culled-facing","raster-candidates","coverage-triangles",
      "zero-center-boxes","tiny-box-triangles","all-tiny-clusters","mixed-clusters","all-tiny-triangles"};
  static_assert(std::size(names)==AreaFirst);
  if(i==ClusterVertices)return "cluster-vertices";
  return i<AreaFirst?names[i]:"histogram";
}
} // namespace ovr::detail
