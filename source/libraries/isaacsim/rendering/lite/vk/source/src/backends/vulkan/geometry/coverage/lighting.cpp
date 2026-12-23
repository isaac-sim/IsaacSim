// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "lighting.h"
#include "coverage_lighting_comp.h"
#include <ovr/detail/cluster.h>
#include <algorithm>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY || r==VK_ERROR_OUT_OF_DEVICE_MEMORY || r==VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Coverage lighting allocation/pipeline unavailable");
  if(r!=VK_SUCCESS)throw std::runtime_error("Coverage lighting Vulkan error "+std::to_string(r));
}
void barrier(VkCommandBuffer cmd,VkPipelineStageFlags to=VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,to,0,1,&b,0,nullptr,0,nullptr);
}
} // namespace
struct CoverageLighting::Impl {
  VkPhysicalDevice physical;VkDevice device;AllocateGeometry allocate;
  VkDescriptorSetLayout descriptors{};VkDescriptorPool pool{};VkSampler sampler{};
  std::unique_ptr<ComputeProgram> program;
  struct Slot {
    VkImage image{};VkDeviceMemory memory{};VkImageView view{};VkDescriptorSet set{};
    GeometryAllocation state;
    uint32_t candidates{},lights{};
    bool initialized{},active{},recorded{};
  };
  std::array<Slot,3> slots;
  Impl(VkPhysicalDevice p,VkDevice d,VkPipelineCache cache,AllocateGeometry a):physical(p),device(d),allocate(std::move(a)) {
    try {
      VkFormatProperties format;vkGetPhysicalDeviceFormatProperties(p,VK_FORMAT_R16G16B16A16_SFLOAT,&format);
      constexpr auto need=VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT|VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT|VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
      VkImageFormatProperties properties{};
      const auto supported=vkGetPhysicalDeviceImageFormatProperties(p,VK_FORMAT_R16G16B16A16_SFLOAT,VK_IMAGE_TYPE_3D,
        VK_IMAGE_TILING_OPTIMAL,VK_IMAGE_USAGE_STORAGE_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,0,&properties);
      if(supported==VK_ERROR_FORMAT_NOT_SUPPORTED || (format.optimalTilingFeatures&need)!=need ||
          properties.maxExtent.width<width*9 || properties.maxExtent.height<height || properties.maxExtent.depth<depth)
        throw ComputeProgram::Unavailable("Filtered 3D coverage lighting unavailable");
      check(supported);
      const VkDescriptorSetLayoutBinding binding{0,VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr};
      VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};dl.bindingCount=1;dl.pBindings=&binding;
      check(vkCreateDescriptorSetLayout(d,&dl,nullptr,&descriptors));
      program=std::make_unique<ComputeProgram>(p,d,coverage_lighting_comp_spv,5,16,BindingCount,cache,descriptors);
      if(program->limits.maxComputeWorkGroupCount[0]<width*height*depth)
        throw ComputeProgram::Unavailable("Coverage lighting dispatch unavailable");
      const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,3};
      VkDescriptorPoolCreateInfo pi{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};pi.maxSets=3;pi.poolSizeCount=1;pi.pPoolSizes=&size;
      check(vkCreateDescriptorPool(d,&pi,nullptr,&pool));
      VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};ai.descriptorPool=pool;ai.descriptorSetCount=1;ai.pSetLayouts=&descriptors;
      for(auto& s:slots)check(vkAllocateDescriptorSets(d,&ai,&s.set));
      VkSamplerCreateInfo si{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};si.magFilter=si.minFilter=VK_FILTER_LINEAR;
      si.addressModeU=si.addressModeV=si.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
      check(vkCreateSampler(d,&si,nullptr,&sampler));
    } catch(...) {destroy();throw;}
  }
  void release(Slot& s) {
    vkDestroyImageView(device,s.view,nullptr);vkDestroyImage(device,s.image,nullptr);vkFreeMemory(device,s.memory,nullptr);
    s.view={};s.image={};s.memory={};s.state={};s.initialized=false;
  }
  void destroy() {
    program.reset();for(auto& s:slots)release(s);
    vkDestroySampler(device,sampler,nullptr);vkDestroyDescriptorPool(device,pool,nullptr);vkDestroyDescriptorSetLayout(device,descriptors,nullptr);
  }
  ~Impl(){destroy();}
  void provision(Slot& s) {
    if(s.image)return;
    try {
      s.state=allocate(sizeof(State),VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT,false);
      if(!s.state.owner)throw ComputeProgram::Unavailable("Coverage light metadata allocation declined");
      VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};info.imageType=VK_IMAGE_TYPE_3D;
      info.format=VK_FORMAT_R16G16B16A16_SFLOAT;info.extent={width*9,height,depth};info.mipLevels=info.arrayLayers=1;
      info.samples=VK_SAMPLE_COUNT_1_BIT;info.tiling=VK_IMAGE_TILING_OPTIMAL;info.usage=VK_IMAGE_USAGE_STORAGE_BIT|VK_IMAGE_USAGE_SAMPLED_BIT;
      check(vkCreateImage(device,&info,nullptr,&s.image));
      VkMemoryRequirements need;vkGetImageMemoryRequirements(device,s.image,&need);
      VkPhysicalDeviceMemoryProperties memory;vkGetPhysicalDeviceMemoryProperties(physical,&memory);
      uint32_t type=UINT32_MAX;
      for(uint32_t i=0;i<memory.memoryTypeCount;++i)if((need.memoryTypeBits&(1u<<i)) &&
          (memory.memoryTypes[i].propertyFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {type=i;break;}
      if(type==UINT32_MAX)throw ComputeProgram::Unavailable("Coverage lighting memory unavailable");
      VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};ai.allocationSize=need.size;ai.memoryTypeIndex=type;
      check(vkAllocateMemory(device,&ai,nullptr,&s.memory));check(vkBindImageMemory(device,s.image,s.memory,0));
      VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};vi.image=s.image;vi.viewType=VK_IMAGE_VIEW_TYPE_3D;
      vi.format=info.format;vi.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
      check(vkCreateImageView(device,&vi,nullptr,&s.view));
      const VkDescriptorImageInfo image{VK_NULL_HANDLE,s.view,VK_IMAGE_LAYOUT_GENERAL};
      VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};write.dstSet=s.set;write.descriptorCount=1;
      write.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;write.pImageInfo=&image;vkUpdateDescriptorSets(device,1,&write,0,nullptr);
    } catch(...) {release(s);throw;}
  }
};
CoverageLighting::CoverageLighting(VkPhysicalDevice p,VkDevice d,VkPipelineCache c,AllocateGeometry a)
    :impl_(std::make_unique<Impl>(p,d,c,std::move(a))) {}
CoverageLighting::~CoverageLighting()=default;
void CoverageLighting::prepare(unsigned slot,const std::array<VkDescriptorBufferInfo,Field>& input,
    CoverageDrawWork::Limits limits,uint32_t lightCount) {
  auto& p=*impl_;auto& s=p.slots.at(slot);
  if(s.active)throw std::logic_error("Coverage lighting slot was not retired");
  if(lightCount>maxLights)throw ComputeProgram::Unavailable("Coverage light count exceeds field budget");
  const auto sizes=CoverageDrawWork::bufferBytes(limits);
  if((limits.candidates+31)/32>p.program->limits.maxComputeWorkGroupCount[0] ||
      (limits.candidates*4+31)/32>p.program->limits.maxComputeWorkGroupCount[0])
    throw ComputeProgram::Unavailable("Coverage lighting fit dispatch exceeds device limits");
  p.provision(s);
  std::array<VkDescriptorBufferInfo,BindingCount> buffers;
  std::copy(input.begin(),input.end(),buffers.begin());buffers[Field]=s.state.buffer;
  const std::array<VkDeviceSize,BindingCount> bytes{sizes[CoverageDrawWork::Work],sizes[CoverageDrawWork::Prototypes],
    sizes[CoverageDrawWork::Instances],sizes[CoverageDrawWork::Directions],sizes[CoverageDrawWork::Requests],
    sizes[CoverageDrawWork::Metadata],sizes[CoverageDrawWork::ControlBuffer],sizes[CoverageDrawWork::Accepted],
    VkDeviceSize(std::max(1u,lightCount))*sizeof(LightRecord),sizeof(State)};
  std::array<VkWriteDescriptorSet,BindingCount> writes{};
  for(unsigned i=0;i<BindingCount;++i) {
    const auto& b=buffers[i];
    if(!b.buffer || b.range<bytes[i] || b.range>p.program->limits.maxStorageBufferRange ||
        b.offset%p.program->limits.minStorageBufferOffsetAlignment || b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage light buffer");
    for(unsigned j=Control;j<BindingCount;++j)if(j!=Lights && i!=j) {
      const auto& out=buffers[j];
      if(b.buffer==out.buffer && b.offset<out.offset+out.range && out.offset<b.offset+b.range)
        throw std::invalid_argument("Aliased coverage lighting output");
    }
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=p.program->sets[slot];w.dstBinding=i;
    w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.descriptorCount=1;w.pBufferInfo=&b;
  }
  vkUpdateDescriptorSets(p.device,writes.size(),writes.data(),0,nullptr);
  s.candidates=limits.candidates;s.lights=lightCount;s.active=true;s.recorded=false;
}
void CoverageLighting::record(VkCommandBuffer cmd,unsigned slot) {
  auto& p=*impl_;auto& s=p.slots.at(slot);
  if(!cmd || !s.active || s.recorded)throw std::logic_error("Invalid coverage lighting recording order");
  barrier(cmd);
  VkImageMemoryBarrier image{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};image.image=s.image;
  image.oldLayout=s.initialized?VK_IMAGE_LAYOUT_GENERAL:VK_IMAGE_LAYOUT_UNDEFINED;image.newLayout=VK_IMAGE_LAYOUT_GENERAL;
  image.srcQueueFamilyIndex=image.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  image.srcAccessMask=s.initialized?VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT:0;
  image.dstAccessMask=VK_ACCESS_SHADER_WRITE_BIT;image.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,0,0,nullptr,0,nullptr,1,&image);
  const VkDescriptorSet sets[]{p.program->sets[slot],s.set};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.program->layout,0,2,sets,0,nullptr);
  const std::array<uint32_t,4> push{s.candidates,s.lights,0,0};
  vkCmdPushConstants(cmd,p.program->layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push.data());
  for(unsigned phase=0;phase<5;++phase) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.program->pipelines[phase]);
    if(phase==1)vkCmdDispatchIndirect(cmd,s.state.buffer.buffer,s.state.buffer.offset);
    else vkCmdDispatch(cmd,phase==3?width*height*depth:phase==4?std::max(1u,(s.candidates+31)/32):1u,1,1);
    barrier(cmd,phase==0?VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT:VK_PIPELINE_STAGE_ALL_COMMANDS_BIT);
  }
  s.recorded=true;
}
void CoverageLighting::submitted(unsigned slot) {
  auto& s=impl_->slots.at(slot);if(!s.active || !s.recorded)throw std::logic_error("Invalid coverage light submission");
  s.initialized=true;
}
void CoverageLighting::abort(unsigned slot) {auto& s=impl_->slots.at(slot);s.active=s.recorded=false;}
void CoverageLighting::retire(unsigned slot) {abort(slot);}
VkDescriptorImageInfo CoverageLighting::image(unsigned slot) const {
  return {impl_->sampler,impl_->slots.at(slot).view,VK_IMAGE_LAYOUT_GENERAL};
}
VkDescriptorBufferInfo CoverageLighting::state(unsigned slot) const {return impl_->slots.at(slot).state.buffer;}
} // namespace ovr::detail
