// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "filterable_area_shadows.h"
#include "area_moments_comp.h"
#include "area_moments_downsample_comp.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <ovr/detail/filterable_area_shadows.h>
#include <stdexcept>
#include <string>
#include <utility>

namespace ovr::detail {
namespace {
constexpr VkFormat format=VK_FORMAT_R16G16B16A16_SFLOAT;
void check(VkResult result) {
  if(result!=VK_SUCCESS)throw std::runtime_error("Filterable area shadows Vulkan error "+std::to_string(result));
}
struct Work {uint32_t view,side,level;float exponent,A,B,inverseFar,padding;};
static_assert(sizeof(Work)==32);
void barrier(VkCommandBuffer cmd,VkImage image,uint32_t levels,uint32_t layers,
             VkImageLayout oldLayout,VkImageLayout newLayout,VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess,VkPipelineStageFlags2 destination,VkAccessFlags2 destinationAccess,
             uint32_t firstLevel=0) {
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  b.image=image;b.oldLayout=oldLayout;b.newLayout=newLayout;
  b.srcStageMask=source;b.srcAccessMask=sourceAccess;b.dstStageMask=destination;b.dstAccessMask=destinationAccess;
  b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,firstLevel,levels,0,layers};
  VkDependencyInfo d{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};d.imageMemoryBarrierCount=1;d.pImageMemoryBarriers=&b;
  vkCmdPipelineBarrier2(cmd,&d);
}
}
FilterableAreaShadows::FilterableAreaShadows(VkPhysicalDevice physical,VkDevice device,float exponent)
    :physical_(physical),device_(device),exponent_(exponent) {
  if(!std::isfinite(exponent) || exponent<1 || exponent>5.5f)
    throw std::invalid_argument("FP16 area moment exponent must be in [1,5.5]");
  VkFormatProperties properties{};vkGetPhysicalDeviceFormatProperties(physical,format,&properties);
  const auto required=VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT|VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT|
                      VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
  if((properties.optimalTilingFeatures&required)!=required)
    throw std::runtime_error("Filterable RGBA16F area shadow images are unavailable");
  VkShaderModule module{};
  try {
    const VkDescriptorSetLayoutBinding bindings[]{
      {0,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {1,VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {2,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {3,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr}};
    VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    dl.bindingCount=4;dl.pBindings=bindings;check(vkCreateDescriptorSetLayout(device_,&dl,nullptr,&descriptorLayout_));
    const VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,72},{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,36},
                                      {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,36}};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=36;pool.poolSizeCount=3;pool.pPoolSizes=sizes;check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    for(auto&slot:slots_) {
      const std::array<VkDescriptorSetLayout,12> layouts={descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_,
        descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_,descriptorLayout_};
      VkDescriptorSetAllocateInfo a{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      a.descriptorPool=pool_;a.descriptorSetCount=12;a.pSetLayouts=layouts.data();
      check(vkAllocateDescriptorSets(device_,&a,slot.sets.data()));
      allocateBuffer(sizeof(Work)*shadowViewLimit,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                     slot.work,slot.workMemory,slot.mappedWork);
      allocateBuffer(16,VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,slot.parameters,slot.parameterMemory,slot.mappedParameters);
    }
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.minFilter=sampler.magFilter=VK_FILTER_LINEAR;sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod=11;check(vkCreateSampler(device_,&sampler,nullptr,&sampler_));
    sampler.minFilter=sampler.magFilter=VK_FILTER_NEAREST;sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.maxLod=0;check(vkCreateSampler(device_,&sampler,nullptr,&depthSampler_));
    const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(uint32_t)};
    VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pl.setLayoutCount=1;pl.pSetLayouts=&descriptorLayout_;pl.pushConstantRangeCount=1;pl.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device_,&pl,nullptr,&layout_));
    VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    sm.codeSize=sizeof(area_moments_comp_spv);sm.pCode=area_moments_comp_spv;
    check(vkCreateShaderModule(device_,&sm,nullptr,&module));
    VkComputePipelineCreateInfo p{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    p.layout=layout_;p.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    p.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;p.stage.module=module;p.stage.pName="main";
    check(vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&p,nullptr,&pipeline_));
    vkDestroyShaderModule(device_,module,nullptr);
    module={};sm.codeSize=sizeof(area_moments_downsample_comp_spv);sm.pCode=area_moments_downsample_comp_spv;
    check(vkCreateShaderModule(device_,&sm,nullptr,&module));p.stage.module=module;
    check(vkCreateComputePipelines(device_,VK_NULL_HANDLE,1,&p,nullptr,&downsample_));
    vkDestroyShaderModule(device_,module,nullptr);module={};
  } catch(...) {
    for(auto&slot:slots_)releaseBuffers(slot);
    if(module)vkDestroyShaderModule(device_,module,nullptr);
    if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
    if(downsample_)vkDestroyPipeline(device_,downsample_,nullptr);
    if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
    if(sampler_)vkDestroySampler(device_,sampler_,nullptr);
    if(depthSampler_)vkDestroySampler(device_,depthSampler_,nullptr);
    if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
    if(descriptorLayout_)vkDestroyDescriptorSetLayout(device_,descriptorLayout_,nullptr);
    throw;
  }
}
void FilterableAreaShadows::release(Atlas& atlas) {
  if(atlas.sampled)vkDestroyImageView(device_,atlas.sampled,nullptr);
  for(auto view:atlas.mips)if(view)vkDestroyImageView(device_,view,nullptr);
  if(atlas.image)vkDestroyImage(device_,atlas.image,nullptr);
  if(atlas.memory)vkFreeMemory(device_,atlas.memory,nullptr);
  atlas={};
}
void FilterableAreaShadows::releaseBuffers(Slot&slot) {
  if(slot.mappedWork)vkUnmapMemory(device_,slot.workMemory);
  if(slot.mappedParameters)vkUnmapMemory(device_,slot.parameterMemory);
  for(auto pair:{std::pair{slot.work,slot.workMemory},std::pair{slot.parameters,slot.parameterMemory}}) {
    if(pair.first)vkDestroyBuffer(device_,pair.first,nullptr);
    if(pair.second)vkFreeMemory(device_,pair.second,nullptr);
  }
  slot.work=slot.parameters={};slot.workMemory=slot.parameterMemory={};
  slot.mappedWork=slot.mappedParameters=nullptr;
}
void FilterableAreaShadows::allocateBuffer(VkDeviceSize size,VkBufferUsageFlags usage,
    VkBuffer&buffer,VkDeviceMemory&memory,void*&mapped) {
  VkBufferCreateInfo b{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};b.size=size;b.usage=usage;
  check(vkCreateBuffer(device_,&b,nullptr,&buffer));
  VkMemoryRequirements requirements{};vkGetBufferMemoryRequirements(device_,buffer,&requirements);
  VkPhysicalDeviceMemoryProperties properties{};vkGetPhysicalDeviceMemoryProperties(physical_,&properties);
  uint32_t type=0;for(;type<properties.memoryTypeCount;++type)
    if((requirements.memoryTypeBits&(1u<<type)) &&
       (properties.memoryTypes[type].propertyFlags&(VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT))==
       (VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT))break;
  if(type==properties.memoryTypeCount)throw std::runtime_error("No coherent area shadow parameter memory");
  VkMemoryAllocateInfo a{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};a.allocationSize=requirements.size;a.memoryTypeIndex=type;
  check(vkAllocateMemory(device_,&a,nullptr,&memory));check(vkBindBufferMemory(device_,buffer,memory,0));
  check(vkMapMemory(device_,memory,0,size,0,&mapped));
}
FilterableAreaShadows::~FilterableAreaShadows() {
  release(atlas_);
  for(auto&slot:slots_)releaseBuffers(slot);
  if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
  if(downsample_)vkDestroyPipeline(device_,downsample_,nullptr);
  if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
  if(sampler_)vkDestroySampler(device_,sampler_,nullptr);
  if(depthSampler_)vkDestroySampler(device_,depthSampler_,nullptr);
  if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(descriptorLayout_)vkDestroyDescriptorSetLayout(device_,descriptorLayout_,nullptr);
}
bool FilterableAreaShadows::prepare(unsigned index,const ShadowPlan&plan,VkImageView depth,
                                    const FilterableAreaShadowEvaluation& evaluation) {
  validateFilterableAreaShadowEvaluation(evaluation);
  auto&slot=slots_.at(index);
  const float parameters[]{exponent_,evaluation.bleedReduction,evaluation.softness,float(evaluation.taps)};
  std::memcpy(slot.mappedParameters,parameters,sizeof(parameters));
  const bool hasAreaViews=std::any_of(plan.lights.begin(),plan.lights.end(),[](const auto& light) {
    return light.intensityType[3]>2.5f && light.axisU[3]>0 &&
           (uint32_t(light.axisV[3])&OVR_SHADOW_VIEW_MASK)!=0;
  });
  // The lighting descriptor remains valid even when no rectangle needs a
  // shadow. Do not allocate a full moment atlas for directional/point views:
  // sparse scenes give those views large tiles despite never sampling moments.
  // Keep an existing atlas through temporary light/effect removal so toggling
  // shadows does not resize resources or wait for every queued reader.
  const uint32_t side=hasAreaViews?plan.tileSize:std::max(atlas_.side,1u);
  const uint32_t layers=hasAreaViews?std::max(plan.count,1u):std::max(atlas_.layers,1u);
  const bool changed=atlas_.side!=side || atlas_.layers<layers;
  if(changed) {
    Atlas next{};next.generation=atlas_.generation+1;next.side=side;next.layers=layers;next.levels=std::bit_width(side);
    try {
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};image.imageType=VK_IMAGE_TYPE_2D;image.format=format;
      image.extent={side,side,1};image.mipLevels=next.levels;image.arrayLayers=layers;image.samples=VK_SAMPLE_COUNT_1_BIT;
      image.usage=VK_IMAGE_USAGE_STORAGE_BIT|VK_IMAGE_USAGE_SAMPLED_BIT;image.tiling=VK_IMAGE_TILING_OPTIMAL;
      check(vkCreateImage(device_,&image,nullptr,&next.image));
      VkMemoryRequirements requirements{};vkGetImageMemoryRequirements(device_,next.image,&requirements);
      VkPhysicalDeviceMemoryProperties memory{};vkGetPhysicalDeviceMemoryProperties(physical_,&memory);
      uint32_t type=0;for(;type<memory.memoryTypeCount;++type)
        if((requirements.memoryTypeBits&(1u<<type)) && (memory.memoryTypes[type].propertyFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))break;
      if(type==memory.memoryTypeCount)throw std::runtime_error("No device-local area shadow memory");
      VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocation.allocationSize=requirements.size;allocation.memoryTypeIndex=type;next.bytes=requirements.size;
      check(vkAllocateMemory(device_,&allocation,nullptr,&next.memory));check(vkBindImageMemory(device_,next.image,next.memory,0));
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image=next.image;view.viewType=VK_IMAGE_VIEW_TYPE_2D_ARRAY;view.format=format;
      view.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,next.levels,0,layers};
      check(vkCreateImageView(device_,&view,nullptr,&next.sampled));
      for(uint32_t level=0;level<next.levels;++level) {
        view.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,level,1,0,layers};
        check(vkCreateImageView(device_,&view,nullptr,&next.mips[level]));
      }
    } catch(...) {release(next);throw;}
    // Ordinary frame readers share this image. Allocation tiers change rarely;
    // retire every reader before replacing views or freeing their storage.
    try {check(vkDeviceWaitIdle(device_));} catch(...) {release(next);throw;}
    release(atlas_);atlas_=next;
  }
  if(slot.atlasGeneration==atlas_.generation && slot.depth==depth)return false;
  for(uint32_t level=0;level<atlas_.levels;++level) {
    const VkDescriptorImageInfo infos[]{{depthSampler_,depth,VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL},
      {VK_NULL_HANDLE,atlas_.mips[level],VK_IMAGE_LAYOUT_GENERAL},{sampler_,atlas_.mips[level?level-1:0],VK_IMAGE_LAYOUT_GENERAL}};
    VkWriteDescriptorSet writes[3]{};
    for(uint32_t i=0;i<3;++i) {
      writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=slot.sets[level];writes[i].dstBinding=i;
      writes[i].descriptorCount=1;writes[i].descriptorType=i==1?VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      writes[i].pImageInfo=&infos[i];
    }
    vkUpdateDescriptorSets(device_,3,writes,0,nullptr);
    const VkDescriptorBufferInfo buffer{slot.work,0,sizeof(Work)*shadowViewLimit};
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet=slot.sets[level];write.dstBinding=3;write.descriptorCount=1;
    write.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;write.pBufferInfo=&buffer;
    vkUpdateDescriptorSets(device_,1,&write,0,nullptr);
  }
  slot.depth=depth;slot.atlasGeneration=atlas_.generation;
  return changed;
}
VkDescriptorImageInfo FilterableAreaShadows::sampled() const {
  return {sampler_,atlas_.sampled,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
}
VkDescriptorBufferInfo FilterableAreaShadows::evaluation(unsigned index) const {
  return {slots_.at(index).parameters,0,16};
}
uint32_t FilterableAreaShadows::record(VkCommandBuffer cmd,unsigned index,const ShadowPlan&plan,
                                   std::span<const uint64_t> epochs) {
  auto&slot=slots_.at(index);
  if(!epochs.empty() && epochs.size()<plan.count)
    throw std::invalid_argument("Incomplete filterable shadow view epochs");
  // Commit these certificates only after successful queue submission. A frame
  // abandoned during command recording must not publish unexecuted moments.
  atlas_.pending={};
  auto*work=static_cast<Work*>(slot.mappedWork);uint32_t workCount=0;
  for(const auto&light:plan.lights) {
    if(light.intensityType[3]<=2.5f || light.axisU[3]<=0)continue;
    const auto first=uint32_t(light.axisU[3])-1u,count=uint32_t(light.axisV[3])&OVR_SHADOW_VIEW_MASK;
    for(uint32_t view=first;view<first+count;++view) {
      const auto &previous=atlas_.views.at(view);
      const std::array<float,2> coefficients{light.params[0],light.params[1]};
      if(!atlas_.initialized || !previous.valid || epochs.empty() ||
         previous.epoch!=epochs[view] || previous.matrix!=plan.matrices[view] ||
         previous.coefficients!=coefficients) {
        const auto [A,B]=coefficients;
        work[workCount++]={view,atlas_.side,0,exponent_,A,B,(A-1.f)/(-B),0};
      }
      atlas_.pending[view]={epochs.empty()?0:epochs[view],plan.matrices[view],coefficients,true};
    }
  }
  if(workCount==0 && atlas_.initialized)return 0;
  barrier(cmd,atlas_.image,atlas_.levels,atlas_.layers,
    atlas_.initialized?VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_UNDEFINED,VK_IMAGE_LAYOUT_GENERAL,
    atlas_.initialized?VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT:VK_PIPELINE_STAGE_2_NONE,
    atlas_.initialized?(VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT):0,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  for(uint32_t level=0;level<atlas_.levels;++level) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,level?downsample_:pipeline_);
    vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,layout_,0,1,&slot.sets[level],0,nullptr);
    vkCmdPushConstants(cmd,layout_,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(level),&level);
    if(workCount)vkCmdDispatch(cmd,((atlas_.side>>level)+7)/8,((atlas_.side>>level)+7)/8,workCount);
    barrier(cmd,atlas_.image,1,atlas_.layers,VK_IMAGE_LAYOUT_GENERAL,VK_IMAGE_LAYOUT_GENERAL,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,level);
  }
  barrier(cmd,atlas_.image,atlas_.levels,atlas_.layers,VK_IMAGE_LAYOUT_GENERAL,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
  return workCount;
}
}
