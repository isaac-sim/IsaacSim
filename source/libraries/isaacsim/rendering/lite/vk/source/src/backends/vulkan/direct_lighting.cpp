// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "direct_lighting.h"
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult result) {
  if(result!=VK_SUCCESS) throw std::runtime_error("Direct lighting Vulkan error "+std::to_string(result));
}
}
DirectLighting::DirectLighting(VkPhysicalDevice physical,VkDevice device):physical_(physical),device_(device) {
  try {
    VkImageFormatProperties supported;
    check(vkGetPhysicalDeviceImageFormatProperties(physical_,format,VK_IMAGE_TYPE_2D,VK_IMAGE_TILING_OPTIMAL,
      VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,0,&supported));
    VkDescriptorSetLayoutBinding bindings[2]{};
    for(unsigned i=0;i<2;++i) bindings[i]={i,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,
      VK_SHADER_STAGE_FRAGMENT_BIT|VK_SHADER_STAGE_COMPUTE_BIT,nullptr};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount=2;layout.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&layout,nullptr,&layout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,2};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=1;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool=pool_;allocate.descriptorSetCount=1;allocate.pSetLayouts=&layout_;
    check(vkAllocateDescriptorSets(device_,&allocate,&set_));
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter=sampler.minFilter=VK_FILTER_NEAREST;
    sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_,&sampler,nullptr,&sampler_));
  } catch(...) {destroy();throw;}
}
void DirectLighting::release(Image &image) {
  if(image.view) vkDestroyImageView(device_,image.view,nullptr);
  if(image.handle) vkDestroyImage(device_,image.handle,nullptr);
  if(image.memory) vkFreeMemory(device_,image.memory,nullptr);
  image={};
}
void DirectLighting::destroy() {
  for(auto &image:images_) release(image);
  if(sampler_) vkDestroySampler(device_,sampler_,nullptr);
  if(pool_) vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(layout_) vkDestroyDescriptorSetLayout(device_,layout_,nullptr);
}
DirectLighting::~DirectLighting() {destroy();}
void DirectLighting::ensureReadable(VkCommandBuffer command) {
  if(initialized_)return;
  VkImageMemoryBarrier2 barriers[2]{};
  for(unsigned i=0;i<2;++i) {
    auto &b=barriers[i];b={VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    b.oldLayout=VK_IMAGE_LAYOUT_UNDEFINED;b.newLayout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    b.dstStageMask=VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
    b.image=images_[i].handle;b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount=2;dependency.pImageMemoryBarriers=barriers;
  vkCmdPipelineBarrier2(command,&dependency);initialized_=true;
}
void DirectLighting::prepare(uint32_t width,uint32_t height) {
  if(width_==width && height_==height) return;
  std::array<Image,2> next{};
  try {
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_,&memory);
    for(auto &target:next) {
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      image.imageType=VK_IMAGE_TYPE_2D;image.format=format;
      image.extent={width,height,1};image.mipLevels=image.arrayLayers=1;
      image.samples=VK_SAMPLE_COUNT_1_BIT;image.tiling=VK_IMAGE_TILING_OPTIMAL;
      image.usage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT;
      check(vkCreateImage(device_,&image,nullptr,&target.handle));
      VkMemoryRequirements requirements;
      vkGetImageMemoryRequirements(device_,target.handle,&requirements);
      VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocate.allocationSize=requirements.size;
      unsigned index=0;
      for(;index<memory.memoryTypeCount;++index)
        if((requirements.memoryTypeBits&(1u<<index)) &&
          (memory.memoryTypes[index].propertyFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) break;
      if(index==memory.memoryTypeCount) throw std::runtime_error("No direct lighting image memory");
      allocate.memoryTypeIndex=index;
      check(vkAllocateMemory(device_,&allocate,nullptr,&target.memory));
      check(vkBindImageMemory(device_,target.handle,target.memory,0));
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image=target.handle;view.viewType=VK_IMAGE_VIEW_TYPE_2D;view.format=format;
      view.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
      check(vkCreateImageView(device_,&view,nullptr,&target.view));
    }
  } catch(...) {for(auto &image:next) release(image);throw;}
  for(auto &image:images_) release(image);
  images_=next;width_=width;height_=height;initialized_=false;
  VkDescriptorImageInfo infos[2]{};VkWriteDescriptorSet writes[2]{};
  for(unsigned i=0;i<2;++i) {
    infos[i]={sampler_,images_[i].view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=set_;writes[i].dstBinding=i;
    writes[i].descriptorCount=1;writes[i].descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    writes[i].pImageInfo=&infos[i];
  }
  vkUpdateDescriptorSets(device_,2,writes,0,nullptr);
}
void DirectLighting::begin(VkCommandBuffer command) {
  VkImageMemoryBarrier2 barriers[2]{};
  for(unsigned i=0;i<2;++i) {
    auto &b=barriers[i];b={VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    b.srcStageMask=initialized_?VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT:VK_PIPELINE_STAGE_2_NONE;
    b.srcAccessMask=initialized_?VK_ACCESS_2_SHADER_SAMPLED_READ_BIT:0;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
    b.dstAccessMask=VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
    b.oldLayout=initialized_?VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_UNDEFINED;
    b.newLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
    b.image=images_[i].handle;b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount=2;dependency.pImageMemoryBarriers=barriers;
  vkCmdPipelineBarrier2(command,&dependency);
}
void DirectLighting::ready(VkCommandBuffer command) {
  VkImageMemoryBarrier2 barriers[2]{};
  for(unsigned i=0;i<2;++i) {
    auto &b=barriers[i];b={VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    b.srcStageMask=VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
    b.srcAccessMask=VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    b.oldLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;b.newLayout=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
    b.image=images_[i].handle;b.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount=2;dependency.pImageMemoryBarriers=barriers;
  vkCmdPipelineBarrier2(command,&dependency);initialized_=true;
}
}
