// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "composition.h"
#include "coverage_composition_comp.h"
#include <algorithm>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY||r==VK_ERROR_OUT_OF_DEVICE_MEMORY)
    throw ComputeProgram::Unavailable("Coverage composition allocation unavailable");
  if(r!=VK_SUCCESS)throw std::runtime_error("Coverage composition Vulkan error "+std::to_string(r));
}
void dependency(VkCommandBuffer cmd) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
  b.srcAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  b.dstAccessMask=VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT;
  vkCmdPipelineBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,0,1,&b,0,nullptr,0,nullptr);
}
}
std::array<VkDeviceSize,CoverageComposition::BindingCount> CoverageComposition::bufferBytes(Limits l) {
  const auto list=CoverageFootprintLists::bufferBytes({l.width,l.height,l.footprints,l.entries});
  if(l.sampleSide!=1&&l.sampleSide!=2&&l.sampleSide!=4)throw std::invalid_argument("Invalid coverage sample grid");
  return {list[CoverageFootprintLists::Footprints],list[CoverageFootprintLists::Control],
      list[CoverageFootprintLists::Heads],list[CoverageFootprintLists::Entries],VkDeviceSize(std::max(1u,l.footprints))*16};
}
CoverageComposition::CoverageComposition(VkPhysicalDevice physical,VkDevice device,VkPipelineCache cache):device_(device) {
  try {
    VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);const auto& l=p.limits;
    if(l.maxComputeWorkGroupInvocations<64||l.maxComputeWorkGroupSize[0]<64||l.maxComputeSharedMemorySize<64*16||
       l.maxPushConstantsSize<32||l.maxBoundDescriptorSets<2||l.maxPerStageDescriptorStorageBuffers<BindingCount||
       l.maxDescriptorSetStorageBuffers<BindingCount||l.maxPerStageDescriptorSampledImages<2||
       l.maxDescriptorSetSampledImages<2||l.maxPerStageDescriptorSamplers<2||l.maxDescriptorSetSamplers<2||
       l.maxPerStageDescriptorStorageImages<1||l.maxDescriptorSetStorageImages<1)
      throw ComputeProgram::Unavailable("Coverage composition device limits");
    VkFormatProperties f;vkGetPhysicalDeviceFormatProperties(physical,VK_FORMAT_R16G16B16A16_SFLOAT,&f);
    if(!(f.optimalTilingFeatures&VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT))
      throw ComputeProgram::Unavailable("Coverage composition output format");
    const VkDescriptorSetLayoutBinding bindings[]{
      {0,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {1,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
      {2,VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr}};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount=3;layout.pBindings=bindings;check(vkCreateDescriptorSetLayout(device,&layout,nullptr,&images_));
    const VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,6},{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,3}};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};pool.maxSets=3;pool.poolSizeCount=2;pool.pPoolSizes=sizes;
    check(vkCreateDescriptorPool(device,&pool,nullptr,&pool_));
    const VkDescriptorSetLayout layouts[]{images_,images_,images_};
    VkDescriptorSetAllocateInfo a{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    a.descriptorPool=pool_;a.descriptorSetCount=3;a.pSetLayouts=layouts;check(vkAllocateDescriptorSets(device,&a,sets_.data()));
    program_=std::make_unique<ComputeProgram>(physical,device,coverage_composition_comp_spv,3,32,BindingCount,cache,images_);
  } catch(...){destroy();throw;}
}
CoverageComposition::~CoverageComposition(){destroy();}
void CoverageComposition::destroy(){program_.reset();vkDestroyDescriptorPool(device_,pool_,nullptr);vkDestroyDescriptorSetLayout(device_,images_,nullptr);}
void CoverageComposition::prepare(unsigned frame,const std::array<VkDescriptorBufferInfo,BindingCount>& buffers,
    const Image& color,const Image& depth,const Image& output,Limits l) {
  auto& f=frames_.at(frame);f.ready=false;const auto bytes=bufferBytes(l);const auto& limits=program_->limits;
  const uint64_t groups=(uint64_t(l.width)*l.height*l.sampleSide*l.sampleSide+63)/64;
  if(groups>uint64_t(std::min(65535u,limits.maxComputeWorkGroupCount[0]))*limits.maxComputeWorkGroupCount[1])
    throw ComputeProgram::Unavailable("Coverage composition dispatch limits");
  for(unsigned i=0;i<BindingCount;++i) {
    const auto b=buffers[i];
    if(!b.buffer||b.range<bytes[i]||b.range>limits.maxStorageBufferRange||b.offset%4||
       b.offset%limits.minStorageBufferOffsetAlignment||b.offset>UINT64_MAX-b.range)
      throw std::invalid_argument("Invalid coverage composition buffer");
  }
  const std::array<const Image*,3> images{&color,&depth,&output};
  for(unsigned i=0;i<3;++i) {
    const auto& image=*images[i];const auto side=i==2?1u:l.sampleSide;
    if(!image.image||!image.view.imageView||image.width>limits.maxImageDimension2D||image.height>limits.maxImageDimension2D||
       image.width!=uint64_t(l.width)*side||image.height!=uint64_t(l.height)*side||
       (i==2?image.view.imageLayout!=VK_IMAGE_LAYOUT_GENERAL:(!image.view.sampler||
        (image.view.imageLayout!=VK_IMAGE_LAYOUT_GENERAL&&image.view.imageLayout!=VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL&&
         !(i==1&&(image.view.imageLayout==VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL||
                   image.view.imageLayout==VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL))))))
      throw std::invalid_argument("Invalid coverage composition image");
    for(unsigned j=0;j<i;++j)if(image.image==images[j]->image||image.view.imageView==images[j]->view.imageView)
      throw std::invalid_argument("Aliased coverage composition images");
  }
  if((color.format!=VK_FORMAT_R16G16B16A16_SFLOAT&&color.format!=VK_FORMAT_R32G32B32A32_SFLOAT)||
     (depth.format!=VK_FORMAT_D32_SFLOAT&&depth.format!=VK_FORMAT_R32_SFLOAT)||output.format!=VK_FORMAT_R16G16B16A16_SFLOAT)
    throw std::invalid_argument("Invalid coverage composition format");
  std::array<VkWriteDescriptorSet,BindingCount+3> writes{};
  for(unsigned i=0;i<writes.size();++i) {
    auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.descriptorCount=1;
    if(i<BindingCount){w.dstSet=program_->sets[frame];w.dstBinding=i;w.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;w.pBufferInfo=&buffers[i];}
    else {w.dstSet=sets_[frame];w.dstBinding=i-BindingCount;w.descriptorType=i==BindingCount+2?VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;w.pImageInfo=&images[i-BindingCount]->view;}
  }
  vkUpdateDescriptorSets(device_,writes.size(),writes.data(),0,nullptr);f={l,true};
}
void CoverageComposition::record(VkCommandBuffer cmd,unsigned frame) {
  const auto& f=frames_.at(frame);const auto& l=f.limits;if(!cmd||!f.ready)throw std::logic_error("Unprepared coverage composition");
  const uint32_t width=std::min(65535u,program_->limits.maxComputeWorkGroupCount[0]);
  const uint32_t phase=l.sampleSide==1?0:l.sampleSide==2?1:2;
  const std::array<uint32_t,8> push{l.width,l.height,l.reversedDepth?1u:0u,width,0,0,0,0};
  dependency(cmd);const VkDescriptorSet sets[]{program_->sets[frame],sets_[frame]};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_->layout,0,2,sets,0,nullptr);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,program_->pipelines[phase]);
  vkCmdPushConstants(cmd,program_->layout,VK_SHADER_STAGE_COMPUTE_BIT,0,sizeof(push),push.data());
  const uint32_t groups=(uint64_t(l.width)*l.height*l.sampleSide*l.sampleSide+63)/64;
  vkCmdDispatch(cmd,std::min(groups,width),(groups+width-1)/width,1);dependency(cmd);
}
} // namespace ovr::detail
