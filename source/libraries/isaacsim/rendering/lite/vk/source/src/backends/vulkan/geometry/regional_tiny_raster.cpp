// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "regional_tiny_raster.h"
#include "regional_tiny_raster_comp.h"
#include "regional_tiny_compare_comp.h"
#include "regional_tiny_depth_vert.h"
#include "regional_tiny_resolve_vert.h"
#include "regional_tiny_resolve_frag.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <ovr/scene.h>
#include <string>

namespace ovr::detail {
namespace {
constexpr uint32_t headerWords=128, counterFirst=16, queryCount=9;
constexpr VkShaderStageFlags pushStages=VK_SHADER_STAGE_COMPUTE_BIT|
    VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT;
struct Push {
  std::array<float,16> matrix;
  std::array<uint32_t,4> limits,source,storage,viewport;
};
static_assert(sizeof(Push)==128);
void check(VkResult r) {
  if(r==VK_ERROR_OUT_OF_HOST_MEMORY || r==VK_ERROR_OUT_OF_DEVICE_MEMORY ||
      r==VK_ERROR_FORMAT_NOT_SUPPORTED)
    throw ComputeProgram::Unavailable("Regional tiny raster optional allocation/format failure");
  if(r!=VK_SUCCESS)throw std::runtime_error("Regional tiny raster Vulkan error "+std::to_string(r));
}
void memoryBarrier(VkCommandBuffer cmd,VkPipelineStageFlags from,VkAccessFlags src,
                   VkPipelineStageFlags to,VkAccessFlags dst) {
  VkMemoryBarrier b{VK_STRUCTURE_TYPE_MEMORY_BARRIER};b.srcAccessMask=src;b.dstAccessMask=dst;
  vkCmdPipelineBarrier(cmd,from,to,0,1,&b,0,nullptr,0,nullptr);
}
void depthBarrier(VkCommandBuffer cmd,VkImage image,bool begin) {
  VkImageMemoryBarrier2 b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  b.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  b.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
  b.dstStageMask=begin?VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT|VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT:
      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  b.dstAccessMask=begin?VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT|VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT:
      VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
  b.oldLayout=begin?VK_IMAGE_LAYOUT_UNDEFINED:VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
  b.newLayout=begin?VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL:VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
  b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  b.image=image;b.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount=1;dependency.pImageMemoryBarriers=&b;
  vkCmdPipelineBarrier2(cmd,&dependency);
}
}
struct RegionalTinyRaster::Impl {
  struct Image { VkImage image{};VkDeviceMemory memory{};VkImageView view{}; };
  struct Slot {
    Inputs inputs;RegionalIndirect::Limits limits{};std::vector<Bin> bins;
    Allocation control,commands,counts,metadata,binUpload,output,readback;
    Image reference,hybrid;
    uint32_t vertices{},stride{},width{},height{},jobs{},depthFirst{},statsFirst{};
    uint64_t generation{};
    bool ready{},recorded{},referenceFirst{};
  };
  VkPhysicalDevice physical{};VkDevice device{};Allocate allocate;
  VkPhysicalDeviceLimits limits{};VkPhysicalDeviceMemoryProperties memory{};
  VkImageFormatProperties depthFormat{};
  VkDescriptorSetLayout descriptors{};VkDescriptorPool pool{};VkPipelineLayout layout{};
  std::array<VkDescriptorSet,3> sets{};
  std::array<VkPipeline,3> routing{},depth{};
  VkPipeline resolve{},compare{};VkSampler sampler{};VkQueryPool queries{};
  uint32_t timestampBits{},jobCapacity{};float timestampPeriod{};
  std::unique_ptr<RegionalIndirect> indirect;
  std::array<Slot,3> slots;
  Impl(VkPhysicalDevice p,VkDevice d,Allocate a,uint32_t jobs)
      :physical(p),device(d),allocate(std::move(a)),jobCapacity(jobs) {
    if(!jobCapacity || jobCapacity>maxJobs)
      throw std::invalid_argument("Invalid regional tiny raster job capacity");
  }
  ~Impl() {
    for(auto& s:slots){destroy(s.reference);destroy(s.hybrid);}
    if(queries)vkDestroyQueryPool(device,queries,nullptr);
    for(auto p:routing)if(p)vkDestroyPipeline(device,p,nullptr);
    for(auto p:depth)if(p)vkDestroyPipeline(device,p,nullptr);
    if(resolve)vkDestroyPipeline(device,resolve,nullptr);
    if(compare)vkDestroyPipeline(device,compare,nullptr);
    if(sampler)vkDestroySampler(device,sampler,nullptr);
    if(layout)vkDestroyPipelineLayout(device,layout,nullptr);
    if(pool)vkDestroyDescriptorPool(device,pool,nullptr);
    if(descriptors)vkDestroyDescriptorSetLayout(device,descriptors,nullptr);
  }
  void destroy(Image& i) {
    if(i.view)vkDestroyImageView(device,i.view,nullptr);
    if(i.image)vkDestroyImage(device,i.image,nullptr);
    if(i.memory)vkFreeMemory(device,i.memory,nullptr);
    i={};
  }
  void image(Image& dst,uint32_t width,uint32_t height) {
    Image i;
    try {
      VkImageCreateInfo ci{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      ci.imageType=VK_IMAGE_TYPE_2D;ci.format=VK_FORMAT_D32_SFLOAT;ci.extent={width,height,1};
      ci.mipLevels=ci.arrayLayers=1;ci.samples=VK_SAMPLE_COUNT_1_BIT;ci.tiling=VK_IMAGE_TILING_OPTIMAL;
      ci.usage=VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT|VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
      check(vkCreateImage(device,&ci,nullptr,&i.image));
      VkMemoryRequirements req;vkGetImageMemoryRequirements(device,i.image,&req);
      uint32_t type=memory.memoryTypeCount;
      for(uint32_t t=0;t<memory.memoryTypeCount;++t)
        if((req.memoryTypeBits&(1u<<t)) && (memory.memoryTypes[t].propertyFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {type=t;break;}
      if(type==memory.memoryTypeCount)throw ComputeProgram::Unavailable("Regional tiny raster image memory unavailable");
      VkMemoryAllocateInfo ai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};ai.allocationSize=req.size;ai.memoryTypeIndex=type;
      check(vkAllocateMemory(device,&ai,nullptr,&i.memory));check(vkBindImageMemory(device,i.image,i.memory,0));
      VkImageViewCreateInfo vi{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};vi.image=i.image;
      vi.viewType=VK_IMAGE_VIEW_TYPE_2D;vi.format=VK_FORMAT_D32_SFLOAT;vi.subresourceRange={VK_IMAGE_ASPECT_DEPTH_BIT,0,1,0,1};
      check(vkCreateImageView(device,&vi,nullptr,&i.view));
    } catch(...) {destroy(i);throw;}
    destroy(dst);dst=i;
  }
  void reserve(Allocation& dst,VkDeviceSize size,VkBufferUsageFlags usage,bool mapped=false) {
    if(dst.owner && dst.buffer.range>=size)return;
    auto next=allocate(size,usage,mapped);
    if(!next.owner || !next.buffer.buffer || next.buffer.offset || next.buffer.range<size ||
        next.buffer.range==VK_WHOLE_SIZE || (mapped && !next.mapped))
      throw ComputeProgram::Unavailable("Regional tiny raster buffer allocation unavailable");
    dst=std::move(next);
  }
  VkShaderModule module(std::span<const uint32_t> code) {
    VkShaderModuleCreateInfo ci{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    ci.codeSize=code.size_bytes();ci.pCode=code.data();VkShaderModule m{};
    check(vkCreateShaderModule(device,&ci,nullptr,&m));return m;
  }
  void compute(std::span<const uint32_t> code,std::span<VkPipeline> outputs) {
    auto m=module(code);
    try {
      for(uint32_t phase=0;phase<outputs.size();++phase) {
        VkSpecializationMapEntry entry{0,0,sizeof(phase)};
        VkSpecializationInfo spec{1,&entry,sizeof(phase),&phase};
        VkComputePipelineCreateInfo ci{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        ci.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};ci.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT;
        ci.stage.module=m;ci.stage.pName="main";ci.stage.pSpecializationInfo=outputs.size()>1?&spec:nullptr;
        ci.layout=layout;check(vkCreateComputePipelines(device,VK_NULL_HANDLE,1,&ci,nullptr,&outputs[phase]));
      }
    } catch(...) {vkDestroyShaderModule(device,m,nullptr);throw;}
    vkDestroyShaderModule(device,m,nullptr);
  }
  void graphics(bool resolving) {
    VkShaderModule vs{},fs{};
    try {
      vs=module(resolving?std::span<const uint32_t>(regional_tiny_resolve_vert_spv):
          std::span<const uint32_t>(regional_tiny_depth_vert_spv));
      if(resolving)fs=module(regional_tiny_resolve_frag_spv);
      VkPipelineShaderStageCreateInfo stages[2]{};
      for(auto& s:stages){s.sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;s.pName="main";}
      stages[0].stage=VK_SHADER_STAGE_VERTEX_BIT;stages[0].module=vs;
      stages[1].stage=VK_SHADER_STAGE_FRAGMENT_BIT;stages[1].module=fs;
      VkPipelineVertexInputStateCreateInfo vertex{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
      VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
      assembly.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
      VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
      viewport.viewportCount=viewport.scissorCount=1;
      VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
      raster.polygonMode=VK_POLYGON_MODE_FILL;raster.lineWidth=1;
      VkPipelineMultisampleStateCreateInfo samples{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
      samples.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
      VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
      ds.depthTestEnable=ds.depthWriteEnable=VK_TRUE;ds.depthCompareOp=VK_COMPARE_OP_GREATER_OR_EQUAL;
      VkPipelineColorBlendStateCreateInfo color{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
      VkDynamicState values[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
      VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
      dynamic.dynamicStateCount=2;dynamic.pDynamicStates=values;
      VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
      rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
      VkGraphicsPipelineCreateInfo ci{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};ci.pNext=&rendering;
      ci.stageCount=resolving?2:1;ci.pStages=stages;ci.pVertexInputState=&vertex;
      ci.pInputAssemblyState=&assembly;ci.pViewportState=&viewport;ci.pRasterizationState=&raster;
      ci.pMultisampleState=&samples;ci.pDepthStencilState=&ds;ci.pColorBlendState=&color;
      ci.pDynamicState=&dynamic;ci.layout=layout;
      for(uint32_t variant=0;variant<(resolving?1u:3u);++variant) {
        raster.cullMode=variant?VK_CULL_MODE_BACK_BIT:VK_CULL_MODE_NONE;
        raster.frontFace=variant==1?VK_FRONT_FACE_CLOCKWISE:VK_FRONT_FACE_COUNTER_CLOCKWISE;
        check(vkCreateGraphicsPipelines(device,VK_NULL_HANDLE,1,&ci,nullptr,resolving?&resolve:&depth[variant]));
      }
    } catch(...) {if(vs)vkDestroyShaderModule(device,vs,nullptr);if(fs)vkDestroyShaderModule(device,fs,nullptr);throw;}
    vkDestroyShaderModule(device,vs,nullptr);if(fs)vkDestroyShaderModule(device,fs,nullptr);
  }
  void initialize() {
    VkPhysicalDeviceProperties p;vkGetPhysicalDeviceProperties(physical,&p);limits=p.limits;
    vkGetPhysicalDeviceMemoryProperties(physical,&memory);
    check(vkGetPhysicalDeviceImageFormatProperties(physical,VK_FORMAT_D32_SFLOAT,VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT|
        VK_IMAGE_USAGE_TRANSFER_SRC_BIT,0,&depthFormat));
    if(limits.maxPerStageDescriptorStorageBuffers<8 || limits.maxDescriptorSetStorageBuffers<8 ||
        limits.maxPerStageResources<10 || limits.maxPerStageDescriptorSamplers<2 ||
        limits.maxPerStageDescriptorSampledImages<2 || limits.maxDescriptorSetSamplers<2 ||
        limits.maxDescriptorSetSampledImages<2 || limits.maxPushConstantsSize<128 ||
        limits.maxComputeWorkGroupInvocations<64 || limits.maxComputeWorkGroupSize[0]<64 ||
        limits.maxComputeSharedMemorySize<8192 || !limits.maxComputeWorkGroupCount[0] ||
        !(depthFormat.sampleCounts&VK_SAMPLE_COUNT_1_BIT))
      throw ComputeProgram::Unavailable("Regional tiny raster device limits unavailable");
    std::array<VkDescriptorSetLayoutBinding,10> bindings{};
    for(uint32_t i=0;i<bindings.size();++i) {
      auto& b=bindings[i];b.binding=i;b.descriptorCount=1;
      b.descriptorType=i<8?VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      b.stageFlags=VK_SHADER_STAGE_COMPUTE_BIT;
      if(i<3)b.stageFlags|=VK_SHADER_STAGE_VERTEX_BIT;
      if(i==7)b.stageFlags|=VK_SHADER_STAGE_FRAGMENT_BIT;
    }
    VkDescriptorSetLayoutCreateInfo di{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    di.bindingCount=bindings.size();di.pBindings=bindings.data();check(vkCreateDescriptorSetLayout(device,&di,nullptr,&descriptors));
    VkPushConstantRange range{pushStages,0,sizeof(Push)};
    VkPipelineLayoutCreateInfo li{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    li.setLayoutCount=1;li.pSetLayouts=&descriptors;li.pushConstantRangeCount=1;li.pPushConstantRanges=&range;
    check(vkCreatePipelineLayout(device,&li,nullptr,&layout));
    VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,24},{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,6}};
    VkDescriptorPoolCreateInfo pi{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};pi.maxSets=3;pi.poolSizeCount=2;pi.pPoolSizes=sizes;
    check(vkCreateDescriptorPool(device,&pi,nullptr,&pool));
    std::array<VkDescriptorSetLayout,3> layouts{descriptors,descriptors,descriptors};
    VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};ai.descriptorPool=pool;
    ai.descriptorSetCount=3;ai.pSetLayouts=layouts.data();check(vkAllocateDescriptorSets(device,&ai,sets.data()));
    VkSamplerCreateInfo si{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};si.magFilter=si.minFilter=VK_FILTER_NEAREST;
    si.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
    si.addressModeU=si.addressModeV=si.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device,&si,nullptr,&sampler));
    compute(regional_tiny_raster_comp_spv,routing);compute(regional_tiny_compare_comp_spv,{&compare,1});
    graphics(false);graphics(true);
    indirect=std::make_unique<RegionalIndirect>(physical,device);
    uint32_t count=0;vkGetPhysicalDeviceQueueFamilyProperties(physical,&count,nullptr);
    std::vector<VkQueueFamilyProperties> families(count);vkGetPhysicalDeviceQueueFamilyProperties(physical,&count,families.data());
    uint32_t bits=64;bool found=false;
    for(const auto& f:families)if((f.queueFlags&(VK_QUEUE_GRAPHICS_BIT|VK_QUEUE_COMPUTE_BIT))==
        (VK_QUEUE_GRAPHICS_BIT|VK_QUEUE_COMPUTE_BIT)){found=true;bits=std::min(bits,f.timestampValidBits);}
    if(found && bits && limits.timestampComputeAndGraphics && limits.timestampPeriod>0) {
      VkQueryPoolCreateInfo qi{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};qi.queryType=VK_QUERY_TYPE_TIMESTAMP;qi.queryCount=3*queryCount;
      auto r=vkCreateQueryPool(device,&qi,nullptr,&queries);
      if(r==VK_ERROR_OUT_OF_HOST_MEMORY || r==VK_ERROR_OUT_OF_DEVICE_MEMORY)queries=VK_NULL_HANDLE;
      else check(r);
      if(queries){timestampBits=bits;timestampPeriod=limits.timestampPeriod;}
    }
  }
  void beginDepth(VkCommandBuffer cmd,const Slot& s,const Image& i) {
    depthBarrier(cmd,i.image,true);
    VkRenderingAttachmentInfo a{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};a.imageView=i.view;
    a.imageLayout=VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    a.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;a.storeOp=VK_ATTACHMENT_STORE_OP_STORE;a.clearValue.depthStencil={0,0};
    VkRenderingInfo ri{VK_STRUCTURE_TYPE_RENDERING_INFO};ri.renderArea={{0,0},{s.width,s.height}};
    ri.layerCount=1;ri.pDepthAttachment=&a;vkCmdBeginRendering(cmd,&ri);
    VkViewport vp{0,float(s.height),float(s.width),-float(s.height),0,1};
    VkRect2D rect{{0,0},{s.width,s.height}};vkCmdSetViewport(cmd,0,1,&vp);vkCmdSetScissor(cmd,0,1,&rect);
  }
  void drawHardware(VkCommandBuffer cmd,const Slot& s,VkDescriptorBufferInfo commands,VkDescriptorBufferInfo counts) {
    vkCmdBindIndexBuffer(cmd,s.inputs.arena.buffer,s.inputs.arena.offset,VK_INDEX_TYPE_UINT32);
    uint32_t bound=UINT32_MAX;
    for(const auto& bin:s.bins) {
      const auto& b=bin.slice;
      uint32_t variant=(bin.flags&RegionalTriangleProfile::CullBack)?
          ((bin.flags&RegionalTriangleProfile::Clockwise)?1u:2u):0u;
      if(variant!=bound){vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,depth[variant]);bound=variant;}
      for(uint32_t n=0;n<b.countCount;++n) {
        uint32_t offset=n*s.limits.maxDraws;
        uint32_t count=std::min(s.limits.maxDraws,b.capacity-offset);
        vkCmdDrawIndexedIndirectCount(cmd,commands.buffer,commands.offset+VkDeviceSize(b.first+offset)*20,
            counts.buffer,counts.offset+VkDeviceSize(b.firstCount+n)*4,count,20);
      }
    }
  }
};
RegionalTinyRaster::RegionalTinyRaster(VkPhysicalDevice p,VkDevice d,Allocate a,uint32_t jobs)
    :impl_(std::make_unique<Impl>(p,d,std::move(a),jobs)) {impl_->initialize();}
RegionalTinyRaster::~RegionalTinyRaster()=default;
bool RegionalTinyRaster::prepare(unsigned index,const Inputs& inputs,RegionalIndirect::Limits l,
    std::span<const Bin> bins,uint32_t vertices,uint32_t stride,uint32_t width,uint32_t height) {
  auto& p=*impl_;auto& s=p.slots.at(index);s.ready=s.recorded=false;
  if(!l.selectionMasks || !l.maskWords || bins.size()!=l.bins || !vertices ||
      (stride!=3 && stride!=11) || !width || !height || width>4096 || height>4096)
    throw std::invalid_argument("Invalid regional tiny raster preparation");
  const auto sizes=RegionalIndirect::scratchBytes(l);
  uint64_t maskFirst=16ull+l.requests*(l.transformClasses?2ull:1ull);
  uint64_t controlBytes=(maskFirst+l.maskWords)*4;
  VkDescriptorBufferInfo buffers[]{inputs.arena,inputs.source,inputs.instances,inputs.drawRequests,
      inputs.control,inputs.specifications,inputs.commands,inputs.counts};
  const VkDeviceSize minima[]{48,VkDeviceSize(vertices)*stride*4,sizeof(Instance),VkDeviceSize(l.requests)*sizeof(RegionalDraw::Request),
      controlBytes,(VkDeviceSize(l.bins)+l.requests)*16,sizes[1],sizes[2]};
  for(uint32_t i=0;i<8;++i) {
    const auto& b=buffers[i];
    if(!b.buffer || b.range<minima[i] || b.range==VK_WHOLE_SIZE || b.range>p.limits.maxStorageBufferRange ||
        b.range%4 || b.offset%4 || b.offset%p.limits.minStorageBufferOffsetAlignment ||
        b.offset>UINT64_MAX-b.range || b.range/4>UINT32_MAX)
      throw std::invalid_argument("Invalid regional tiny raster buffer");
  }
  for(const auto& bin:bins) {
    const auto& b=bin.slice;
    if(b.first>l.commands || b.capacity>l.commands-b.first || b.firstCount>l.counts ||
        b.countCount>l.counts-b.firstCount || b.countCount!=(uint64_t(b.capacity)+l.maxDraws-1)/l.maxDraws ||
        (bin.flags&~7u))throw std::invalid_argument("Invalid regional tiny raster bin");
  }
  uint32_t jobs=uint32_t(std::min<uint64_t>(p.jobCapacity,uint64_t(l.maskWords)*32));
  uint32_t depthFirst=headerWords+jobs*2;
  VkDeviceSize outputBytes=(VkDeviceSize(depthFirst)+VkDeviceSize(width)*height)*4;
  VkDeviceSize align=p.limits.minStorageBufferOffsetAlignment;
  uint32_t statsFirst=uint32_t(((VkDeviceSize(l.bins)*4+align-1)/align*align)/4);
  VkDeviceSize metadataBytes=VkDeviceSize(statsFirst)*4+sizes[0];
  if(outputBytes>p.limits.maxStorageBufferRange || metadataBytes>p.limits.maxStorageBufferRange ||
      controlBytes>p.limits.maxStorageBufferRange || width>p.limits.maxFramebufferWidth ||
      height>p.limits.maxFramebufferHeight || width>p.limits.maxImageDimension2D || height>p.limits.maxImageDimension2D ||
      width>p.depthFormat.maxExtent.width || height>p.depthFormat.maxExtent.height)return false;
  try {
    constexpr auto storage=VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    p.reserve(s.control,controlBytes,storage|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    p.reserve(s.commands,sizes[1],storage|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    p.reserve(s.counts,sizes[2],storage|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    p.reserve(s.metadata,metadataBytes,storage);
    p.reserve(s.binUpload,VkDeviceSize(l.bins)*4,VK_BUFFER_USAGE_TRANSFER_SRC_BIT,true);
    p.reserve(s.output,outputBytes,storage|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
    p.reserve(s.readback,headerWords*4,VK_BUFFER_USAGE_TRANSFER_DST_BIT,true);
    if(!s.reference.image || s.width!=width || s.height!=height) {
      p.image(s.reference,width,height);p.image(s.hybrid,width,height);
    }
    s.inputs=inputs;s.limits=l;s.bins.assign(bins.begin(),bins.end());
    s.vertices=vertices;s.stride=stride;s.width=width;s.height=height;
    s.jobs=jobs;s.depthFirst=depthFirst;s.statsFirst=statsFirst;
    auto* flags=static_cast<uint32_t*>(s.binUpload.mapped);
    for(uint32_t i=0;i<l.bins;++i)flags[i]=bins[i].flags;
    auto exact=[](const Allocation& a,VkDeviceSize bytes){auto b=a.buffer;b.range=bytes;return b;};
    std::array<VkDescriptorBufferInfo,8> descriptorBuffers{inputs.arena,inputs.source,inputs.instances,
      inputs.drawRequests,exact(s.control,controlBytes),inputs.specifications,exact(s.metadata,metadataBytes),exact(s.output,outputBytes)};
    std::array<VkDescriptorImageInfo,2> images{{{p.sampler,s.reference.view,VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL},
        {p.sampler,s.hybrid.view,VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL}}};
    std::array<VkWriteDescriptorSet,10> writes{};
    for(uint32_t i=0;i<10;++i) {
      auto& w=writes[i];w={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};w.dstSet=p.sets[index];w.dstBinding=i;w.descriptorCount=1;
      w.descriptorType=i<8?VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
      if(i<8)w.pBufferInfo=&descriptorBuffers[i];else w.pImageInfo=&images[i-8];
    }
    vkUpdateDescriptorSets(p.device,writes.size(),writes.data(),0,nullptr);
    VkDescriptorBufferInfo stats{s.metadata.buffer.buffer,VkDeviceSize(statsFirst)*4,sizes[0]};
    p.indirect->prepare(index,{inputs.arena,inputs.drawRequests,descriptorBuffers[4],inputs.specifications,
        inputs.specifications,stats,exact(s.commands,sizes[1]),exact(s.counts,sizes[2])},l,uint32_t(inputs.arena.range/4));
    s.ready=true;return true;
  } catch(const ComputeProgram::Unavailable&) {return false;}
    catch(const std::bad_alloc&) {return false;}
}
void RegionalTinyRaster::record(VkCommandBuffer cmd,unsigned index,const RegionalWork::Camera& camera) {
  auto& p=*impl_;auto& s=p.slots.at(index);
  if(!s.ready || s.recorded || camera.width!=float(s.width) || camera.height!=float(s.height) ||
      !std::all_of(camera.viewProjection.begin(),camera.viewProjection.end(),[](float v){return std::isfinite(v);}))
    throw std::invalid_argument("Unprepared regional tiny raster or invalid camera");
  const auto& l=s.limits;
  Push push{camera.viewProjection,{l.requests,l.maskWords,l.bins,16u+l.requests*(l.transformClasses?2u:1u)},
      {s.vertices,s.stride,uint32_t(l.transformClasses),uint32_t(l.gpuRequestCount)},
      {s.jobs,s.depthFirst,s.statsFirst,counterFirst},{s.width,s.height,p.limits.maxComputeWorkGroupCount[0],p.limits.subPixelPrecisionBits}};
  auto bind=[&](VkPipelineBindPoint point){vkCmdBindDescriptorSets(cmd,point,p.layout,0,1,&p.sets[index],0,nullptr);
      vkCmdPushConstants(cmd,p.layout,pushStages,0,sizeof(push),&push);};
  auto stamp=[&](uint32_t q){if(p.queries)vkCmdWriteTimestamp(cmd,VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,p.queries,index*queryCount+q);};
  if(p.queries)vkCmdResetQueryPool(cmd,p.queries,index*queryCount,queryCount);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_VERTEX_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT|VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT|VK_ACCESS_INDEX_READ_BIT);
  auto reference=[&] {
    stamp(0);p.beginDepth(cmd,s,s.reference);bind(VK_PIPELINE_BIND_POINT_GRAPHICS);
    p.drawHardware(cmd,s,s.inputs.commands,s.inputs.counts);vkCmdEndRendering(cmd);
    depthBarrier(cmd,s.reference.image,false);stamp(1);
  };
  s.referenceFirst=(s.generation++&1u)==0;
  if(s.referenceFirst)reference();
  stamp(2);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_READ_BIT|VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_READ_BIT|VK_ACCESS_TRANSFER_WRITE_BIT);
  VkBufferCopy copy{s.inputs.control.offset,0,VkDeviceSize(push.limits[3]+l.maskWords)*4};
  vkCmdCopyBuffer(cmd,s.inputs.control.buffer,s.control.buffer.buffer,1,&copy);
  copy={0,0,VkDeviceSize(l.bins)*4};vkCmdCopyBuffer(cmd,s.binUpload.buffer.buffer,s.metadata.buffer.buffer,1,&copy);
  vkCmdFillBuffer(cmd,s.output.buffer.buffer,0,headerWords*4,0);
  vkCmdFillBuffer(cmd,s.output.buffer.buffer,VkDeviceSize(s.depthFirst)*4,VkDeviceSize(s.width)*s.height*4,0);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  bind(VK_PIPELINE_BIND_POINT_COMPUTE);vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.routing[0]);
  if(l.gpuRequestCount)vkCmdDispatchIndirect(cmd,s.control.buffer.buffer,RegionalWork::finalDispatchWord*4);
  else vkCmdDispatch(cmd,std::min(l.requests,p.limits.maxComputeWorkGroupCount[0]),1,1);
  auto computeBarrier=[&]{memoryBarrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);};
  computeBarrier();vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.routing[1]);vkCmdDispatch(cmd,1,1,1);
  computeBarrier();vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.routing[2]);vkCmdDispatchIndirect(cmd,s.output.buffer.buffer,0);
  computeBarrier();stamp(3);
  p.indirect->record(cmd,index);stamp(4);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_VERTEX_SHADER_BIT|VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
      VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_INDIRECT_COMMAND_READ_BIT);
  p.beginDepth(cmd,s,s.hybrid);bind(VK_PIPELINE_BIND_POINT_GRAPHICS);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,p.resolve);vkCmdDraw(cmd,3,1,0,0);stamp(5);
  p.drawHardware(cmd,s,s.commands.buffer,s.counts.buffer);vkCmdEndRendering(cmd);depthBarrier(cmd,s.hybrid.image,false);stamp(6);
  if(!s.referenceFirst)reference();
  stamp(7);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,VK_ACCESS_MEMORY_WRITE_BIT,
      VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,VK_ACCESS_SHADER_READ_BIT|VK_ACCESS_SHADER_WRITE_BIT);
  bind(VK_PIPELINE_BIND_POINT_COMPUTE);vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.compare);
  uint32_t work=std::max(s.width*s.height,l.bins);
  vkCmdDispatch(cmd,std::min((work+63)/64,p.limits.maxComputeWorkGroupCount[0]),1,1);stamp(8);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_TRANSFER_BIT,
      VK_ACCESS_SHADER_WRITE_BIT|VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_READ_BIT);
  copy={0,0,headerWords*4};vkCmdCopyBuffer(cmd,s.output.buffer.buffer,s.readback.buffer.buffer,1,&copy);
  memoryBarrier(cmd,VK_PIPELINE_STAGE_TRANSFER_BIT,VK_ACCESS_TRANSFER_WRITE_BIT,VK_PIPELINE_STAGE_HOST_BIT,VK_ACCESS_HOST_READ_BIT);
  s.recorded=true;
}
RegionalTinyRaster::Result RegionalTinyRaster::result(unsigned index) const {
  const auto& p=*impl_;const auto& s=p.slots.at(index);Result r;
  if(!s.recorded)return r;
  r.referenceFirst=s.referenceFirst;
  const auto* words=static_cast<const uint32_t*>(s.readback.mapped);
  for(uint32_t i=0;i<CounterCount;++i)r.counters[i]=uint64_t(words[counterFirst+i*2])|(uint64_t(words[counterFirst+i*2+1])<<32);
  r.maxAbsDepth=std::bit_cast<float>(uint32_t(r.counters[MaxAbsDepthBits]));
  r.valid=!r.counters[InvalidInputs] && !r.counters[QueueOverflow] && !r.counters[InvalidBins] &&
      !r.counters[ClearMaskMismatch] && !r.counters[DepthMismatch] &&
      r.counters[SelectedClusters]==r.counters[ComputeClusters]+r.counters[HardwareClusters];
  if(p.queries) {
    std::array<uint64_t,queryCount*2> values{};
    const auto status=vkGetQueryPoolResults(p.device,p.queries,index*queryCount,queryCount,sizeof(values),values.data(),
        2*sizeof(uint64_t),VK_QUERY_RESULT_64_BIT|VK_QUERY_RESULT_WITH_AVAILABILITY_BIT);
    if(status!=VK_NOT_READY)check(status);
    r.timingValid=status==VK_SUCCESS;
    for(uint32_t q=0;q<queryCount;++q)r.timingValid&=values[q*2+1]!=0;
    if(r.timingValid) {
      const uint64_t mask=p.timestampBits==64?UINT64_MAX:((uint64_t(1)<<p.timestampBits)-1);
      auto ms=[&](uint32_t a,uint32_t b){return double((values[b*2]-values[a*2])&mask)*p.timestampPeriod/1e6;};
      r.milliseconds={ms(0,1),ms(2,6),ms(2,3),ms(3,4),ms(4,5),ms(5,6),ms(7,8)};
    }
  }
  return r;
}
VkImage RegionalTinyRaster::referenceDepth(unsigned index) const{return impl_->slots.at(index).reference.image;}
VkImage RegionalTinyRaster::hybridDepth(unsigned index) const{return impl_->slots.at(index).hybrid.image;}
} // namespace ovr::detail
