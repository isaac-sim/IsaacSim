// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "deferred_diffuse.h"
#include "compact_diffuse.h"
#include "core/wall_profile.h"
#include "core/extent_resource_cache.h"
#include "deferred_diffuse_frag.h"
#include "material_resolve_vert.h"
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult value) {
  if(value!=VK_SUCCESS)
    throw std::runtime_error("Deferred diffuse Vulkan error "+std::to_string(value));
}
void imageBarrier(VkCommandBuffer command,VkImage image,VkImageLayout oldLayout,
                  VkImageLayout newLayout,VkPipelineStageFlags2 src,VkAccessFlags2 srcAccess,
                  VkPipelineStageFlags2 dst,VkAccessFlags2 dstAccess) {
  VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
  barrier.srcStageMask=src;barrier.srcAccessMask=srcAccess;
  barrier.dstStageMask=dst;barrier.dstAccessMask=dstAccess;
  barrier.oldLayout=oldLayout;barrier.newLayout=newLayout;
  barrier.srcQueueFamilyIndex=barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  barrier.image=image;barrier.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.imageMemoryBarrierCount=1;dependency.pImageMemoryBarriers=&barrier;
  vkCmdPipelineBarrier2(command,&dependency);
}
}
struct DeferredDiffuse::Impl {
  struct Image {
    VkImage image{};
    VkImageView view{};
    VkDeviceMemory memory{};
    VkDeviceSize allocationBytes{};
  };
  struct Targets {
    VkDevice device;
    std::array<Image,2> images{};
    bool readable{};
    explicit Targets(VkDevice device) : device(device) {}
    ~Targets() {
      for(auto& image:images) {
        if(image.view)vkDestroyImageView(device,image.view,nullptr);
        if(image.image)vkDestroyImage(device,image.image,nullptr);
        if(image.memory)vkFreeMemory(device,image.memory,nullptr);
      }
    }
    uint64_t bytes() const noexcept {
      return images[0].allocationBytes + images[1].allocationBytes;
    }
  };
  Impl(VkPhysicalDevice,VkDevice,VkDescriptorSetLayout,VkPipelineCache,bool,bool);
  ~Impl();
  void prepare(unsigned,uint32_t,uint32_t,VkImageView,uint32_t);
  void preparePipelines(uint32_t,uint32_t,uint32_t);
  void prepareFragmentPipeline();
  void beginMaterials(VkCommandBuffer,VkImageView);
  void endMaterials(VkCommandBuffer);
  void draw(VkCommandBuffer,unsigned,VkDescriptorSet);
  void destroy();
  VkPhysicalDevice physical_{};
  VkDevice device_{};
  VkDescriptorSetLayout setLayout_{};
  VkPipelineLayout layout_{};
  VkDescriptorPool pool_{};
  VkSampler sampler_{};
  VkPipeline pipeline_{};
  ExtentResourceCache<Targets> targets_{64ull << 20};
  std::array<VkDescriptorSet,3> sets_{};
  uint32_t width_{},height_{};
  std::unique_ptr<CompactDiffuse> compact_;
  VkDescriptorSetLayout lightingLayout_{};
  VkPipelineCache pipelineCache_{};
  bool useCompact_{};
  bool compactForced_{},compactAutomatic_{true},compactSupported_{};
  bool compactLightingSupported_{};
  bool history_{};
  float historyDistance_{1};
};
DeferredDiffuse::DeferredDiffuse(VkPhysicalDevice physical,VkDevice device,
    VkDescriptorSetLayout lighting,VkPipelineCache cache,bool compactLightingSupported,bool historyDefault)
    :impl_(std::make_unique<Impl>(physical,device,lighting,cache,compactLightingSupported,historyDefault)) {}
DeferredDiffuse::~DeferredDiffuse()=default;
void DeferredDiffuse::preparePipelines(uint32_t width,uint32_t height,uint32_t localLights) {
  impl_->preparePipelines(width,height,localLights);
}
void DeferredDiffuse::prepare(unsigned slot,uint32_t width,uint32_t height,VkImageView depth,uint32_t localLights) {
  impl_->prepare(slot,width,height,depth,localLights);
}
void DeferredDiffuse::beginMaterials(VkCommandBuffer command,VkImageView depth) {
  impl_->beginMaterials(command,depth);
}
void DeferredDiffuse::endMaterials(VkCommandBuffer command) {
  impl_->endMaterials(command);
}
void DeferredDiffuse::submitted() noexcept {
  impl_->targets_.current().readable=true;
  if(impl_->useCompact_ && impl_->compact_)impl_->compact_->submitted();
}
void DeferredDiffuse::evaluate(VkCommandBuffer command,unsigned slot,VkDescriptorSet lighting,const History& history) {
  if(!impl_->useCompact_)return;
  CompactDiffuse::History compact;
  compact.enabled=impl_->history_;
  compact.viewProjection=history.viewProjection;
  compact.eye=history.eye;
  compact.key=history.key;
  compact.distance=impl_->historyDistance_;
  impl_->compact_->evaluate(command,lighting,impl_->sets_.at(slot),compact);
}
void DeferredDiffuse::draw(VkCommandBuffer command,unsigned slot,VkDescriptorSet lighting) {
  impl_->draw(command,slot,lighting);
}
bool DeferredDiffuse::supported(VkPhysicalDevice physical) noexcept {
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical,&properties);
  if(properties.limits.maxColorAttachments<2)return false;
  for(auto format:formats) {
    VkImageFormatProperties image;
    if(vkGetPhysicalDeviceImageFormatProperties(physical,format,VK_IMAGE_TYPE_2D,
        VK_IMAGE_TILING_OPTIMAL,VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,
        0,&image)!=VK_SUCCESS || !(image.sampleCounts&VK_SAMPLE_COUNT_1_BIT))return false;
  }
  return true;
}
DeferredDiffuse::Impl::Impl(VkPhysicalDevice physical,VkDevice device,
    VkDescriptorSetLayout lighting,VkPipelineCache cache,bool compactLightingSupported,bool historyDefault):physical_(physical),device_(device),lightingLayout_(lighting),pipelineCache_(cache),compactLightingSupported_(compactLightingSupported),history_(historyDefault) {
  WallProfile profile("deferred-diffuse-init",0);
  try {
    // OVR_DIFFUSE_HISTORY=0/1 overrides the large-scene default;
    // OVR_DIFFUSE_HISTORY_DISTANCE sets the reuse distance in pixel footprints.
    if(const char* history=std::getenv("OVR_DIFFUSE_HISTORY"); history && *history)
      history_=std::string(history)!="0";
    if(const char* distance=std::getenv("OVR_DIFFUSE_HISTORY_DISTANCE"); distance && *distance) {
      const float value=std::strtof(distance,nullptr);
      if(value>0 && value<64)historyDistance_=value;
    }
    if(const char* compact=std::getenv("OVR_DIFFUSE_COMPACT")) {
      const std::string selected(compact);
      compactForced_=selected=="1" || selected=="fine" || selected=="mask";
      compactAutomatic_=selected=="auto";
    }
    for(auto format:formats) {
      VkImageFormatProperties properties;
      check(vkGetPhysicalDeviceImageFormatProperties(physical_,format,VK_IMAGE_TYPE_2D,
          VK_IMAGE_TILING_OPTIMAL,VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT,0,&properties));
    }
    VkDescriptorSetLayoutBinding bindings[3]{};
    for(unsigned i=0;i<3;++i)
      bindings[i]={i,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,
          VK_SHADER_STAGE_FRAGMENT_BIT|(compactLightingSupported?VkShaderStageFlags(VK_SHADER_STAGE_COMPUTE_BIT):0u),nullptr};
    VkDescriptorSetLayoutCreateInfo set{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    set.bindingCount=3;set.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&set,nullptr,&setLayout_));
    const VkDescriptorSetLayout sets[]{lighting,setLayout_};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount=2;layout.pSetLayouts=sets;
    check(vkCreatePipelineLayout(device_,&layout,nullptr,&layout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,9};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=3;pool.poolSizeCount=1;pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter=sampler.minFilter=VK_FILTER_NEAREST;
    sampler.mipmapMode=VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler.addressModeU=sampler.addressModeV=sampler.addressModeW=VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    check(vkCreateSampler(device_,&sampler,nullptr,&sampler_));
    for(auto &target:sets_) {
      VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      allocate.descriptorPool=pool_;allocate.descriptorSetCount=1;allocate.pSetLayouts=&setLayout_;
      check(vkAllocateDescriptorSets(device_,&allocate,&target));
    }
  } catch(...) {destroy();throw;}
}
void DeferredDiffuse::Impl::prepareFragmentPipeline() {
  if(pipeline_)return;
  WallProfile profile("deferred-diffuse-fragment-pipeline",0);
  VkShaderModule modules[2]{};
  try {
    VkShaderModuleCreateInfo module{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    module.codeSize=sizeof(material_resolve_vert_spv);module.pCode=material_resolve_vert_spv;
    check(vkCreateShaderModule(device_,&module,nullptr,&modules[0]));
    module.codeSize=sizeof(deferred_diffuse_frag_spv);module.pCode=deferred_diffuse_frag_spv;
    check(vkCreateShaderModule(device_,&module,nullptr,&modules[1]));
    VkPipelineShaderStageCreateInfo stages[2]{};
    for(unsigned i=0;i<2;++i) {
      stages[i]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module=modules[i];stages[i].pName="main";
    }
    VkPipelineVertexInputStateCreateInfo vertex{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount=viewport.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode=VK_POLYGON_MODE_FILL;raster.lineWidth=1;
    VkPipelineMultisampleStateCreateInfo samples{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    samples.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
    VkPipelineColorBlendAttachmentState attachment{};attachment.colorWriteMask=0xf;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount=1;blend.pAttachments=&attachment;
    const VkDynamicState states[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount=2;dynamic.pDynamicStates=states;
    const VkFormat output=VK_FORMAT_R8G8B8A8_UNORM;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount=1;rendering.pColorAttachmentFormats=&output;
    VkGraphicsPipelineCreateInfo pipeline{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    pipeline.pNext=&rendering;pipeline.stageCount=2;pipeline.pStages=stages;
    pipeline.pVertexInputState=&vertex;pipeline.pInputAssemblyState=&assembly;
    pipeline.pViewportState=&viewport;pipeline.pRasterizationState=&raster;
    pipeline.pMultisampleState=&samples;pipeline.pColorBlendState=&blend;
    pipeline.pDynamicState=&dynamic;pipeline.layout=layout_;
    check(vkCreateGraphicsPipelines(device_,pipelineCache_,1,&pipeline,nullptr,&pipeline_));
  } catch(...) {
    for(auto module:modules) if(module)vkDestroyShaderModule(device_,module,nullptr);
    if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
    pipeline_={};
    throw;
  }
  for(auto module:modules)vkDestroyShaderModule(device_,module,nullptr);
}
void DeferredDiffuse::Impl::destroy() {
  compact_.reset();
  targets_.clear();
  if(pipeline_)vkDestroyPipeline(device_,pipeline_,nullptr);
  if(layout_)vkDestroyPipelineLayout(device_,layout_,nullptr);
  if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(setLayout_)vkDestroyDescriptorSetLayout(device_,setLayout_,nullptr);
  if(sampler_)vkDestroySampler(device_,sampler_,nullptr);
}
DeferredDiffuse::Impl::~Impl() {destroy();}
void DeferredDiffuse::Impl::preparePipelines(uint32_t width,uint32_t height,uint32_t localLights) {
  if(width_!=width || height_!=height)compactSupported_=compactLightingSupported_ && CompactDiffuse::supported(physical_,width,height);
  const uint64_t pixels=uint64_t(width)*height;
  // The native density sweep crosses over between four and seven local lights
  // at 1080p. Keep the cheaper fragment pass below that estimated workload.
  const bool automatic=compactAutomatic_ && pixels>=262144 && pixels*localLights>=12'000'000;
  const bool wasCompact=useCompact_;
  useCompact_=(compactForced_ || automatic) && compactSupported_;
  if(std::getenv("OVR_PROFILE_LOAD") && (width_!=width || height_!=height || wasCompact!=useCompact_))
    std::fprintf(stderr,"OVR diffuse-selection width=%u height=%u local_lights=%u compact=%u supported=%u\n",
        width,height,localLights,unsigned(useCompact_),unsigned(compactSupported_));
  if(useCompact_) {
    if(!compact_)compact_=std::make_unique<CompactDiffuse>(physical_,device_,lightingLayout_,setLayout_,pipelineCache_);
  } else {
    // Do not compile the full-screen fragment estimator for a compute-lit
    // frame. A later light-count or extent change can need it for the first time.
    prepareFragmentPipeline();
  }
}
void DeferredDiffuse::Impl::prepare(unsigned index,uint32_t width,uint32_t height,VkImageView depth,uint32_t localLights) {
  preparePipelines(width,height,localLights);
  if(useCompact_)compact_->prepare(width,height);
  const auto set=sets_.at(index);
  auto& targets = targets_.acquire(width,height,[&] {
    auto next = std::make_unique<Targets>(device_);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_,&memory);
    for(unsigned i=0;i<2;++i) {
      auto &target=next->images[i];
      VkImageCreateInfo image{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
      image.imageType=VK_IMAGE_TYPE_2D;image.format=formats[i];image.extent={width,height,1};
      image.mipLevels=image.arrayLayers=1;image.samples=VK_SAMPLE_COUNT_1_BIT;
      image.tiling=VK_IMAGE_TILING_OPTIMAL;
      image.usage=VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT|VK_IMAGE_USAGE_SAMPLED_BIT;
      check(vkCreateImage(device_,&image,nullptr,&target.image));
      VkMemoryRequirements requirements;vkGetImageMemoryRequirements(device_,target.image,&requirements);
      unsigned type=0;
      for(;type<memory.memoryTypeCount;++type)
        if((requirements.memoryTypeBits&(1u<<type)) &&
           (memory.memoryTypes[type].propertyFlags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT))break;
      if(type==memory.memoryTypeCount)throw std::runtime_error("No deferred diffuse image memory");
      VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocate.allocationSize=requirements.size;allocate.memoryTypeIndex=type;
      target.allocationBytes=requirements.size;
      check(vkAllocateMemory(device_,&allocate,nullptr,&target.memory));
      check(vkBindImageMemory(device_,target.image,target.memory,0));
      VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
      view.image=target.image;view.viewType=VK_IMAGE_VIEW_TYPE_2D;view.format=formats[i];
      view.subresourceRange={VK_IMAGE_ASPECT_COLOR_BIT,0,1,0,1};
      check(vkCreateImageView(device_,&view,nullptr,&target.view));
    }
    if(std::getenv("OVR_PROFILE_LOAD"))
      std::fprintf(stderr,"OVR diffuse-targets width=%u height=%u images=2 bytes=%llu\n",
          width,height,static_cast<unsigned long long>(next->bytes()));
    return next;
  });
  width_=width;height_=height;
  const VkDescriptorImageInfo infos[]{
      {sampler_,targets.images[0].view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_,targets.images[1].view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL},
      {sampler_,depth,VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL}};
  VkWriteDescriptorSet writes[3]{};
  for(unsigned i=0;i<3;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=set;
    writes[i].dstBinding=i;writes[i].descriptorCount=1;
    writes[i].descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;writes[i].pImageInfo=&infos[i];
  }
  vkUpdateDescriptorSets(device_,3,writes,0,nullptr);
}
void DeferredDiffuse::Impl::beginMaterials(VkCommandBuffer command,VkImageView depth) {
  auto& targets = targets_.current();
  VkRenderingAttachmentInfo colors[2]{};
  for(unsigned i=0;i<2;++i) {
    // A previous submission can still be sampling these targets. Order its
    // reads before the next overwrite; CPU slot fences alone do not cover it.
    imageBarrier(command,targets.images[i].image,
        targets.readable?VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:VK_IMAGE_LAYOUT_UNDEFINED,
        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
        targets.readable?(VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT):VK_PIPELINE_STAGE_2_NONE,
        targets.readable?VK_ACCESS_2_SHADER_SAMPLED_READ_BIT:0,
        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    colors[i]={VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    colors[i].imageView=targets.images[i].view;colors[i].imageLayout=VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    colors[i].loadOp=VK_ATTACHMENT_LOAD_OP_DONT_CARE;colors[i].storeOp=VK_ATTACHMENT_STORE_OP_STORE;
  }
  VkRenderingAttachmentInfo z{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
  z.imageView=depth;z.imageLayout=VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
  z.loadOp=VK_ATTACHMENT_LOAD_OP_CLEAR;z.storeOp=VK_ATTACHMENT_STORE_OP_STORE;
  VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
  rendering.renderArea={{0,0},{width_,height_}};rendering.layerCount=1;
  rendering.colorAttachmentCount=2;rendering.pColorAttachments=colors;rendering.pDepthAttachment=&z;
  vkCmdBeginRendering(command,&rendering);
}
void DeferredDiffuse::Impl::endMaterials(VkCommandBuffer command) {
  vkCmdEndRendering(command);
  for(const auto &image:targets_.current().images)
    imageBarrier(command,image.image,VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
        VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
}
void DeferredDiffuse::Impl::draw(VkCommandBuffer command,unsigned index,VkDescriptorSet lighting) {
  if(useCompact_){compact_->draw(command,lighting,sets_.at(index));return;}
  const VkDescriptorSet sets[]{lighting,sets_.at(index)};
  vkCmdBindDescriptorSets(command,VK_PIPELINE_BIND_POINT_GRAPHICS,layout_,0,2,sets,0,nullptr);
  vkCmdBindPipeline(command,VK_PIPELINE_BIND_POINT_GRAPHICS,pipeline_);
  VkViewport viewport{0,float(height_),float(width_),-float(height_),0,1};
  VkRect2D scissor{{0,0},{width_,height_}};
  vkCmdSetViewport(command,0,1,&viewport);vkCmdSetScissor(command,0,1,&scissor);
  vkCmdDraw(command,3,1,0,0);
}
}
