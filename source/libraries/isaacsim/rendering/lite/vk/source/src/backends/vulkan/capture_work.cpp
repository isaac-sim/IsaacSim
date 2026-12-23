// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "capture_work.h"
#include "shader_material_variants.h"
#include "capture_cull_comp.h"
#include "capture_emit_comp.h"
#include "capture_vert.h"
#include "shadow_capture_vert.h"
#include "capture_snapshot_comp.h"
#include "capture_dependencies_comp.h"
#include "shadow_seed_vert.h"
#include "shadow_seed_frag.h"
#include "capture_frag.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result == VK_ERROR_OUT_OF_DEVICE_MEMORY || result == VK_ERROR_OUT_OF_HOST_MEMORY)
    throw std::bad_alloc();
  if (result != VK_SUCCESS)
    throw std::runtime_error("Capture work Vulkan error " + std::to_string(result));
}
bool sameDraw(const Draw &a,const Draw &b) {
  // Draw has tail padding and permits NaN bounds. Compare the actual fields,
  // preserving NaN bit patterns without interpreting padding as a scene edit.
  return a.firstIndex==b.firstIndex && a.indexCount==b.indexCount &&
    a.firstInstance==b.firstInstance && a.instanceCount==b.instanceCount &&
    a.cullBackFaces==b.cullBackFaces && a.frontFaceClockwise==b.frontFaceClockwise &&
    !std::memcmp(a.boundsMin.data(),b.boundsMin.data(),sizeof(a.boundsMin)) &&
    !std::memcmp(a.boundsMax.data(),b.boundsMax.data(),sizeof(a.boundsMax));
}
}
size_t CaptureWork::BatchRange::size() const {
  if(!views_) return 0;
  if(!records_) return 1;
  const uint64_t full=records_/recordLimit_, tail=records_%recordLimit_;
  const uint32_t fullViews=std::min(views_,commandLimit_/recordLimit_);
  uint64_t count=full*((uint64_t(views_)+fullViews-1)/fullViews);
  if(tail) {
    const uint32_t tailViews=std::min<uint64_t>(views_,commandLimit_/tail);
    count+=(uint64_t(views_)+tailViews-1)/tailViews;
  }
  if(count>SIZE_MAX) throw std::length_error("Capture batch count exceeds host range");
  return size_t(count);
}
CaptureWork::Batch CaptureWork::BatchRange::operator[](size_t index) const {
  if(index>=size()) throw std::out_of_range("Capture batch index");
  if(!records_) return {0,views_,0,0};
  const uint32_t full=records_/recordLimit_;
  const uint32_t fullViews=std::min(views_,commandLimit_/recordLimit_);
  const uint32_t perPage=uint32_t((uint64_t(views_)+fullViews-1)/fullViews);
  const uint64_t fullBatches=uint64_t(full)*perPage;
  uint32_t firstRecord,records,firstView,viewLimit;
  if(index<fullBatches) {
    firstRecord=uint32_t(index/perPage)*recordLimit_; records=recordLimit_;
    viewLimit=fullViews; firstView=uint32_t(index%perPage)*viewLimit;
  } else {
    firstRecord=full*recordLimit_; records=records_-firstRecord;
    viewLimit=std::min(views_,commandLimit_/records);
    firstView=uint32_t(index-fullBatches)*viewLimit;
  }
  return {firstView,std::min(viewLimit,views_-firstView),firstRecord,records};
}
CaptureWork::CaptureWork(VkPhysicalDevice physical, VkDevice device,
                         VkDescriptorSetLayout textures, bool split, Mode mode, bool dependencies,
                         VkPipelineCache cache, VkDeviceSize commandBudgetBytes)
    : physical_(physical), device_(device), cache_(cache), textures_(textures), split_(split), dependencies_(dependencies), mode_(mode) {
  if(commandBudgetBytes<sizeof(VkDrawIndexedIndirectCommand) ||
      commandBudgetBytes>32u*1024*1024)
    throw std::invalid_argument("Capture command budget must be between one draw and 32 MiB");
  commandBudget_=commandBudgetBytes;
  profileDependencies_=dependencies_ && std::getenv("OVR_PROFILE_SHADOW_DEPENDENCIES") &&
      std::strcmp(std::getenv("OVR_PROFILE_SHADOW_DEPENDENCIES"),"1")==0;
  profileEnvironment_=mode_==Mode::Environment &&
      std::getenv("OVR_PROFILE_ENVIRONMENT_CAPTURE_WORK") &&
      std::strcmp(std::getenv("OVR_PROFILE_ENVIRONMENT_CAPTURE_WORK"),"1")==0;
  std::array<VkShaderModule,3> modules{};
  try {
    VkPhysicalDeviceProperties properties;
    vkGetPhysicalDeviceProperties(physical_, &properties);
    maxRange_ = properties.limits.maxStorageBufferRange;
    maxGroups_ = properties.limits.maxComputeWorkGroupCount[0];
    maxDraws_ = properties.limits.maxDrawIndirectCount;
    // Compute sees set 0's five storage buffers plus the texture set's one.
    if (properties.limits.maxPerStageDescriptorStorageBuffers < 6 ||
        properties.limits.maxDescriptorSetStorageBuffers < 6 ||
        properties.limits.maxComputeWorkGroupCount[1] < maxViews)
      throw std::runtime_error("Capture work exceeds device compute capacity");
    // Bindings: input, instances, commands, state and compact record lists.
    // Vertex shaders read records through the lists.
    VkDescriptorSetLayoutBinding bindings[5]{};
    for (uint32_t i=0; i<5; ++i)
      bindings[i] = {i,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,
        VkShaderStageFlags(VK_SHADER_STAGE_COMPUTE_BIT | (i<2 || i==4 ? VK_SHADER_STAGE_VERTEX_BIT : 0)),nullptr};
    VkDescriptorSetLayoutCreateInfo layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layout.bindingCount=5; layout.pBindings=bindings;
    check(vkCreateDescriptorSetLayout(device_,&layout,nullptr,&layout_));
    VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,15};
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.maxSets=3; pool.poolSizeCount=1; pool.pPoolSizes=&size;
    check(vkCreateDescriptorPool(device_,&pool,nullptr,&pool_));
    VkDescriptorSetAllocateInfo sets{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    sets.descriptorPool=pool_; sets.descriptorSetCount=1; sets.pSetLayouts=&layout_;
    for (auto &slot:slots_) check(vkAllocateDescriptorSets(device_,&sets,&slot.set));
    const VkDescriptorSetLayout layouts[]{layout_,textures};
    // Compatible with the renderer's push ranges when returning to its passes.
    const VkPushConstantRange pushes[]{
      {VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,80},
      {VK_SHADER_STAGE_COMPUTE_BIT,80,32}};
    VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pl.setLayoutCount=2; pl.pSetLayouts=layouts;
    pl.pushConstantRangeCount=2; pl.pPushConstantRanges=pushes;
    check(vkCreatePipelineLayout(device_,&pl,nullptr,&pipelineLayout_));
    const uint32_t *code[]{capture_cull_comp_spv,mode_==Mode::ShadowAtlas?shadow_capture_vert_spv:capture_vert_spv,capture_frag_spv};
    const size_t bytes[]{sizeof(capture_cull_comp_spv),mode_==Mode::ShadowAtlas?sizeof(shadow_capture_vert_spv):sizeof(capture_vert_spv),sizeof(capture_frag_spv)};
    for (unsigned i=0;i<3;++i) {
      VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      sm.codeSize=bytes[i]; sm.pCode=code[i];
      check(vkCreateShaderModule(device_,&sm,nullptr,&modules[i]));
    }
    VkComputePipelineCreateInfo compute{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    compute.layout=pipelineLayout_;
    compute.stage={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    compute.stage.stage=VK_SHADER_STAGE_COMPUTE_BIT; compute.stage.module=modules[0]; compute.stage.pName="main";
    const uint32_t profileVariants[]{uint32_t(profileEnvironment_),
        uint32_t(profileEnvironment_ || profileDependencies_)};
    const VkSpecializationMapEntry profileEntries[]{{0,0,sizeof(uint32_t)},
        {1,sizeof(uint32_t),sizeof(uint32_t)}};
    const VkSpecializationInfo profileInfo{2,profileEntries,sizeof(profileVariants),profileVariants};
    compute.stage.pSpecializationInfo=&profileInfo;
    check(vkCreateComputePipelines(device_,cache_,1,&compute,nullptr,&compute_));
    {
      VkShaderModule module{};
      VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      sm.codeSize=sizeof(capture_emit_comp_spv); sm.pCode=capture_emit_comp_spv;
      check(vkCreateShaderModule(device_,&sm,nullptr,&module));
      compute.stage.module=module;
      const auto result=vkCreateComputePipelines(device_,cache_,1,&compute,nullptr,&emit_);
      vkDestroyShaderModule(device_,module,nullptr); check(result);
    }
    compute.stage.pSpecializationInfo=nullptr;
    VkPipelineShaderStageCreateInfo stages[2]{};
    for(unsigned i=0;i<2;++i) {
      stages[i]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module=modules[i+1]; stages[i].pName="main";
    }
    const VkVertexInputBindingDescription vertexBindings[]{
      {0,split_?12u:uint32_t(sizeof(Vertex)),VK_VERTEX_INPUT_RATE_VERTEX},
      {1,split_?20u:uint32_t(sizeof(Vertex)),VK_VERTEX_INPUT_RATE_VERTEX}};
    const VkVertexInputAttributeDescription attributes[]{
      {0,0,VK_FORMAT_R32G32B32_SFLOAT,0},
      {10,split_?1u:0u,VK_FORMAT_R32G32_SFLOAT,split_?12u:uint32_t(offsetof(Vertex,uv))}};
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount=split_?2:1; vi.pVertexBindingDescriptions=vertexBindings;
    vi.vertexAttributeDescriptionCount=2; vi.pVertexAttributeDescriptions=attributes;
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vp.viewportCount=vp.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs.polygonMode=VK_POLYGON_MODE_FILL; rs.cullMode=VK_CULL_MODE_NONE;
    rs.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE; rs.lineWidth=1;
    rs.depthBiasEnable=mode_==Mode::ShadowAtlas;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable=ds.depthWriteEnable=VK_TRUE; ds.depthCompareOp=VK_COMPARE_OP_LESS;
    if(mode_==Mode::ShadowAtlas)ds.depthCompareOp=VK_COMPARE_OP_LESS_OR_EQUAL;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    const VkDynamicState dynamic[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR,VK_DYNAMIC_STATE_DEPTH_BIAS};
    VkPipelineDynamicStateCreateInfo dyn{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dyn.dynamicStateCount=3; dyn.pDynamicStates=dynamic;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo graphics{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    graphics.pNext=&rendering; graphics.stageCount=2; graphics.pStages=stages;
    graphics.pVertexInputState=&vi; graphics.pInputAssemblyState=&ia; graphics.pViewportState=&vp;
    graphics.pRasterizationState=&rs; graphics.pMultisampleState=&ms;
    graphics.pDepthStencilState=&ds; graphics.pColorBlendState=&blend;
    graphics.pDynamicState=&dyn; graphics.layout=pipelineLayout_;
    check(vkCreateGraphicsPipelines(device_,cache_,1,&graphics,nullptr,&graphics_));
    if(mode_==Mode::ShadowAtlas) {
      ds.depthCompareOp=VK_COMPARE_OP_GREATER_OR_EQUAL;
      check(vkCreateGraphicsPipelines(device_,cache_,1,&graphics,nullptr,&reverseGraphics_));
    }
    if(dependencies_) {
      if(mode_!=Mode::ShadowAtlas)throw std::logic_error("Shadow dependencies require atlas mode");
      auto makeCompute=[&](const uint32_t *code,size_t bytes,VkPipeline &target) {
        VkShaderModule module{};
        VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        sm.codeSize=bytes;sm.pCode=code;check(vkCreateShaderModule(device_,&sm,nullptr,&module));
        compute.stage.module=module;
        const auto result=vkCreateComputePipelines(device_,cache_,1,&compute,nullptr,&target);
        vkDestroyShaderModule(device_,module,nullptr);check(result);
      };
      makeCompute(capture_snapshot_comp_spv,sizeof(capture_snapshot_comp_spv),snapshot_);
      makeCompute(capture_dependencies_comp_spv,sizeof(capture_dependencies_comp_spv),dependenciesPipeline_);
      VkDescriptorSetLayoutBinding sampler{0,VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,1,
                                           VK_SHADER_STAGE_FRAGMENT_BIT,nullptr};
      layout.bindingCount=1;layout.pBindings=&sampler;
      check(vkCreateDescriptorSetLayout(device_,&layout,nullptr,&seedLayout_));
      VkDescriptorPoolSize seedSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,3};
      VkDescriptorPoolCreateInfo seedPool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
      seedPool.maxSets=3;seedPool.poolSizeCount=1;seedPool.pPoolSizes=&seedSize;
      check(vkCreateDescriptorPool(device_,&seedPool,nullptr,&seedPool_));
      sets.descriptorPool=seedPool_;sets.pSetLayouts=&seedLayout_;
      for(auto &slot:slots_)check(vkAllocateDescriptorSets(device_,&sets,&slot.seedSet));
      const VkDescriptorSetLayout seedLayouts[]{layout_,seedLayout_};
      pl.pSetLayouts=seedLayouts;
      check(vkCreatePipelineLayout(device_,&pl,nullptr,&seedPipelineLayout_));
      vkDestroyShaderModule(device_,modules[1],nullptr);modules[1]={};
      vkDestroyShaderModule(device_,modules[2],nullptr);modules[2]={};
      const uint32_t *seedCode[]{shadow_seed_vert_spv,shadow_seed_frag_spv};
      const size_t seedBytes[]{sizeof(shadow_seed_vert_spv),sizeof(shadow_seed_frag_spv)};
      for(unsigned i=0;i<2;++i) {
        VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
        sm.pCode=seedCode[i];sm.codeSize=seedBytes[i];
        check(vkCreateShaderModule(device_,&sm,nullptr,&modules[i+1]));
        stages[i].module=modules[i+1];
      }
      vi.vertexBindingDescriptionCount=vi.vertexAttributeDescriptionCount=0;
      ds.depthCompareOp=VK_COMPARE_OP_ALWAYS;rs.depthBiasEnable=VK_FALSE;
      graphics.layout=seedPipelineLayout_;
      check(vkCreateGraphicsPipelines(device_,cache_,1,&graphics,nullptr,&seedPipeline_));
    }
    for(auto module:modules)vkDestroyShaderModule(device_,module,nullptr);
  } catch (...) {
    for(auto module:modules)if(module)vkDestroyShaderModule(device_,module,nullptr);
    destroy(); throw;
  }
}
CaptureWork::Buffer CaptureWork::allocate(VkDeviceSize bytes,VkBufferUsageFlags usage,bool mapped) {
  Buffer result;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size=bytes; create.usage=usage;
    check(vkCreateBuffer(device_,&create,nullptr,&result.handle));
    VkMemoryRequirements requirements;
    vkGetBufferMemoryRequirements(device_,result.handle,&requirements);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical_,&memory);
    const VkMemoryPropertyFlags flags=mapped?
      VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT:VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    // Prefer device-local memory, then any compatible type. A mapped buffer
    // first tries the device-local host-visible heap (often a 256 MiB BAR
    // window). DSX's per-slot capture input (~110 MB) fits that heap for one
    // frame slot only: the other slots failed allocation every frame, after
    // rebuilding their whole capture topology (~40 ms of CPU per frame).
    // Exhausting one heap therefore falls back to the next compatible type.
    std::vector<uint32_t> candidates,others;
    for(uint32_t i=0;i<memory.memoryTypeCount;++i) {
      const auto available=memory.memoryTypes[i].propertyFlags;
      if(!(requirements.memoryTypeBits&(1u<<i)) || (available&flags)!=flags)continue;
      (available&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT?candidates:others).push_back(i);
    }
    candidates.insert(candidates.end(),others.begin(),others.end());
    if(candidates.empty())throw std::runtime_error("No capture work buffer memory");
    VkResult allocated=VK_ERROR_OUT_OF_DEVICE_MEMORY;
    for(const uint32_t type:candidates) {
      VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
      allocation.allocationSize=requirements.size; allocation.memoryTypeIndex=type;
      allocated=vkAllocateMemory(device_,&allocation,nullptr,&result.memory);
      if(allocated==VK_SUCCESS) break;
      result.memory=VK_NULL_HANDLE;
      if(allocated!=VK_ERROR_OUT_OF_DEVICE_MEMORY && allocated!=VK_ERROR_OUT_OF_HOST_MEMORY) break;
    }
    check(allocated);
    check(vkBindBufferMemory(device_,result.handle,result.memory,0));
    if(mapped)check(vkMapMemory(device_,result.memory,0,bytes,0,&result.mapped));
  } catch (...) {release(result);throw;}
  return result;
}
void CaptureWork::release(Buffer &buffer) {
  if(buffer.mapped)vkUnmapMemory(device_,buffer.memory);
  if(buffer.handle)vkDestroyBuffer(device_,buffer.handle,nullptr);
  if(buffer.memory)vkFreeMemory(device_,buffer.memory,nullptr);
  buffer={};
}
void CaptureWork::destroy() {
  commonGraphics_.reset();
  for(auto &slot:slots_) {
    release(slot.input);release(slot.commands);release(slot.counts);release(slot.lists);release(slot.readback);
  }
  if(graphics_)vkDestroyPipeline(device_,graphics_,nullptr);
  if(reverseGraphics_)vkDestroyPipeline(device_,reverseGraphics_,nullptr);
  if(compute_)vkDestroyPipeline(device_,compute_,nullptr);
  if(emit_)vkDestroyPipeline(device_,emit_,nullptr);
  if(snapshot_)vkDestroyPipeline(device_,snapshot_,nullptr);
  if(dependenciesPipeline_)vkDestroyPipeline(device_,dependenciesPipeline_,nullptr);
  if(seedPipeline_)vkDestroyPipeline(device_,seedPipeline_,nullptr);
  if(seedPipelineLayout_)vkDestroyPipelineLayout(device_,seedPipelineLayout_,nullptr);
  if(seedPool_)vkDestroyDescriptorPool(device_,seedPool_,nullptr);
  if(seedLayout_)vkDestroyDescriptorSetLayout(device_,seedLayout_,nullptr);
  if(pipelineLayout_)vkDestroyPipelineLayout(device_,pipelineLayout_,nullptr);
  if(pool_)vkDestroyDescriptorPool(device_,pool_,nullptr);
  if(layout_)vkDestroyDescriptorSetLayout(device_,layout_,nullptr);
}
CaptureWork::~CaptureWork() {destroy();}
CaptureWork::MaterialGraphics::~MaterialGraphics() {
  if(normal) vkDestroyPipeline(device,normal,nullptr);
  if(reversed) vkDestroyPipeline(device,reversed,nullptr);
  if(layout) vkDestroyPipelineLayout(device,layout,nullptr);
}
bool CaptureWork::prepare(unsigned index,std::span<const Draw> draws,InstanceView instances,
    std::span<const RecordUpdates<Instance>::Range> changed,const std::vector<bool> &dynamic,
    VkBuffer instanceBuffer,std::span<const std::array<float,16>> matrices,
    const std::array<float,4> &origin,std::span<const VkRect2D> regions,
    uint32_t environmentExtent, std::span<const uint8_t> materialBlending,
    bool commonMaterials) {
  auto &slot=slots_.at(index);
  const auto drawsIdentity=std::move(hintDraws_);
  const uint64_t dynamicRevision=hintDynamic_;
  hintDraws_.reset(); hintDynamic_=0;
  // A failed allocation would fail again after another full topology rebuild
  // (~40 ms of CPU on DSX). Retry only after a backoff or a shape change.
  if(slot.allocationBackoff && slot.failedDraws==draws.size() && slot.failedInstances==instances.size()) {
    --slot.allocationBackoff;slot.valid=false;slot.batchRecorded=false;return false;
  }
  slot.allocationBackoff=0;
  const bool previouslyValid=slot.valid;
  slot.valid=false; slot.batchRecorded=false;
  if(!materialBlending.empty() && materialBlending.size()!=instances.size())
    throw std::invalid_argument("Capture material mapping differs from instances");
  const bool materialsChanged=slot.materialBlending.size()!=materialBlending.size() ||
      !std::equal(slot.materialBlending.begin(),slot.materialBlending.end(),materialBlending.begin());
  if(profileEnvironment_) {
    // The caller owns a retired frame slot. Read only its previous capture;
    // the current frame never waits for these diagnostic counters.
    if(slot.statisticsPending) {
      // Per view: drawn records, a 64-bit index sum and instanced commands.
      const auto *words=static_cast<const uint32_t *>(slot.readback.mapped);
      const uint32_t views=slot.statisticsViews;
      uint64_t commands=0,drawn=0,indices=0;
      uint32_t activeViews=0;
      for(uint32_t view=0;view<views;++view) {
        const uint32_t count=words[view];
        drawn+=count;activeViews+=count!=0;
        indices+=(uint64_t(words[views+2*view+1])<<32)|words[views+2*view];
        commands+=words[3*views+view];
      }
      std::fprintf(stderr,
          "OVRENVWORK serial=%llu slot=%u views=%u active=%u commands=%llu "
          "instances=%llu indices=%llu\n",
          static_cast<unsigned long long>(slot.statisticsSerial),index,
          views,activeViews,
          static_cast<unsigned long long>(commands),
          static_cast<unsigned long long>(drawn),
          static_cast<unsigned long long>(indices));
      slot.statisticsPending=false;
    }
    if(!slot.readback.handle)
      slot.readback=allocate(4*maxViews*sizeof(uint32_t),VK_BUFFER_USAGE_TRANSFER_DST_BIT,true);
  }
  if(!regions.empty() && regions.size()!=matrices.size())
    throw std::logic_error("Capture work requires one dirty region per view");
  if(environmentExtent && (mode_!=Mode::Environment || environmentExtent>65535))
    throw std::logic_error("Invalid environment capture extent");
  for(const auto &matrix:matrices)
    for(float value:matrix)if(!std::isfinite(value))throw std::invalid_argument("Non-finite depth capture matrix");
  size_t recordCount=0,groupBound=0;
  // slot.draws holds exactly the contents owned by slot.drawsIdentity.
  const bool knownDraws=drawsIdentity && slot.drawsIdentity==drawsIdentity &&
      slot.draws.size()==draws.size();
  if(knownDraws) {recordCount=slot.identityRecords;groupBound=slot.identityGroups;}
  else for(const auto &draw:draws)if(draw.indexCount) {
    if(draw.instanceCount>UINT32_MAX-recordCount) return false;
    recordCount+=draw.instanceCount;groupBound+=draw.instanceCount!=0;
  }
  // Input: header, records, their index-range groups, then instance metadata.
  // Groups never outnumber the draws that contribute records; the exact count
  // is known after a topology rebuild.
  const size_t metadataBytes=((instances.size()+3)/4)*16;
  const size_t inputBound=sizeof(Header)+recordCount*sizeof(Record)+
      groupBound*sizeof(Group)+metadataBytes;

  // Environment profiling borrows otherwise-unused dependency words for a
  // per-view 64-bit submitted-index counter; it is absent in normal frames.
  const size_t stateWords=dependencies_?((1537+recordCount+3)&~size_t(3))+recordCount*40:
                          profileEnvironment_?1280+2*maxViews:maxViews;
  const bool statistics=profileDependencies_ || profileEnvironment_;
  const size_t stateBytes=(stateWords+(statistics?maxViews:0))*sizeof(uint32_t);
  if(instances.empty() || matrices.empty() || matrices.size()>maxViews ||
      (dependencies_ && (recordCount+63)/64>maxGroups_) || inputBound>maxRange_ ||
      stateBytes>maxRange_ || (instances.size() * sizeof(Instance))>maxRange_) {
    slot.valid=false;return false;
  }
  const uint64_t commandLimit=std::min<uint64_t>(commandBudget_,maxRange_) /
      sizeof(VkDrawIndexedIndirectCommand);
  const uint32_t recordLimit=uint32_t(std::min({commandLimit,uint64_t(maxDraws_),
      uint64_t(maxGroups_)*64, uint64_t(UINT32_MAX)}));
  if(!recordLimit) return false;
  const uint32_t pageRecords=uint32_t(std::min<uint64_t>(recordLimit,std::max<size_t>(1,recordCount)));
  const BatchRange batches(uint32_t(recordCount),uint32_t(matrices.size()),
                          pageRecords,uint32_t(commandLimit));
  // Every full source page has the same arena extent. A shorter final page
  // may pack more views; checking these two shapes avoids enumerating batches.
  const size_t fullCommands=size_t(pageRecords)*
      std::min<uint64_t>(matrices.size(),commandLimit/pageRecords);
  const size_t tailRecords=recordCount%pageRecords;
  const size_t tailCommands=tailRecords?tailRecords*
      std::min<uint64_t>(matrices.size(),commandLimit/tailRecords):0;
  const size_t commandBytes=recordCount?std::max(fullCommands,tailCommands)*
      sizeof(VkDrawIndexedIndirectCommand):sizeof(VkDrawIndexedIndirectCommand);
  const bool topology=!previouslyValid || slot.draws.size()!=draws.size() ||
      slot.flags.size()!=instances.size() ||
      !(knownDraws || std::equal(slot.draws.begin(),slot.draws.end(),draws.begin(),sameDraw));
  // A slot that was valid had every transform verified; since then only the
  // changed ranges can differ (the metadata update below relies on the same).
  // Checking all instances cost 4 ms a frame on Moore Lane (298k instances).
  const auto affine=[&](size_t i) {
    const auto &m=instances.transform(i);
    return m[3]==0 && m[7]==0 && m[11]==0 && m[15]==1;
  };
  if(topology) {
    for(size_t i=0;i<instances.size();++i)
      if(!affine(i)) {slot.valid=false;return false;}
  } else
    for(const auto &range:changed)
      for(size_t i=range.first;i<range.first+range.count;++i)
        if(!affine(i)) {slot.valid=false;return false;}
  slot.valid=false; // Allocation failure or a skipped capture requires a full refresh next time.
  if(topology) {
    slot.drawsIdentity.reset();
    slot.draws.assign(draws.begin(),draws.end());
    // Group records sharing an index range, in first-appearance order, keeping
    // draw order within each group. A group's records are contiguous, so each
    // view's visible subset compacts into one instanced indirect command.
    std::unordered_map<uint64_t,uint32_t> groupIndex;
    groupIndex.reserve(draws.size());
    std::vector<uint32_t> drawGroups(draws.size(),UINT32_MAX);
    slot.groups.clear();
    for(size_t d=0;d<draws.size();++d) {
      const auto &draw=draws[d];
      if(!draw.indexCount || !draw.instanceCount) continue;
      const auto [found,inserted]=groupIndex.try_emplace(
          (uint64_t(draw.firstIndex)<<32)|draw.indexCount,uint32_t(slot.groups.size()));
      if(inserted) slot.groups.push_back({0,0,draw.firstIndex,draw.indexCount});
      slot.groups[found->second].recordCount+=draw.instanceCount;
      drawGroups[d]=found->second;
    }
    if(slot.groups.size()>=maxGroups) return false; // Group ids share the flag word.
    std::vector<uint32_t> cursor(slot.groups.size());
    for(uint32_t g=0,first=0;g<slot.groups.size();first+=slot.groups[g++].recordCount)
      slot.groups[g].firstRecord=cursor[g]=first;
    slot.records.assign(recordCount,Record{});
    slot.flags.assign(instances.size(),0);slot.multiplicity.assign(instances.size(),0);
    for(size_t d=0;d<draws.size();++d)if(drawGroups[d]!=UINT32_MAX) {
      const auto &draw=draws[d];
      for(uint32_t j=0;j<draw.instanceCount;++j) {
        auto &record=slot.records[cursor[drawGroups[d]]++];
        std::copy(draw.boundsMin.begin(),draw.boundsMin.end(),record.lower.begin());
        std::copy(draw.boundsMax.begin(),draw.boundsMax.end(),record.upper.begin());
        record.draw={draw.firstIndex,draw.indexCount,draw.firstInstance+j,
          uint32_t(draw.cullBackFaces)|(uint32_t(draw.frontFaceClockwise)<<1)|(drawGroups[d]<<2)};
        ++slot.multiplicity[draw.firstInstance+j];
      }
    }
  }
  const size_t groupCount=slot.groups.size();
  const size_t inputBytes=sizeof(Header)+recordCount*sizeof(Record)+groupCount*sizeof(Group)+metadataBytes;
  // Each batch view owns a recordCount-entry compact row; one counter per
  // (view, overlapping group) follows the rows. A page of n records overlaps
  // at most min(groups, n) groups.
  const size_t fullViews=std::min<uint64_t>(matrices.size(),commandLimit/pageRecords);
  const size_t tailViews=tailRecords?std::min<uint64_t>(matrices.size(),commandLimit/tailRecords):0;
  const size_t listBytes=(recordCount?std::max(fullCommands,tailCommands)+
      std::max(std::min<size_t>(groupCount,pageRecords)*fullViews,
               std::min(groupCount,tailRecords)*tailViews):1)*sizeof(uint32_t);
  if(inputBytes>maxRange_ || listBytes>maxRange_) return false;
  bool grown=false;
  if(inputBytes>slot.inputCapacity || commandBytes>slot.commandCapacity ||
      stateBytes>slot.countCapacity || listBytes>slot.listCapacity) {
    Buffer input,commands,counts,lists;
    try {
      input=allocate(inputBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,true);
      commands=allocate(commandBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|
          VK_BUFFER_USAGE_TRANSFER_SRC_BIT,false);
      counts=allocate(stateBytes,VK_BUFFER_USAGE_TRANSFER_SRC_BIT|VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|
          VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT,false);
      lists=allocate(listBytes,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT|
          VK_BUFFER_USAGE_TRANSFER_DST_BIT,false);
    } catch (...) {
      release(input);release(commands);release(counts);release(lists);
      slot.allocationBackoff=64;slot.failedDraws=draws.size();slot.failedInstances=instances.size();
      throw;}
    release(slot.input);release(slot.commands);release(slot.counts);release(slot.lists);
    slot.input=input;slot.commands=commands;slot.counts=counts;slot.lists=lists;
    slot.inputCapacity=inputBytes;slot.commandCapacity=commandBytes;slot.countCapacity=stateBytes;
    slot.listCapacity=listBytes;grown=true;
  }
  Header header;
  header.origin=origin;
  // Environment capture uses origin.xyz for relative transforms. Its unused
  // fourth component carries the depth image extent for conservative per-draw
  // rejection against a partial capture region. Shadow atlases keep the
  // caller's value there: the smallest caster half-extent, in NDC units, that
  // an orthographic view still draws (capture_cull.comp).
  if(mode_!=Mode::ShadowAtlas)header.origin[3]=float(environmentExtent);
  header.info={uint32_t(recordCount),uint32_t(recordCount*3+groupCount),uint32_t(matrices.size()),
                                  1u|(mode_==Mode::ShadowAtlas?2u:0u)|(dependencies_?8u:0u)|
                                  (dependencies_ && (topology || grown)?4u:0u)};
  std::copy(matrices.begin(),matrices.end(),header.matrices.begin());
  for(size_t i=0;i<matrices.size();++i)
    header.regions[i]=regions.empty()?std::array<uint32_t,4>{0,0,UINT32_MAX,UINT32_MAX}:
      std::array<uint32_t,4>{uint32_t(regions[i].offset.x),uint32_t(regions[i].offset.y),
        uint32_t(regions[i].offset.x)+regions[i].extent.width,uint32_t(regions[i].offset.y)+regions[i].extent.height};
  auto *bytes=static_cast<char *>(slot.input.mapped);
  std::memcpy(bytes,&header,sizeof(header));
  if(topology || grown) {
    std::memcpy(bytes+sizeof(Header),slot.records.data(),slot.records.size()*sizeof(Record));
    std::memcpy(bytes+sizeof(Header)+recordCount*sizeof(Record),slot.groups.data(),groupCount*sizeof(Group));
  }
  auto *metadata=reinterpret_cast<uint32_t *>(bytes+sizeof(Header)+recordCount*sizeof(Record)+
                                              groupCount*sizeof(Group));
  const auto update=[&](size_t i) {
    const auto &instance=instances.material(i);const auto &m=instances.transform(i);
    for(float value:m)if(!std::isfinite(value))throw std::invalid_argument("Non-finite depth capture transform");
    const double determinant=double(m[0])*(double(m[5])*m[10]-double(m[6])*m[9])-
      double(m[1])*(double(m[4])*m[10]-double(m[6])*m[8])+
      double(m[2])*(double(m[4])*m[9]-double(m[5])*m[8]);
    const bool depth=instance.opacity>0 && instance.tint[3]>0 &&
      !(instance.opacityThreshold<=0 && (instance.opacity<.999f || instance.tint[3]<.999f || instance.opacityTexture>=0 ||
        (!materialBlending.empty() && materialBlending[i])));
    const uint32_t flags=uint32_t(determinant<0)|(slot.flags[i]&2u)|(depth?4u:0u);
    if(flags!=slot.flags[i] || topology || grown)metadata[i]=flags;
    slot.flags[i]=flags;
  };
  if(topology || grown || materialsChanged)for(size_t i=0;i<instances.size();++i)update(i);
  else for(const auto &range:changed)
    for(size_t i=range.first;i<range.first+range.count;++i)update(i);
  slot.materialBlending.assign(materialBlending.begin(),materialBlending.end());
  // Flags and counts change only with updated instances or motion classes.
  const bool sameDynamic=(dynamicRevision && slot.dynamicRevision==dynamicRevision &&
      slot.dynamic.size()==dynamic.size()) || slot.dynamic==dynamic;
  const bool flagsKept=!topology && !grown && !materialsChanged && changed.empty() && sameDynamic;
  if(!sameDynamic) slot.dynamic=dynamic;
  slot.dynamicRevision=dynamicRevision;
  if(!flagsKept) {
  slot.renderable=slot.moving=0;
  for(size_t i=0;i<instances.size();++i) {
    const uint32_t flags=(slot.flags[i]&~2u)|((i>=dynamic.size() || dynamic[i])?2u:0u);
    if(flags!=slot.flags[i])metadata[i]=flags;
    slot.flags[i]=flags;
    if(flags&4u) {
      slot.renderable+=slot.multiplicity[i];
      if(flags&2u)slot.moving+=slot.multiplicity[i];
    }
  }
  }
  const VkDescriptorBufferInfo buffers[]{
    {slot.input.handle,0,inputBytes},{instanceBuffer,0,(instances.size() * sizeof(Instance))},
    {slot.commands.handle,0,commandBytes},{slot.counts.handle,0,stateBytes},
    {slot.lists.handle,0,listBytes}};
  VkWriteDescriptorSet writes[5]{};
  for(uint32_t i=0;i<5;++i) {
    writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet=slot.set;writes[i].dstBinding=i;writes[i].descriptorCount=1;
    writes[i].descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;writes[i].pBufferInfo=&buffers[i];
  }
  vkUpdateDescriptorSets(device_,5,writes,0,nullptr);
  if(commonMaterials && !commonGraphics_) {
    const auto vertex=mode_==Mode::ShadowAtlas
        ? std::span<const uint32_t>(shadow_capture_vert_spv)
        : std::span<const uint32_t>(capture_vert_spv);
    commonGraphics_=createMaterialGraphics(textures_,commonMaterialShader(vertex),
        commonMaterialShader(capture_frag_spv));
  }
  slot.commonMaterials=commonMaterials;
  slot.views=uint32_t(matrices.size());
  slot.statisticsBase=statistics?uint32_t(stateWords):UINT32_MAX;
  slot.batches=batches;
  slot.drawsIdentity=drawsIdentity;slot.identityRecords=recordCount;slot.identityGroups=groupBound;
  slot.nextBatch=0;slot.valid=true;slot.allocationBackoff=0;return true;
}
std::array<uint32_t,2> CaptureWork::batchGroups(const Slot &slot,const Batch &batch) const {
  if(!batch.recordCount) return {0,0};
  // Non-empty groups partition the records in order.
  const auto group=[&](uint32_t record) {
    return uint32_t(std::upper_bound(slot.groups.begin(),slot.groups.end(),record,
        [](uint32_t value,const Group &g){return value<g.firstRecord;})-slot.groups.begin())-1;
  };
  const uint32_t first=group(batch.firstRecord);
  return {first,group(batch.firstRecord+batch.recordCount-1)-first+1};
}
CaptureWork::CommandBuffers CaptureWork::commandBuffers(unsigned index) const {
  const auto& slot=slots_.at(index);
  if(!slot.valid || !slot.batchRecorded)
    throw std::logic_error("Capture commands are not recorded");
  const auto batch=slot.currentBatch;
  return {{slot.commands.handle,0,std::max<VkDeviceSize>(sizeof(VkDrawIndexedIndirectCommand),
      VkDeviceSize(batch.recordCount)*batch.viewCount*sizeof(VkDrawIndexedIndirectCommand))},
      {slot.counts.handle,0,VkDeviceSize(slot.views)*sizeof(uint32_t)},
      {slot.lists.handle,0,std::max<VkDeviceSize>(sizeof(uint32_t),
          VkDeviceSize(batch.recordCount)*batch.viewCount*sizeof(uint32_t))},
      batch,slot.currentFirstGroup,slot.currentGroupCount};
}
void CaptureWork::record(VkCommandBuffer cmd,unsigned index,Partition partition) {
  if(slots_.at(index).batches.size()!=1)
    throw std::logic_error("Capture requires explicit bounded batch recording");
  recordBatch(cmd,index,partition,0);
}
void CaptureWork::recordBatch(VkCommandBuffer cmd,unsigned index,Partition partition,
                             size_t batchIndex) {
  auto &slot=slots_.at(index);
  if(!slot.valid || batchIndex>=slot.batches.size() ||
      (batchIndex && (!slot.batchRecorded || slot.nextBatch!=batchIndex ||
                      slot.recordedPartition!=partition)))
    throw std::logic_error("Invalid capture batch recording order");
  const auto batch=slot.batches[batchIndex];
  const auto [firstGroup,groupCount]=batchGroups(slot,batch);
  // A page reuses the command and list arenas after every previous indirect
  // and vertex consumer. Counts live at global-view offsets; persistent
  // dependencies are untouched.
  VkBufferMemoryBarrier2 before[3]{};
  for(unsigned i=0;i<3;++i) {
    auto &b=before[i];b={VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    b.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    b.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
    b.dstStageMask=i?VK_PIPELINE_STAGE_2_CLEAR_BIT:VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=i?VK_ACCESS_2_TRANSFER_WRITE_BIT:VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    if(i) {
      b.dstStageMask|=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
      b.dstAccessMask|=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    }
    b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
    b.buffer=i==0?slot.commands.handle:i==1?slot.counts.handle:slot.lists.handle;b.size=VK_WHOLE_SIZE;
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount=3;dependency.pBufferMemoryBarriers=before;
  vkCmdPipelineBarrier2(cmd,&dependency);
  vkCmdFillBuffer(cmd,slot.counts.handle,batch.firstView*sizeof(uint32_t),
                  batch.viewCount*sizeof(uint32_t),0);
  // Per-(view, group) instance counters follow this batch's compact rows.
  if(groupCount)
    vkCmdFillBuffer(cmd,slot.lists.handle,
                    VkDeviceSize(batch.viewCount)*batch.recordCount*sizeof(uint32_t),
                    VkDeviceSize(batch.viewCount)*groupCount*sizeof(uint32_t),0);
  if(batchIndex==0) {
    if(slot.statisticsBase!=UINT32_MAX)
      vkCmdFillBuffer(cmd,slot.counts.handle,VkDeviceSize(slot.statisticsBase)*4,
                      slot.views*sizeof(uint32_t),0);
    if(profileEnvironment_) {
      vkCmdFillBuffer(cmd,slot.counts.handle,1280*sizeof(uint32_t),
                      slot.views*2*sizeof(uint32_t),0);
      vkCmdFillBuffer(cmd,slot.counts.handle,256*sizeof(uint32_t),
                      slot.views*sizeof(uint32_t),0);
    }
  }
  // Fills precede culling; culling's lists and counters precede emission.
  VkBufferMemoryBarrier2 work[2]{before[1],before[2]};
  for(auto &b:work) {
    b.srcStageMask=VK_PIPELINE_STAGE_2_CLEAR_BIT;
    b.srcAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    b.dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  }
  dependency.bufferMemoryBarrierCount=2;dependency.pBufferMemoryBarriers=work;
  vkCmdPipelineBarrier2(cmd,&dependency);
  if(batch.recordCount) {
    const uint32_t push[]{uint32_t(partition),batch.firstRecord,batch.recordCount,
        batch.firstView,batch.viewCount,slot.statisticsBase,firstGroup,groupCount};
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,compute_);
    vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelineLayout_,0,1,&slot.set,0,nullptr);
    vkCmdPushConstants(cmd,pipelineLayout_,VK_SHADER_STAGE_COMPUTE_BIT,80,sizeof(push),push);
    vkCmdDispatch(cmd,(batch.recordCount+63)/64,batch.viewCount,1);
    for(auto &b:work) {
      b.srcStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
      b.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    }
    vkCmdPipelineBarrier2(cmd,&dependency);
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,emit_);
    vkCmdDispatch(cmd,(groupCount+63)/64,batch.viewCount,1);
  }
  for(auto &b:before) {
    b.srcStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_CLEAR_BIT;
    b.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_TRANSFER_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT;b.dstAccessMask=VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT;
  }
  before[2].dstStageMask=VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT;
  before[2].dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  dependency.bufferMemoryBarrierCount=3;dependency.pBufferMemoryBarriers=before;
  vkCmdPipelineBarrier2(cmd,&dependency);
  slot.currentBatch=batch;slot.currentFirstGroup=firstGroup;slot.currentGroupCount=groupCount;
  slot.recordedPartition=partition;
  slot.nextBatch=batchIndex+1;slot.batchRecorded=true;
}
std::unique_ptr<CaptureWork::MaterialGraphics> CaptureWork::createMaterialGraphics(
    VkDescriptorSetLayout materialSet,std::span<const uint32_t> vertex,
    std::span<const uint32_t> fragment) const {
  if(!materialSet || vertex.size()<5 || fragment.size()<5)
    throw std::invalid_argument("Invalid material shadow capture program");
  auto result=std::make_unique<MaterialGraphics>(device_);
  const VkDescriptorSetLayout sets[]{layout_,materialSet};
  const VkPushConstantRange pushes[]{
      {VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,80},
      {VK_SHADER_STAGE_COMPUTE_BIT,80,32}};
  VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  pl.setLayoutCount=2;pl.pSetLayouts=sets;
  pl.pushConstantRangeCount=2;pl.pPushConstantRanges=pushes;
  check(vkCreatePipelineLayout(device_,&pl,nullptr,&result->layout));
  VkShaderModule modules[2]{};
  try {
    const std::span<const uint32_t> codes[]{vertex,fragment};
    VkPipelineShaderStageCreateInfo stages[2]{};
    for(unsigned i=0;i<2;++i) {
      VkShaderModuleCreateInfo sm{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
      sm.codeSize=codes[i].size_bytes();sm.pCode=codes[i].data();
      check(vkCreateShaderModule(device_,&sm,nullptr,&modules[i]));
      stages[i]={VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
      stages[i].stage=i?VK_SHADER_STAGE_FRAGMENT_BIT:VK_SHADER_STAGE_VERTEX_BIT;
      stages[i].module=modules[i];stages[i].pName="main";
    }
    const VkVertexInputBindingDescription bindings[]{
        {0,split_?12u:uint32_t(sizeof(Vertex)),VK_VERTEX_INPUT_RATE_VERTEX},
        {1,split_?20u:uint32_t(sizeof(Vertex)),VK_VERTEX_INPUT_RATE_VERTEX}};
    const VkVertexInputAttributeDescription attrs[]{
        {0,0,VK_FORMAT_R32G32B32_SFLOAT,0},
        {10,split_?1u:0u,VK_FORMAT_R32G32_SFLOAT,
            split_?12u:uint32_t(offsetof(Vertex,uv))}};
    VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vi.vertexBindingDescriptionCount=split_?2u:1u;vi.pVertexBindingDescriptions=bindings;
    vi.vertexAttributeDescriptionCount=2;vi.pVertexAttributeDescriptions=attrs;
    VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    ia.topology=VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo vp{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    vp.viewportCount=vp.scissorCount=1;
    VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    rs.polygonMode=VK_POLYGON_MODE_FILL;rs.cullMode=VK_CULL_MODE_NONE;
    rs.frontFace=VK_FRONT_FACE_COUNTER_CLOCKWISE;rs.lineWidth=1;
    rs.depthBiasEnable=mode_==Mode::ShadowAtlas;
    VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    ms.rasterizationSamples=VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    ds.depthTestEnable=ds.depthWriteEnable=VK_TRUE;
    ds.depthCompareOp=mode_==Mode::ShadowAtlas?VK_COMPARE_OP_LESS_OR_EQUAL:VK_COMPARE_OP_LESS;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    const VkDynamicState dynamic[]{VK_DYNAMIC_STATE_VIEWPORT,VK_DYNAMIC_STATE_SCISSOR,VK_DYNAMIC_STATE_DEPTH_BIAS};
    VkPipelineDynamicStateCreateInfo dyn{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dyn.dynamicStateCount=3;dyn.pDynamicStates=dynamic;
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.depthAttachmentFormat=VK_FORMAT_D32_SFLOAT;
    VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    info.pNext=&rendering;info.stageCount=2;info.pStages=stages;
    info.pVertexInputState=&vi;info.pInputAssemblyState=&ia;info.pViewportState=&vp;
    info.pRasterizationState=&rs;info.pMultisampleState=&ms;
    info.pDepthStencilState=&ds;info.pColorBlendState=&blend;
    info.pDynamicState=&dyn;info.layout=result->layout;
    check(vkCreateGraphicsPipelines(device_,cache_,1,&info,nullptr,&result->normal));
    if(mode_==Mode::ShadowAtlas) {
      ds.depthCompareOp=VK_COMPARE_OP_GREATER_OR_EQUAL;
      check(vkCreateGraphicsPipelines(device_,cache_,1,&info,nullptr,&result->reversed));
    }
  } catch(...) {
    for(auto module:modules)if(module)vkDestroyShaderModule(device_,module,nullptr);
    throw;
  }
  for(auto module:modules)vkDestroyShaderModule(device_,module,nullptr);
  return result;
}
void CaptureWork::bind(VkCommandBuffer cmd,unsigned index,VkDescriptorSet textures,
                       VkBuffer vertices,VkBuffer indices,size_t vertexCount,
                       const MaterialGraphics *material) {
  const auto &slot=slots_.at(index);
  if(!material && slot.commonMaterials) material=commonGraphics_.get();
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,material?material->normal:graphics_);
  const VkDescriptorSet sets[]{slot.set,textures};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,
                          material?material->layout:pipelineLayout_,0,2,sets,0,nullptr);
  const VkBuffer buffers[]{vertices,vertices};
  const VkDeviceSize offsets[]{0,vertexCount*24};
  vkCmdBindVertexBuffers(cmd,0,split_?2:1,buffers,offsets);
  vkCmdBindIndexBuffer(cmd,indices,0,VK_INDEX_TYPE_UINT32);
}
void CaptureWork::draw(VkCommandBuffer cmd,unsigned index,uint32_t layer,const std::array<float,16> &matrix,
                       const std::array<float,4> &depth,const MaterialGraphics *material) {
  const auto &slot=slots_.at(index);
  if(!material && slot.commonMaterials) material=commonGraphics_.get();
  if(mode_==Mode::ShadowAtlas)
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,
        depth[1]>0?(material?material->reversed:reverseGraphics_):
                   (material?material->normal:graphics_));
  struct Push {std::array<float,16> matrix;std::array<float,4> depth;} push{matrix,depth};
  vkCmdPushConstants(cmd,material?material->layout:pipelineLayout_,
                     VK_SHADER_STAGE_VERTEX_BIT|VK_SHADER_STAGE_FRAGMENT_BIT,0,sizeof(push),&push);
  const auto batch=slot.currentBatch;
  if(!slot.valid || !slot.batchRecorded || layer<batch.firstView ||
      layer-batch.firstView>=batch.viewCount)
    throw std::logic_error("Capture draw does not belong to the recorded batch");
  // At most one instanced command per group overlapping this batch.
  if(batch.recordCount)vkCmdDrawIndexedIndirectCount(cmd,slot.commands.handle,
    VkDeviceSize(layer-batch.firstView)*batch.recordCount*sizeof(VkDrawIndexedIndirectCommand),
    slot.counts.handle,layer*sizeof(uint32_t),slot.currentGroupCount,sizeof(VkDrawIndexedIndirectCommand));
}
} // namespace ovr::detail

namespace ovr::detail {
void CaptureWork::prepareDependencies(unsigned index,std::span<const uint8_t> force,
                                      VkImageView staticDepth,VkSampler sampler) {
  auto &slot=slots_.at(index);
  if(!dependencies_ || force.size()!=slot.views)throw std::logic_error("Invalid shadow dependency request");
  if(profileDependencies_) {
    if(slot.statisticsPending) {
      const auto *words=static_cast<const uint32_t *>(slot.readback.mapped);
      // Culling counts drawn caster-view instances; each view draws them
      // through at most one instanced command per mesh group.
      size_t dirty=0,instances=0;
      for(uint32_t view=0;view<slot.statisticsViews;++view) {
        dirty+=words[1+view]!=0;instances+=words[1+slot.statisticsViews+view];
      }
      std::fprintf(stderr,"OVRSHADOWDEPENDENCIES slot=%u views=%u changed=%u dirty=%zu instances=%zu\n",
                   index,slot.statisticsViews,words[0],dirty,instances);
      slot.statisticsPending=false;
    }
    if(!slot.readback.handle)
      slot.readback=allocate((1+2*maxViews)*sizeof(uint32_t),VK_BUFFER_USAGE_TRANSFER_DST_BIT,true);
  }
  auto &header=*static_cast<Header *>(slot.input.mapped);
  for(size_t i=0;i<force.size();++i)header.regions[i][0]=force[i];
  const VkDescriptorImageInfo image{sampler,staticDepth,VK_IMAGE_LAYOUT_GENERAL};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet=slot.seedSet;write.descriptorCount=1;write.descriptorType=VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
  write.pImageInfo=&image;
  vkUpdateDescriptorSets(device_,1,&write,0,nullptr);
}
void CaptureWork::recordDependencies(VkCommandBuffer cmd,unsigned index) {
  const auto &slot=slots_.at(index);
  VkBufferMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
  barrier.buffer=slot.counts.handle;barrier.size=VK_WHOLE_SIZE;
  barrier.srcQueueFamilyIndex=barrier.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
  barrier.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
  barrier.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
  barrier.dstStageMask=VK_PIPELINE_STAGE_2_CLEAR_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT|VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount=1;dependency.pBufferMemoryBarriers=&barrier;
  vkCmdPipelineBarrier2(cmd,&dependency);
  vkCmdFillBuffer(cmd,slot.counts.handle,1536*sizeof(uint32_t),sizeof(uint32_t),0);
  barrier.srcStageMask=VK_PIPELINE_STAGE_2_CLEAR_BIT;barrier.srcAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
  barrier.dstStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask=VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  vkCmdPipelineBarrier2(cmd,&dependency);
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,pipelineLayout_,0,1,&slot.set,0,nullptr);
  if(!slot.records.empty()) {
    vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,snapshot_);
    vkCmdDispatch(cmd,uint32_t((slot.records.size()+63)/64),1,1);
    barrier.srcStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    barrier.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    vkCmdPipelineBarrier2(cmd,&dependency);
  }
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,dependenciesPipeline_);
  vkCmdDispatch(cmd,(slot.views+63)/64,1,1);
  barrier.srcStageMask=VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.srcAccessMask=VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
  barrier.dstStageMask=VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT|VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
  barrier.dstAccessMask=VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
  vkCmdPipelineBarrier2(cmd,&dependency);
}
void CaptureWork::bindSeed(VkCommandBuffer cmd,unsigned index) {
  const auto &slot=slots_.at(index);
  vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,seedPipeline_);
  const VkDescriptorSet sets[]{slot.set,slot.seedSet};
  vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_GRAPHICS,seedPipelineLayout_,0,2,sets,0,nullptr);
}
void CaptureWork::seed(VkCommandBuffer cmd,unsigned index,uint32_t view) {
  const auto &slot=slots_.at(index);
  vkCmdDrawIndirect(cmd,slot.counts.handle,(256+view*4)*sizeof(uint32_t),1,sizeof(VkDrawIndirectCommand));
}
} // namespace ovr::detail

namespace ovr::detail {
void CaptureWork::recordStatistics(VkCommandBuffer cmd,unsigned index,uint64_t serial) {
  auto &slot=slots_.at(index);
  if(!profileDependencies_ && !profileEnvironment_)return;
  VkBufferMemoryBarrier2 barriers[2]{};
  for(unsigned i=0;i<2;++i) {
    auto &b=barriers[i];b={VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    b.buffer=i?slot.readback.handle:slot.counts.handle;b.size=VK_WHOLE_SIZE;
    b.srcQueueFamilyIndex=b.dstQueueFamilyIndex=VK_QUEUE_FAMILY_IGNORED;
    b.srcStageMask=VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT|VK_PIPELINE_STAGE_2_HOST_BIT;
    b.srcAccessMask=VK_ACCESS_2_MEMORY_READ_BIT|VK_ACCESS_2_MEMORY_WRITE_BIT;
    b.dstStageMask=VK_PIPELINE_STAGE_2_COPY_BIT;
    b.dstAccessMask=i?VK_ACCESS_2_TRANSFER_WRITE_BIT:VK_ACCESS_2_TRANSFER_READ_BIT;
  }
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.bufferMemoryBarrierCount=2;dependency.pBufferMemoryBarriers=barriers;
  vkCmdPipelineBarrier2(cmd,&dependency);
  if(profileEnvironment_) {
    const VkBufferCopy copies[]{
      {VkDeviceSize(slot.statisticsBase)*4,0,slot.views*sizeof(uint32_t)},
      {1280*sizeof(uint32_t),slot.views*sizeof(uint32_t),slot.views*2*sizeof(uint32_t)},
      {256*sizeof(uint32_t),slot.views*3*sizeof(uint32_t),slot.views*sizeof(uint32_t)}};
    vkCmdCopyBuffer(cmd,slot.counts.handle,slot.readback.handle,3,copies);
  } else {
    const VkBufferCopy copies[]{
      {1536*sizeof(uint32_t),0,sizeof(uint32_t)},
      {1280*sizeof(uint32_t),sizeof(uint32_t),slot.views*sizeof(uint32_t)},
      {VkDeviceSize(slot.statisticsBase)*4,(1+slot.views)*sizeof(uint32_t),slot.views*sizeof(uint32_t)}};
    vkCmdCopyBuffer(cmd,slot.counts.handle,slot.readback.handle,3,copies);
  }
  auto &b=barriers[1];b.srcStageMask=VK_PIPELINE_STAGE_2_COPY_BIT;b.srcAccessMask=VK_ACCESS_2_TRANSFER_WRITE_BIT;
  b.dstStageMask=VK_PIPELINE_STAGE_2_HOST_BIT;b.dstAccessMask=VK_ACCESS_2_HOST_READ_BIT;
  dependency.bufferMemoryBarrierCount=1;dependency.pBufferMemoryBarriers=&b;
  vkCmdPipelineBarrier2(cmd,&dependency);
  slot.statisticsViews=slot.views;slot.statisticsPending=true;
  slot.statisticsSerial=serial;
}
} // namespace ovr::detail
