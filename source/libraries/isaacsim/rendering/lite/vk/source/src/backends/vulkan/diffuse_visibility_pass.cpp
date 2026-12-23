// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "diffuse_visibility_pass.h"
#include "diffuse_visibility_classify_reuse_comp.h"
#include "diffuse_visibility_classify_reuse_profile_comp.h"
#include "diffuse_visibility_comp.h"
#include "diffuse_connectivity_map_comp.h"
#include "diffuse_visibility_dispatch_comp.h"
#include "diffuse_visibility_profile_comp.h"
#include "diffuse_visibility_trace_comp.h"
#include "diffuse_visibility_trace_profile_comp.h"
#include "diffuse_visibility_trace_rt_comp.h"
#include "diffuse_visibility_queued_reuse_comp.h"
#include "diffuse_visibility_queued_reuse_profile_comp.h"
#include "shader_material_variants.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <ovr/detail/gi_visibility_reuse.h>
#include <stdexcept>
#include <string>
namespace ovr::detail {
namespace {
void check(VkResult r) {
  if (r != VK_SUCCESS)
    throw std::runtime_error("Diffuse visibility Vulkan error " +
                             std::to_string(r));
}
void dependency(VkCommandBuffer cmd, VkPipelineStageFlags2 source,
                VkAccessFlags2 read, VkPipelineStageFlags2 target,
                VkAccessFlags2 write) {
  VkMemoryBarrier2 b{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  b.srcStageMask = source;
  b.srcAccessMask = read;
  b.dstStageMask = target;
  b.dstAccessMask = write;
  VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  info.memoryBarrierCount = 1;
  info.pMemoryBarriers = &b;
  vkCmdPipelineBarrier2(cmd, &info);
}
} // namespace
DiffuseVisibilityPass::DiffuseVisibilityPass(
    VkPhysicalDevice physical, VkDevice device, VkPipelineCache cache,
    std::span<const VkDescriptorSetLayout> sets, uint32_t slots, bool profile,
    bool hierarchy, bool reuse, bool timing, float timestampPeriod,
    uint32_t timestampBits, VkDescriptorSetLayout rayScene)
    : physical_(physical), device_(device), cache_(cache), profile_(profile),
      hierarchy_(hierarchy), reuse_(reuse), slotCount_(slots) {
  if (const char *value = std::getenv("OVR_GI_CONNECTIVITY_MAPS")) {
    mapMode_ = uint32_t(std::strtoul(value, nullptr, 10));
    if (mapMode_ > 3)
      throw std::invalid_argument("OVR_GI_CONNECTIVITY_MAPS must be 0..3");
    maps_ = mapMode_ != 0;
  }
  {
    const char *value = std::getenv("OVR_GI_RAY_QUEUE");
    rayQueue_ = !reuse_ && (!value || std::strcmp(value, "0") != 0);
  }
  if (!slots || slots > 32 || sets.size() != 5)
    throw std::invalid_argument("Invalid diffuse visibility layout/slots");
  try {
    if(timing && timestampBits && timestampBits<=64) {
      timestampPeriod_=timestampPeriod;
      timestampMask_=timestampBits==64?UINT64_MAX:((uint64_t(1)<<timestampBits)-1);
      VkQueryPoolCreateInfo q{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
      q.queryType=VK_QUERY_TYPE_TIMESTAMP;q.queryCount=slots*3;
      check(vkCreateQueryPool(device_,&q,nullptr,&timingQueries_));
    }
    if(std::getenv("OVR_PROFILE_GI_VISIBILITY") && timestampBits && timestampBits<=64) {
      timestampPeriod_=timestampPeriod;
      timestampMask_=timestampBits==64?UINT64_MAX:((uint64_t(1)<<timestampBits)-1);
      VkQueryPoolCreateInfo q{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
      q.queryType=VK_QUERY_TYPE_TIMESTAMP;q.queryCount=slots*8;
      check(vkCreateQueryPool(device_,&q,nullptr,&phaseQueries_));
    }
    if(maps_ && timestampBits && timestampBits<=64) {
      timestampPeriod_=timestampPeriod;
      timestampMask_=timestampBits==64?UINT64_MAX:((uint64_t(1)<<timestampBits)-1);
      VkQueryPoolCreateInfo q{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
      q.queryType=VK_QUERY_TYPE_TIMESTAMP;q.queryCount=slots*2;
      check(vkCreateQueryPool(device_,&q,nullptr,&mapQueries_));
    }
    profileReuse_=reuse_ && profile;
    masks_ = allocate(bytes_, false, maskUsage());
    if (rayQueue_) {
      rayCounts_.resize(slots);
      for (auto &b : rayCounts_) b = allocate(64, true, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
      if (maps_) {
        mapCounts_.resize(slots);
        for (auto &b : mapCounts_) b = allocate(16, true, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
      }
    }
    std::vector<VkDescriptorSetLayout> layouts(sets.begin(),sets.end());
    if(reuse_) {
      VkPhysicalDeviceProperties props{};vkGetPhysicalDeviceProperties(physical_,&props);
      if(props.limits.maxBoundDescriptorSets<6)
        throw std::runtime_error("Connectivity history requires six descriptor sets");
      const VkDescriptorSetLayoutBinding bindings[]{
        {0,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
        {1,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
        {2,VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr},
        {3,VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,1,VK_SHADER_STAGE_COMPUTE_BIT,nullptr}};
      VkDescriptorSetLayoutCreateInfo dl{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
      dl.bindingCount=4;dl.pBindings=bindings;
      check(vkCreateDescriptorSetLayout(device_,&dl,nullptr,&historyLayout_));
      layouts.push_back(historyLayout_);
      const VkDescriptorPoolSize sizes[]{{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,slots*3},{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,slots}};
      VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
      pool.maxSets=slots;pool.poolSizeCount=2;pool.pPoolSizes=sizes;
      check(vkCreateDescriptorPool(device_,&pool,nullptr,&historyPool_));
      std::vector<VkDescriptorSetLayout> copies(slots,historyLayout_);
      historySets_.resize(slots);parameters_.resize(slots);snapshots_.resize(slots);
      VkDescriptorSetAllocateInfo a{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      a.descriptorPool=historyPool_;a.descriptorSetCount=slots;a.pSetLayouts=copies.data();
      check(vkAllocateDescriptorSets(device_,&a,historySets_.data()));
      for(auto& b:history_)b=allocate(80,false,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT);
      queue_=allocate(16,false,VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
      for(auto& b:parameters_)b=allocate(96,true,VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT);
      if(profileReuse_)for(auto& b:snapshots_)b=allocate(16,true,VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    }
    VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, 80};
    VkPipelineLayoutCreateInfo layout{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = uint32_t(layouts.size());
    layout.pSetLayouts = layouts.data();
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_, &layout, nullptr, &layout_));
    if (rayQueue_ && rayScene && !reuse_) {
      // Sets 0-4 and the push range match layout_: those bindings survive.
      std::vector<VkDescriptorSetLayout> traceSets(sets.begin(), sets.end());
      traceSets.push_back(rayScene);
      layout.setLayoutCount = uint32_t(traceSets.size());
      layout.pSetLayouts = traceSets.data();
      check(vkCreatePipelineLayout(device_, &layout, nullptr, &traceLayout_));
      rayQuery_ = true;
    }

  } catch (...) {
    destroy();
    throw;
  }
}
auto DiffuseVisibilityPass::createPipelines(bool common) const
    -> PipelinePreparation::Handles {
  PipelinePreparation::Handles result{};
  VkShaderModule module{};
  const auto start = std::chrono::steady_clock::now();
  try {
    VkShaderModuleCreateInfo shader{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    auto code =
        profile_
            ? std::span<const uint32_t>(diffuse_visibility_profile_comp_spv)
            : std::span<const uint32_t>(diffuse_visibility_comp_spv);
    if (reuse_)
      code = profile_ ? std::span<const uint32_t>(
                            diffuse_visibility_classify_reuse_profile_comp_spv)
                      : std::span<const uint32_t>(
                            diffuse_visibility_classify_reuse_comp_spv);
    if (common)
      code = commonMaterialShader(code);
    shader.codeSize = code.size_bytes();
    shader.pCode = code.data();
    check(vkCreateShaderModule(device_, &shader, nullptr, &module));
    VkComputePipelineCreateInfo create{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    create.layout = layout_;
    create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    create.stage.module = module;
    create.stage.pName = "main";
    // OVR_GI_MIN_CORNER_WEIGHT: skip probe connections lighter than this
    // (diffuse_visibility.comp). Default 0.1 on views of 2^20 pixels or more
    // (the mask-sharing gate, minCornerWeightBit): factory mask 28.9 -> 20.6
    // ms with outliers 0.243 -> 0.186, warehouse 4.6 -> 2.8 ms. On the
    // 640x360 fixtures, whose pixels are coarse against the probe spacing, it
    // leaks (near_clipping, cornell_box fail), so small views test every
    // connection. Setting the variable applies it to every view size.
    float minimumWeight = .1f;
    if (const char *value = std::getenv("OVR_GI_MIN_CORNER_WEIGHT")) {
      char *end = nullptr;
      minimumWeight = std::strtof(value, &end);
      if (!*value || *end || !(minimumWeight >= 0) || minimumWeight > .125f)
        throw std::invalid_argument("OVR_GI_MIN_CORNER_WEIGHT must be in [0, 0.125]");
    }
    uint32_t weightBits;
    std::memcpy(&weightBits, &minimumWeight, 4);
    // OVR_GI_MOMENT_SKIP=0: test every connection by ray, including those
    // the distance moments already occlude (H28).
    const bool momentSkip = !(std::getenv("OVR_GI_MOMENT_SKIP") &&
                              std::strcmp(std::getenv("OVR_GI_MOMENT_SKIP"), "0") == 0);
    // Weighted visible decisions (diffuseMapClassify): factory connection
    // rays 142k -> 74k at 0.45 with the Lit suite unchanged; 0: unanimous.
    float decisive = .45f;
    if (const char *value = std::getenv("OVR_GI_MAP_DECISIVE")) {
      char *end = nullptr;
      decisive = std::strtof(value, &end);
      if (!*value || *end || !(decisive >= 0) || !(decisive < .5f))
        throw std::invalid_argument("OVR_GI_MAP_DECISIVE must be in [0, 0.5)");
    }
    uint32_t decisiveBits;
    std::memcpy(&decisiveBits, &decisive, 4);
    const uint32_t flags[]{3, uint32_t(profile_), uint32_t(hierarchy_),
                           weightBits, uint32_t(momentSkip), mapMode_,
                           uint32_t(std::getenv("OVR_GI_MAP_DEBUG_SKIP") ? std::strtoul(std::getenv("OVR_GI_MAP_DEBUG_SKIP"), nullptr, 10) : 0),
                           decisiveBits, uint32_t(rayQueue_), uint32_t(profileReuse_)};
    const VkSpecializationMapEntry entries[]{
        {53, 0, 4}, {59, 4, 4}, {60, 8, 4}, {63, 12, 4}, {64, 16, 4}, {70, 20, 4}, {71, 24, 4}, {72, 28, 4}, {73, 32, 4}, {61, 36, 4}};
    const VkSpecializationInfo specialization{reuse_?10u:9u, entries, sizeof(flags), flags};
    create.stage.pSpecializationInfo = &specialization;
    check(vkCreateComputePipelines(device_, cache_, 1, &create, nullptr,
                                   &result[0]));
    vkDestroyShaderModule(device_, module, nullptr);
    module = {};
    const auto extra=[&](std::span<const uint32_t> code,VkPipeline& out,bool specialize) {
      if(common && specialize)code=commonMaterialShader(code);
      shader.pCode=code.data();shader.codeSize=code.size_bytes();
      check(vkCreateShaderModule(device_,&shader,nullptr,&module));
      create.stage.module=module;create.stage.pSpecializationInfo=specialize?&specialization:nullptr;
      check(vkCreateComputePipelines(device_, cache_, 1, &create, nullptr,
                                     &out));
      vkDestroyShaderModule(device_,module,nullptr);module={};
    };
    // Connectivity map tracing (diffuse_connectivity_map.glsl), with the
    // mask's coverage rules.
    if(maps_)extra(diffuse_connectivity_map_comp_spv, result[3], true);
    if(rayQueue_ && rayQuery_) {
      create.layout=traceLayout_;
      extra(diffuse_visibility_trace_rt_comp_spv, result[4], true);
      create.layout=layout_;
    } else if(rayQueue_) {
      extra(profile_ ? std::span<const uint32_t>(diffuse_visibility_trace_profile_comp_spv)
                     : std::span<const uint32_t>(diffuse_visibility_trace_comp_spv), result[4], true);
    }
    if(reuse_) {
      extra(profile_ ? std::span<const uint32_t>(
                           diffuse_visibility_queued_reuse_profile_comp_spv)
                     : std::span<const uint32_t>(
                           diffuse_visibility_queued_reuse_comp_spv),
            result[1], true);
      extra(diffuse_visibility_dispatch_comp_spv, result[2], false);
    }
  } catch (...) {
    if (module)
      vkDestroyShaderModule(device_, module, nullptr);
    for (auto pipeline : result)
      if (pipeline)
        vkDestroyPipeline(device_, pipeline, nullptr);
    throw;
  }
  const char *profile = std::getenv("OVR_PROFILE_VK_INIT");
  if (profile && std::strcmp(profile, "0"))
    std::fprintf(stderr, "OVRGIVISINIT reuse=%u common=%u pipeline_ms=%.3f\n",
                 unsigned(reuse_), unsigned(common),
                 std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - start)
                     .count());
  return result;
}
bool DiffuseVisibilityPass::prepareMaterials(bool common, bool provisional) {
  if (!pipelines_[common].prepare(device_, provisional, [this, common] {
        return createPipelines(common);
      }))
    return false;
  if (commonMaterials_ != common) {
    commonMaterials_ = common;
    invalidate();
  }
  return true;
}
DiffuseVisibilityPass::~DiffuseVisibilityPass() { destroy(); }
DiffuseVisibilityPass::Buffer
DiffuseVisibilityPass::allocate(VkDeviceSize bytes,bool mapped,VkBufferUsageFlags usage) {
  VkPhysicalDeviceProperties props{};
  vkGetPhysicalDeviceProperties(physical_, &props);
  if (bytes > props.limits.maxStorageBufferRange)
    throw std::runtime_error("Diffuse visibility buffer range unsupported");
  Buffer b;
  try {
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device_, &create, nullptr, &b.handle));
    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(device_, b.handle, &req);
    VkPhysicalDeviceMemoryProperties memory{};
    vkGetPhysicalDeviceMemoryProperties(physical_, &memory);
    const auto required=mapped?VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT|VK_MEMORY_PROPERTY_HOST_COHERENT_BIT:
                               VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = memory.memoryTypeCount;
    for (uint32_t i = 0; i < memory.memoryTypeCount; ++i)
      if ((req.memoryTypeBits & (1u << i)) &&
          (memory.memoryTypes[i].propertyFlags &
           required)==required) {
        type = i;
        break;
      }
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("No diffuse visibility memory type");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = req.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device_, &allocation, nullptr, &b.memory));
    check(vkBindBufferMemory(device_, b.handle, b.memory, 0));
    if(mapped)check(vkMapMemory(device_,b.memory,0,bytes,0,&b.mapped));
  } catch (...) {
    release(b);
    throw;
  }
  return b;
}
void DiffuseVisibilityPass::release(Buffer &b) {
  if(b.mapped)vkUnmapMemory(device_,b.memory);
  if (b.handle)
    vkDestroyBuffer(device_, b.handle, nullptr);
  if (b.memory)
    vkFreeMemory(device_, b.memory, nullptr);
  b = {};
}
void DiffuseVisibilityPass::destroy() {
  for(auto& pipelines:pipelines_)pipelines.reset();
  if(timingQueries_)vkDestroyQueryPool(device_,timingQueries_,nullptr);
  if(mapQueries_)vkDestroyQueryPool(device_,mapQueries_,nullptr);
  if(phaseQueries_)vkDestroyQueryPool(device_,phaseQueries_,nullptr);
  if (layout_)
    vkDestroyPipelineLayout(device_, layout_, nullptr);
  if (traceLayout_)
    vkDestroyPipelineLayout(device_, traceLayout_, nullptr);
  for (auto &b : retired_)
    release(b.buffer);
  retired_.clear();
  release(masks_);
  for(auto& b:history_)release(b);
  release(queue_);
  for(auto& b:parameters_)release(b);
  for(auto& b:snapshots_)release(b);
  for(auto& b:rayCounts_)release(b);
  for(auto& b:mapCounts_)release(b);
  if(historyPool_)vkDestroyDescriptorPool(device_,historyPool_,nullptr);
  if(historyLayout_)vkDestroyDescriptorSetLayout(device_,historyLayout_,nullptr);
}
void DiffuseVisibilityPass::bind(uint32_t slot, VkDescriptorSet set) {
  if (slot >= slotCount_)
    throw std::invalid_argument("Invalid diffuse visibility binding slot");
  VkDescriptorBufferInfo info{masks_.handle, 0, bytes_};
  VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
  write.dstSet = set;
  write.dstBinding = 23;
  write.descriptorCount = 1;
  write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  write.pBufferInfo = &info;
  vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
  boundSlots_ |= 1u << slot;
}
void DiffuseVisibilityPass::prepare(uint32_t slot, VkDescriptorSet set,
                                    uint32_t width, uint32_t height) {
  if (slot >= slotCount_ || !width || !height ||
      uint64_t(width) * height > UINT32_MAX)
    throw std::invalid_argument("Invalid diffuse visibility extent/slot");
  const uint64_t pixels = uint64_t(width) * height;
  const auto needed = rayQueue_ ? rayQueueOffset(pixels) + rayQueueBytes(pixels) : VkDeviceSize(pixels) * 4;
  if (needed > bytes_) {
    auto next = allocate(needed, false, maskUsage());
    std::array<Buffer,2> nextHistory{};
    Buffer nextQueue{};
    try {
      if(reuse_)for(auto& b:nextHistory)b=allocate(64+needed*4,false,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_SRC_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT);
      if(reuse_)nextQueue=allocate(16+needed,false,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT|VK_BUFFER_USAGE_TRANSFER_DST_BIT|VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT);
      retired_.reserve(retired_.size()+4);
      retired_.push_back({masks_, boundSlots_});
      if(reuse_)for(auto b:history_)retired_.push_back({b,boundSlots_});
      if(reuse_)retired_.push_back({queue_,boundSlots_});
    } catch (...) {
      release(next);
      for(auto& b:nextHistory)release(b);
      release(nextQueue);
      throw;
    }
    masks_ = next;
    bytes_ = needed;
    rebindSlots_ = boundSlots_;
    boundSlots_ = 0;
    if(reuse_){history_=nextHistory;queue_=nextQueue;historyInitialized_=false;}
  }
  const uint32_t bit = 1u << slot;
  if (!(boundSlots_ & bit) || (rebindSlots_ & bit))
    bind(slot, set);
  boundSlots_ |= bit;
  rebindSlots_ &= ~bit;
  for (auto &old : retired_)
    old.slots &= ~bit;
  for (auto i = retired_.begin(); i != retired_.end();)
    if (!i->slots) {
      release(i->buffer);
      i = retired_.erase(i);
    } else
      ++i;
  if(reuse_) {
    if(width!=width_ || height!=height_)historyInitialized_=false;
    const VkDescriptorBufferInfo infos[]{{history_[historyIndex_].handle,0,64+bytes_*4},
      {history_[1-historyIndex_].handle,0,64+bytes_*4},{parameters_[slot].handle,0,96},{queue_.handle,0,16+bytes_}};
    VkWriteDescriptorSet writes[4]{};
    for(unsigned i=0;i<4;++i) {
      writes[i]={VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};writes[i].dstSet=historySets_[slot];
      writes[i].dstBinding=i;writes[i].descriptorCount=1;writes[i].pBufferInfo=&infos[i];
      writes[i].descriptorType=i==2?VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    }
    vkUpdateDescriptorSets(device_,4,writes,0,nullptr);
  }
  width_ = width;
  height_ = height;
}
void DiffuseVisibilityPass::record(VkCommandBuffer command,
                                   std::span<const VkDescriptorSet> sets,
                                   const std::array<float, 16> &camera,
                                   uint32_t vertices, bool split,uint32_t slot,
                                   bool resetConnectivity,bool dependencyUpdate,
                                   const GiVisibilityReuseEvaluation& evaluation,
                                   uint64_t outputPixels, uint32_t probes, uint64_t fieldUpdate,
                                   VkDescriptorSet rayScene, bool geometryAnimated) {
  validateGiVisibilityReuse(evaluation);
  if (!width_ || !height_ || sets.size() != 5)
    throw std::logic_error("Diffuse visibility was not prepared");
  if(timingQueries_) {
    vkCmdResetQueryPool(command,timingQueries_,slot*3,3);
    vkCmdWriteTimestamp2(command,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,timingQueries_,slot*3);
  }
  dependency(command,
             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_TRANSFER_BIT | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
             VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_READ_BIT | VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT,
             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_TRANSFER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                 VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_TRANSFER_WRITE_BIT);
  if(reuse_) {
    auto* parameters=static_cast<std::byte*>(parameters_.at(slot).mapped);
    std::memcpy(parameters,previousCamera_.data(),64);
    const uint32_t flags[]{width_,height_,uint32_t(historyInitialized_ && !resetConnectivity && evaluation==previousEvaluation_),uint32_t(dependencyUpdate)};
    // A changed projection uses the qualified neighborhood guard. An identical
    // projection may reuse the same receiver without requiring four adjacent
    // pixels to share its primitive. Both retain cell/identity/anchor checks.
    const bool cameraChanged=camera!=previousCamera_;
    const float controls[]{cameraChanged?evaluation.cameraTolerance:evaluation.stationaryTolerance,float(cameraChanged),0,0};
    std::memcpy(parameters+64,flags,16);std::memcpy(parameters+80,controls,16);
    if(profileReuse_) {
      vkCmdFillBuffer(command,history_[1-historyIndex_].handle,0,16,0);
    }
    vkCmdFillBuffer(command,queue_.handle,0,16,0);
    {
      dependency(command,VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    }
  }
  vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0,
                          uint32_t(sets.size()), sets.data(), 0, nullptr);
  // Maps go stale (placement, rebuilt cells, newly active probes) only in a
  // field update: check them once after each, not in every view (P5: 16
  // sensor-rig views each dispatched 4,096 early-out groups).
  // A map pays for its 1,024 nearest-hit rays only when later frames reuse it.
  // Geometry that moves frame after frame re-invalidates the same maps in
  // every update: Pyramid's 1,015 falling boxes retraced all 1,280 each frame
  // (9.8 of this pass's 10.3 ms, against 0.5 ms tracing the connections by
  // ray). While geometry moves on consecutive frames and the last map pass
  // took at least OVR_GI_MAP_DEFER_MS of GPU time (default 1), stale maps
  // stay stale and their connections trace by ray; the retrace follows in the
  // first frame without a geometry change. Maps decide a few connections
  // differently from rays, so cheap retraces continue (instancer_animated
  // retraces all 1,024 maps of its small scene each frame; deferred, its
  // sequence left fresh renders on 0.13% of pixels, rotating_box 0.36%).
  // OVR_GI_MAP_DEFER=0 retraces every update.
  static const bool deferAnimated = [] {
    const char *value = std::getenv("OVR_GI_MAP_DEFER");
    return !value || std::strcmp(value, "0") != 0;
  }();
  static const double deferMs = [] {
    const char *value = std::getenv("OVR_GI_MAP_DEFER_MS");
    return value && *value ? std::strtod(value, nullptr) : 1.0;
  }();
  if (mapQueries_ && (mapTimed_ & (1u << slot))) {
    uint64_t times[2]{};
    if (vkGetQueryPoolResults(device_, mapQueries_, slot * 2, 2, sizeof(times), times, sizeof(uint64_t),
                              VK_QUERY_RESULT_64_BIT) == VK_SUCCESS)
      lastMapMs_ = double((times[1] - times[0]) & timestampMask_) * timestampPeriod_ / 1e6;
    mapTimed_ &= ~(1u << slot);
  }
  const bool counting = maps_ && rayQueue_ && !mapCounts_.empty();
  if (counting && (mapCountsValid_ & (1u << slot))) {
    lastRetraced_ = *static_cast<const uint32_t *>(mapCounts_.at(slot).mapped);
    mapCountsValid_ &= ~(1u << slot);
  }
  const bool newUpdate = fieldUpdate != mappedUpdate_;
  const bool defer = deferAnimated && mapQueries_ && geometryAnimated && lastMapMs_ >= deferMs;
  static const bool mapLog = std::getenv("OVR_GI_RAY_QUEUE_LOG") != nullptr;
  if (mapLog && maps_ && probes && (newUpdate || mapsDeferred_))
    std::fprintf(stderr, "OVRGIMAPS slot=%u update=%llu animated=%d last_retraced=%u last_ms=%.3f defer=%d\n", slot,
                 static_cast<unsigned long long>(fieldUpdate), int(geometryAnimated), lastRetraced_, lastMapMs_, int(defer));
  if (maps_ && probes && newUpdate && defer) {
    mappedUpdate_ = fieldUpdate;
    mapsDeferred_ = true;
  } else if (maps_ && probes && (newUpdate || mapsDeferred_)) {
    mappedUpdate_ = fieldUpdate;
    mapsDeferred_ = false;
    const VkDeviceSize countOffset = rayQueueOffset(uint64_t(width_) * height_) + 52;
    if (counting) {
      vkCmdFillBuffer(command, masks_.handle, countOffset, 4, 0);
      dependency(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                 VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
      // rayQueueBase() reads the extent from the push constants.
      const uint32_t params[]{vertices, 128u, width_, height_};
      vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, 64, camera.data());
      vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16, params);
    }
    // Retrace the maps the update invalidated; one workgroup per probe, and
    // current maps return at once.
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][3]);
    if (mapQueries_) {
      vkCmdResetQueryPool(command, mapQueries_, slot * 2, 2);
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, mapQueries_, slot * 2);
    }
    vkCmdDispatch(command, probes, 1, 1);
    if (mapQueries_) {
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, mapQueries_, slot * 2 + 1);
      mapTimed_ |= 1u << slot;
    }
    dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    if (counting) {
      dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
      const VkBufferCopy copy{countOffset, 0, 4};
      vkCmdCopyBuffer(command, masks_.handle, mapCounts_.at(slot).handle, 1, &copy);
      // The map counter at byte 52 overlaps the ray queue headers.
      // Finish reading it before vkCmdUpdateBuffer resets those headers.
      dependency(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_HOST_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                     VK_PIPELINE_STAGE_2_CLEAR_BIT,
                 VK_ACCESS_2_HOST_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
      mapCountsValid_ |= 1u << slot;
    }
  }
  vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][0]);
  if(reuse_)vkCmdBindDescriptorSets(command,VK_PIPELINE_BIND_POINT_COMPUTE,layout_,5,1,&historySets_.at(slot),0,nullptr);
  vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, 64,
                     camera.data());
  // H38: one leader per 2x2 block first, then the other pixels copy its mask
  // for corners both test where they share its cell and instance (small pixel
  // footprints only). Small views are latency-bound: two serial phases there
  // cost more than the rays they save (16 x 256^2 sensor rig: 0.75 -> 1.31 ms
  // per view). A scaled large output still benefits from sharing at 540p
  // and above. Using only the internal raster area made Factory's GI pass
  // more expensive at 67% scale than at native 1080p.
  static const auto configuredThreshold = []() -> std::optional<uint64_t> {
    if (const char *value = std::getenv("OVR_GI_MASK_SHARING"))
      return std::strtoull(value, nullptr, 10);
    return std::nullopt;
  }();
  constexpr uint64_t largeView = 1ull << 20;
  const uint64_t threshold = configuredThreshold.value_or(
      outputPixels >= largeView ? 960u * 540u : largeView);
  const bool sharing = threshold != 0 && uint64_t(width_) * height_ >= threshold;
  // Bit 5: apply the minimum corner weight (pipeline constant) to this view.
  static const bool weightEverywhere = std::getenv("OVR_GI_MIN_CORNER_WEIGHT") != nullptr;
  const uint32_t weightBit = (weightEverywhere || sharing) ? 32u : 0u;
  // H44: a 4x4 leader level before the 2x2 one (Moore Lane mask -1.0 ms on
  // its kitchen view, -2.3 ms facing the wall; perf 40.7 -> 38.6 ms, accuracy
  // unchanged). Forced onto 640x360 fixtures it flips color_temperature
  // (0.0318 -> 0.0326), so it shared the large-view gate. Since connections
  // are queued and their candidates split (OVR_GI_RAY_SPLIT), each phase's
  // drain costs more than the rays the coarse level saves: one level traces
  // twice the connections (factory 78k -> 162k) yet factory 15.61 -> 13.69 ms,
  // dsx-overview 52.45 -> 50.52, studio-orbit 2.73 -> 2.30, warehouse 5.97 ->
  // 5.67, others within 0.1 ms, captures unchanged. Off by default;
  // OVR_GI_MASK_LEVELS=2 restores it.
  static const bool twoLevel = [] {
    const char *value = std::getenv("OVR_GI_MASK_LEVELS");
    return value && std::strcmp(value, "2") == 0;
  }();
  // H50: leaders whose pixel footprint is well inside the sharing gate defer
  // their followers to the colour pass's gather (bit 16), which reuses a
  // matching adjacent leader's connections; the follower phase then skips
  // those blocks after one read. Moore Lane 30.3 -> 27.2 ms with identical
  // captures. OVR_GI_MASK_GATHER=0 keeps every follower in this pass.
  static const bool gatherFollowers = [] {
    const char *value = std::getenv("OVR_GI_MASK_GATHER");
    return !value || std::strcmp(value, "0") != 0;
  }();
  const uint32_t deferBit = gatherFollowers ? 16u : 0u;
  // Trace the connections the last phase queued, densely, before anything
  // reads its masks (followers copy leaders' words; the gather reads all).
  const VkDeviceSize queueOffset = rayQueueOffset(uint64_t(width_) * height_);
  // Single-phase views (under the sharing gate: sensor rig, warehouse-720)
  // gain most: sensor rig 10.8 -> 7.5 ms. On shared 1080p views each of the
  // three phases needs its own drain and barriers, which cost as much as the
  // queue saves (lamp-hall +3%, dsx-overview +3%, factory -2%), so they keep
  // inline rays unless OVR_GI_RAY_QUEUE=2.
  static const bool queueShared = [] {
    const char *value = std::getenv("OVR_GI_RAY_QUEUE");
    return value && std::strcmp(value, "2") == 0;
  }();
  // Shared views queue when the slot's last frame had at least
  // OVR_GI_RAY_QUEUE_MIN undecided connections (default 32768; factory
  // ~79k: 18.9 -> 17.9 ms; lamp-hall, few: +3% when forced).
  static const uint64_t queueMinimum = [] {
    const char *value = std::getenv("OVR_GI_RAY_QUEUE_MIN");
    return value && *value ? std::strtoull(value, nullptr, 10) : uint64_t(32768);
  }();
  uint64_t previousRays = 0;
  if (rayQueue_ && (rayCountsValid_ & (1u << slot))) {
    const auto *words = static_cast<const uint32_t *>(rayCounts_.at(slot).mapped);
    previousRays = uint64_t(words[0]) + words[4] + words[8] + words[12];
  }
  // Hardware drains need this frame's ray scene; without it trace inline.
  // With hardware rays every view queues: the drain is cheap.
  const bool queueing = rayQueue_ && (!rayQuery_ || rayScene) &&
                        (rayQuery_ || !sharing || queueShared ||
                         (queueMinimum && previousRays >= queueMinimum));
  static const bool queueLog = std::getenv("OVR_GI_RAY_QUEUE_LOG") != nullptr;
  if (queueLog)
    std::fprintf(stderr, "OVRGIRAYQUEUE slot=%u sharing=%d previous=%llu queueing=%d\n", slot,
                 int(sharing), static_cast<unsigned long long>(previousRays), int(queueing));
  const uint32_t queueBit = queueing ? 64u : 0u;
  const auto drain = [&](uint32_t region) {
    if (!queueing) return;
    const auto compute = [&](VkPipelineStageFlags2 target, VkAccessFlags2 access) {
      dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, target, access);
    };
    compute(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
            VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][4]);
    if (rayQuery_)
      vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, traceLayout_, 5, 1,
                              &rayScene, 0, nullptr);
    // Arguments follow the region's count word: {groups, 1, 1}.
    vkCmdDispatchIndirect(command, masks_.handle, queueOffset + 16 * region + 4);
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][0]);
  };
  if (rayQueue_) {
    // Region headers {count, groups, 1, 1}: indirect arguments as filled.
    // OVR_GI_RAY_SPLIT=K (1, 2, 4, 8): K workgroups per 64 queued
    // connections (the indirect y), each testing one K-th of the cell's
    // candidates (diffuse_cell_candidates.glsl).
    static const uint32_t candidateSplit = [] {
      const char *value = std::getenv("OVR_GI_RAY_SPLIT");
      const uint32_t k = value ? uint32_t(std::strtoul(value, nullptr, 10)) : 8u;
      return k == 2 || k == 4 || k == 8 || k == 16 ? k : 1u;
    }();
    const uint32_t headers[16]{0, 0, candidateSplit, 1, 0, 0, candidateSplit, 1, 0, 0, candidateSplit, 1, 0, 0, 0, 0};
    vkCmdUpdateBuffer(command, masks_.handle, queueOffset, sizeof(headers), headers);
    dependency(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
               VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  }
  // OVR_PROFILE_GI_VISIBILITY: 0 start, 1 coarse, 2 drain 0, 3 leaders,
  // 4 drain 1, 5 followers, 6 drain 2 (single-phase: 1 pass, 2 drain).
  if (phaseQueries_ && (phaseTimed_ & (1u << slot))) {
    uint64_t t[7]{};
    if (vkGetQueryPoolResults(device_, phaseQueries_, slot * 8, 7, sizeof(t), t, sizeof(uint64_t),
                              VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
      double ms[6];
      for (int i = 0; i < 6; ++i) ms[i] = double((t[i + 1] - t[i]) & timestampMask_) * timestampPeriod_ / 1e6;
      const auto *w = static_cast<const uint32_t *>(rayCounts_.at(slot).mapped);
      std::fprintf(stderr, "OVRGIVISPHASES coarse=%.3f drain0=%.3f leaders=%.3f drain1=%.3f followers=%.3f drain2=%.3f "
                   "queued=%u\n", ms[0], ms[1], ms[2], ms[3], ms[4], ms[5], w[0] + w[4] + w[8]);
    }
    phaseTimed_ &= ~(1u << slot);
  }
  const auto phaseStamp = [&](uint32_t i) {
    if (phaseQueries_)
      vkCmdWriteTimestamp2(command, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, phaseQueries_, slot * 8 + i);
  };
  if (phaseQueries_) {
    vkCmdResetQueryPool(command, phaseQueries_, slot * 8, 8);
    phaseStamp(0);
  }
  if (sharing && !reuse_) {
    const auto storageDependency = [&] {
      dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                 VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                 VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    };
    if (twoLevel) {
      const uint32_t coarse[]{vertices, uint32_t(split) | (3u << 1) | deferBit | weightBit | queueBit, width_, height_};
      vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16, coarse);
      vkCmdDispatch(command, ((width_ + 3) / 4 + 7) / 8, ((height_ + 3) / 4 + 7) / 8, 1);
      phaseStamp(1);
      drain(0);
      storageDependency();
      phaseStamp(2);
    } else {
      phaseStamp(1);
      phaseStamp(2);
    }
    const uint32_t leaders[]{vertices, uint32_t(split) | (1u << 1) | (twoLevel ? 8u : 0u) | deferBit | weightBit | queueBit, width_, height_};
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16, leaders);
    vkCmdDispatch(command, ((width_ + 1) / 2 + 7) / 8, ((height_ + 1) / 2 + 7) / 8, 1);
    phaseStamp(3);
    drain(1);
    storageDependency();
    phaseStamp(4);
    const uint32_t followers[]{vertices, uint32_t(split) | (2u << 1) | deferBit | weightBit | queueBit, width_, height_};
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16, followers);
    vkCmdDispatch(command, (width_ + 7) / 8, (height_ + 7) / 8, 1);
    phaseStamp(5);
    drain(2);
    phaseStamp(6);
    if (phaseQueries_) phaseTimed_ |= 1u << slot;
  } else {
    const uint32_t params[]{vertices, uint32_t(split) | weightBit | (reuse_ ? 0u : queueBit), width_, height_};
    vkCmdPushConstants(command, layout_, VK_SHADER_STAGE_COMPUTE_BIT, 64, 16,
                       params);
    vkCmdDispatch(command, (width_ + 7) / 8, (height_ + 7) / 8, 1);
    if (!reuse_) drain(0);
  }
  if(timingQueries_)vkCmdWriteTimestamp2(command,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,timingQueries_,slot*3+1);
  if(reuse_) {
    dependency(command,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][2]);
    vkCmdDispatch(command,1,1,1);
    dependency(command,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
               VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_[commonMaterials_][1]);
    vkCmdDispatchIndirect(command,queue_.handle,4);
  }
  if(timingQueries_)vkCmdWriteTimestamp2(command,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,timingQueries_,slot*3+2);
  if (rayQueue_ && !reuse_) {
    dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
               VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
    const VkBufferCopy copy{queueOffset, 0, 64};
    vkCmdCopyBuffer(command, masks_.handle, rayCounts_.at(slot).handle, 1, &copy);
    dependency(command, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
               VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
    rayCountsValid_ |= 1u << slot;
  }
  dependency(command, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
             VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
}
void DiffuseVisibilityPass::submitted(const std::array<float,16>& camera,const GiVisibilityReuseEvaluation& evaluation) {
  if(reuse_){historyIndex_=1-historyIndex_;previousCamera_=camera;previousEvaluation_=evaluation;historyInitialized_=true;}
}
void DiffuseVisibilityPass::capture(VkCommandBuffer command,uint32_t slot) {
  if(!profileReuse_)return;
  dependency(command,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
             VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_READ_BIT);
  const VkBufferCopy copy{0,0,16};
  vkCmdCopyBuffer(command,history_[1-historyIndex_].handle,snapshots_.at(slot).handle,1,&copy);
  dependency(command,VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT,
             VK_PIPELINE_STAGE_2_HOST_BIT,VK_ACCESS_2_HOST_READ_BIT);
}
std::array<uint32_t,4> DiffuseVisibilityPass::statistics(uint32_t slot) const {
  std::array<uint32_t,4> result{};
  if(profileReuse_)std::memcpy(result.data(),snapshots_.at(slot).mapped,16);
  return result;
}
std::array<double,2> DiffuseVisibilityPass::timings(uint32_t slot) const {
  std::array<double,2> result{};
  if(!timingQueries_)return result;
  uint64_t times[3]{};
  check(vkGetQueryPoolResults(device_,timingQueries_,slot*3,3,sizeof(times),times,
                            sizeof(uint64_t),VK_QUERY_RESULT_64_BIT));
  for(unsigned i=0;i<2;++i)result[i]=double((times[i+1]-times[i])&timestampMask_)*timestampPeriod_/1e6;
  return result;
}
} // namespace ovr::detail
