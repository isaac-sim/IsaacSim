// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "area_visibility_cache.h"
#include "area_visibility_cache_comp.h"
#include "area_visibility_cache_packet_comp.h"
#include "area_visibility_demand_comp.h"
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>
#include <ovr/detail/area_shadows.h>
#include <stdexcept>
#include <vector>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Area visibility Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 source,
             VkAccessFlags2 read, VkPipelineStageFlags2 target,
             VkAccessFlags2 write) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = read;
  memory.dstStageMask = target;
  memory.dstAccessMask = write;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
} // namespace
struct AreaVisibilityCache::Impl {
  struct Buffer {
    VkDevice device{};
    VkBuffer handle{};
    VkDeviceMemory memory{};
    void *mapped{};
    VkDeviceSize size{};
    ~Buffer() {
      if (mapped)
        vkUnmapMemory(device, memory);
      if (handle)
        vkDestroyBuffer(device, handle, nullptr);
      if (memory)
        vkFreeMemory(device, memory, nullptr);
    }
  };
  struct Parameters {
    std::array<uint32_t, 4> config, scene, offsets, frame;
    std::array<float, 4> control;
  };
  static_assert(sizeof(Parameters) == 80);
  struct Slot {
    std::shared_ptr<Buffer> arena, parameters, snapshot;
    VkDescriptorSet descriptors{};
    bool recorded{}, captured{};
  };
  VkPhysicalDevice physical{};
  VkDevice device{};
  VkPipelineLayout layout{};
  VkPipelineLayout demandLayout{};
  VkPipeline demandPipeline{};
  std::array<VkPipeline, 7> pipelines{};
  VkQueryPool queries{};
  VkPhysicalDeviceProperties properties{};
  AreaVisibilityOptions options;
  std::shared_ptr<Buffer> arena;
  std::vector<Slot> slots;
  uint32_t objectCapacity{}, lightCapacity{}, sequence{1};
  uint64_t membership{};
  bool reset{true}, recorded{};
  Impl(VkPhysicalDevice physical, VkDevice device, VkPipelineLayout layout,
       AreaVisibilityOptions options)
      : physical(physical), device(device), layout(layout), options(options) {
    vkGetPhysicalDeviceProperties(physical, &properties);
  }
  ~Impl() {
    slots.clear();
    arena.reset();
    if (queries)
      vkDestroyQueryPool(device, queries, nullptr);
    for (auto pipeline : pipelines)
      if (pipeline)
        vkDestroyPipeline(device, pipeline, nullptr);
    if(demandPipeline)vkDestroyPipeline(device,demandPipeline,nullptr);
    if(demandLayout)vkDestroyPipelineLayout(device,demandLayout,nullptr);
  }
  std::shared_ptr<Buffer> allocate(VkDeviceSize bytes, VkBufferUsageFlags usage,
                                   bool host = false) {
    if (bytes > properties.limits.maxStorageBufferRange)
      throw std::invalid_argument(
          "Area visibility arena exceeds device storage range");
    auto b = std::make_shared<Buffer>();
    b->device = device;
    b->size = bytes;
    VkBufferCreateInfo create{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    create.size = bytes;
    create.usage = usage;
    check(vkCreateBuffer(device, &create, nullptr, &b->handle));
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(device, b->handle, &required);
    VkPhysicalDeviceMemoryProperties memory;
    vkGetPhysicalDeviceMemoryProperties(physical, &memory);
    VkMemoryPropertyFlags flags = host
                                      ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
                                      : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = 0;
    for (; type < memory.memoryTypeCount; ++type)
      if ((required.memoryTypeBits & (1u << type)) &&
          (memory.memoryTypes[type].propertyFlags & flags) == flags)
        break;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("Area visibility memory unavailable");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device, &allocation, nullptr, &b->memory));
    check(vkBindBufferMemory(device, b->handle, b->memory, 0));
    if (host)
      check(vkMapMemory(device, b->memory, 0, VK_WHOLE_SIZE, 0, &b->mapped));
    return b;
  }
  void descriptors(Slot &slot) {
    // Called only with a retired slot. Its old arena stays alive while any
    // other frame descriptor still references that generation.
    const VkDescriptorBufferInfo buffers[]{
        {slot.arena->handle, 0, slot.arena->size},
        {slot.parameters->handle, 0, sizeof(Parameters)}};
    VkWriteDescriptorSet writes[2]{};
    for (uint32_t i = 0; i < 2; ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = slot.descriptors;
      writes[i].dstBinding = 36 + i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = i ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER
                                   : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      writes[i].pBufferInfo = &buffers[i];
    }
    vkUpdateDescriptorSets(device, 2, writes, 0, nullptr);
  }
};
AreaVisibilityCache::AreaVisibilityCache(VkPhysicalDevice physical,
                                         VkDevice device,
                                         VkPipelineLayout layout,
                                         AreaVisibilityOptions options,
                                         uint32_t frameCount,
                                         std::span<const VkDescriptorSetLayout> layouts)
    : impl_(std::make_unique<Impl>(physical, device, layout, options)) {
  auto &p = *impl_;
  validateAreaShadows({AreaShadowMode::RetainedExperimental, options.entries,
                       options.samplesPerPatch, options.samplesPerUpdate,
                       options.freshConnectionsPerFrame, options.patchSize,
                       options.maxVisibilityUncertainty});
  if (!frameCount || frameCount > 3 ||
      (options.entries + 63u) / 64u >
          p.properties.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument(
        "Invalid retained area-visibility configuration");
  p.arena = p.allocate(144, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                                VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                                VK_BUFFER_USAGE_TRANSFER_DST_BIT);
  p.slots.resize(frameCount);
  if (options.profile) {
    VkQueryPoolCreateInfo create{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    create.queryType = VK_QUERY_TYPE_TIMESTAMP;
    create.queryCount = 9 * frameCount;
    check(vkCreateQueryPool(device, &create, nullptr, &p.queries));
  }
  for (auto &slot : p.slots) {
    slot.arena = p.arena;
    slot.parameters = p.allocate(sizeof(Impl::Parameters),
                                 VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
    std::memset(slot.parameters->mapped, 0, sizeof(Impl::Parameters));
    if (options.profile)
      slot.snapshot = p.allocate(144, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true);
  }
  VkShaderModuleCreateInfo moduleInfo{
      VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  moduleInfo.codeSize = sizeof(area_visibility_cache_comp_spv);
  moduleInfo.pCode = area_visibility_cache_comp_spv;
  VkShaderModule module;
  check(vkCreateShaderModule(device, &moduleInfo, nullptr, &module));
  VkPhysicalDeviceSubgroupProperties subgroup{
      VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SUBGROUP_PROPERTIES};
  VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
  properties.pNext = &subgroup;
  vkGetPhysicalDeviceProperties2(physical, &properties);
  const bool packet = options.packetTraversal &&
      (subgroup.supportedStages & VK_SHADER_STAGE_COMPUTE_BIT) &&
      (subgroup.supportedOperations & VK_SUBGROUP_FEATURE_VOTE_BIT);
  VkShaderModule packetModule = VK_NULL_HANDLE;
  if (packet) {
    moduleInfo.codeSize = sizeof(area_visibility_cache_packet_comp_spv);
    moduleInfo.pCode = area_visibility_cache_packet_comp_spv;
    VkResult created = vkCreateShaderModule(device, &moduleInfo, nullptr, &packetModule);
    if (created != VK_SUCCESS) {
      vkDestroyShaderModule(device, module, nullptr);
      check(created);
    }
  }
  VkComputePipelineCreateInfo create{
      VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  create.layout = layout;
  create.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  create.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  create.stage.module = module;
  create.stage.pName = "main";
  const VkSpecializationMapEntry entries[]{{511,0,4},{512,4,4},{513,8,4}};
  VkResult result = VK_SUCCESS;
  for (uint32_t operation = 0; operation < p.pipelines.size(); ++operation) {
    create.stage.module = operation == 5 && packet ? packetModule : module;
    const std::array<uint32_t, 3> flags{uint32_t(options.profile),operation,uint32_t(options.currentDemand)};
    const VkSpecializationInfo specialization{3, entries, sizeof(flags),
                                              flags.data()};
    create.stage.pSpecializationInfo = &specialization;
    result = vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &create,
                                      nullptr, &p.pipelines[operation]);
    if (result != VK_SUCCESS)
      break;
  }
  vkDestroyShaderModule(device, module, nullptr);
  if (packetModule)
    vkDestroyShaderModule(device, packetModule, nullptr);
  check(result);
  if(options.currentDemand) {
    if(layouts.size()<5)throw std::invalid_argument("Current area demand requires surface layouts");
    const VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT,0,80};
    VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount=5;layoutInfo.pSetLayouts=layouts.data();
    layoutInfo.pushConstantRangeCount=1;layoutInfo.pPushConstantRanges=&push;
    check(vkCreatePipelineLayout(device,&layoutInfo,nullptr,&p.demandLayout));
    moduleInfo.codeSize=sizeof(area_visibility_demand_comp_spv);moduleInfo.pCode=area_visibility_demand_comp_spv;
    check(vkCreateShaderModule(device,&moduleInfo,nullptr,&module));
    const uint32_t flags[]{uint32_t(options.profile),uint32_t(options.currentDemand)};
    const VkSpecializationMapEntry demandEntries[]{{511,0,4},{513,4,4}};
    const VkSpecializationInfo specialization{2,demandEntries,sizeof(flags),flags};
    create.layout=p.demandLayout;create.stage.module=module;create.stage.pSpecializationInfo=&specialization;
    result=vkCreateComputePipelines(device,VK_NULL_HANDLE,1,&create,nullptr,&p.demandPipeline);
    vkDestroyShaderModule(device,module,nullptr);check(result);
  }
}
AreaVisibilityCache::~AreaVisibilityCache() = default;
void AreaVisibilityCache::bind(uint32_t ordinal, VkDescriptorSet lighting) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  slot.descriptors = lighting;
  p.descriptors(slot);
}
void AreaVisibilityCache::invalidate() { impl_->reset = true; }
void AreaVisibilityCache::prepare(uint32_t ordinal, uint32_t objects,
                                  uint32_t instances, uint32_t lights,
                                  uint64_t membership, uint32_t updateBudget,
                                  float visibilityUncertainty) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  if (objects > 1u << 24 || lights > 32768u)
    throw std::invalid_argument(
        "Retained area scene exceeds record addressing");
  if ((std::max(objects, lights) + 63u) / 64u >
      p.properties.limits.maxComputeWorkGroupCount[0])
    throw std::invalid_argument(
        "Retained area snapshot exceeds device dispatch limits");
  const uint32_t budget =
      updateBudget ? updateBudget : p.options.freshConnectionsPerFrame;
  if (!std::isfinite(visibilityUncertainty) || visibilityUncertainty > .25f ||
      (visibilityUncertainty < 0 && visibilityUncertainty != -1))
    throw std::invalid_argument("Invalid area visibility uncertainty");
  const float tolerance = visibilityUncertainty < 0
                              ? p.options.maxVisibilityUncertainty
                              : visibilityUncertainty;
  if (budget > uint64_t(p.options.entries) * p.options.samplesPerPatch)
    throw std::invalid_argument(
        "Retained area update budget exceeds cache capacity");
  const uint32_t objectCapacity = std::bit_ceil(std::max(1u, objects)),
                 lightCapacity = std::bit_ceil(std::max(1u, lights));
  if (objectCapacity > p.objectCapacity || lightCapacity > p.lightCapacity) {
    const uint32_t nextObjects = std::max(objectCapacity, p.objectCapacity),
                   nextLights = std::max(lightCapacity, p.lightCapacity);
    const uint64_t words =
        36ull +
        uint64_t(p.options.entries) *
            (29ull + 2ull * ((p.options.samplesPerPatch + 31u) / 32u)) +
        uint64_t(nextObjects + nextLights) * 32ull + 128ull * 16ull;
    if (words > UINT32_MAX)
      throw std::invalid_argument("Retained area arena address overflow");
    auto next = p.allocate(words * 4, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
                                          VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
                                          VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                                          VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    p.arena = std::move(next);
    p.objectCapacity = nextObjects;
    p.lightCapacity = nextLights;
    p.reset = true;
  }
  if (p.membership != membership) {
    p.reset = true;
    p.membership = membership;
  }
  if (slot.arena != p.arena) {
    slot.arena = p.arena;
    p.descriptors(slot);
  }
  const uint32_t objectOffset =
                     36 +
                     p.options.entries *
                         (24 + 2 * ((p.options.samplesPerPatch + 31u) / 32u)),
                 lightOffset = objectOffset + p.objectCapacity * 32,
                 changes = lightOffset + p.lightCapacity * 32,
                 queue = changes + 128 * 16;
  Impl::Parameters parameters{{p.options.entries, budget,
                               p.options.samplesPerUpdate,
                               p.options.samplesPerPatch},
                              {objects, instances, lights, uint32_t(p.reset)},
                              {objectOffset, lightOffset, changes, queue},
                              {p.sequence, 128, 0,
                               p.properties.limits.maxComputeWorkGroupCount[0]},
                              {p.options.patchSize, tolerance, float(p.options.currentDemand), 0}};
  std::memcpy(slot.parameters->mapped, &parameters, sizeof(parameters));
  slot.recorded = slot.captured = false;
  p.recorded = false;
}
void AreaVisibilityCache::record(VkCommandBuffer cmd, uint32_t ordinal,
                                 std::span<const VkDescriptorSet> sets,
                                 const AreaVisibilitySurface &surface) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  if (sets.size() != 3 || slot.arena != p.arena)
    throw std::invalid_argument("Invalid retained-area recording state");
  const auto &params =
      *static_cast<const Impl::Parameters *>(slot.parameters->mapped);
  barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT,
          VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
  vkCmdFillBuffer(cmd, p.arena->handle, 0, p.reset ? p.arena->size : 64, 0);
  if (!p.reset) {
    vkCmdFillBuffer(cmd, p.arena->handle, 16 * 4, 2 * 4,
                    0); // tickets and spare
    vkCmdFillBuffer(cmd, p.arena->handle, (18 + (p.sequence & 1u)) * 4, 4, 0);
    vkCmdFillBuffer(cmd, p.arena->handle, 20 * 4, 12 * 4, 0);
    vkCmdFillBuffer(cmd, p.arena->handle, 32 * 4, 4 * 4, 0);
  }
  barrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_MEMORY_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 0, 2,
                          sets.data(), 0, nullptr);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.layout, 3, 1,
                          &sets[2], 0, nullptr);
  if (p.queries) {
    vkCmdResetQueryPool(cmd, p.queries, ordinal * 9, 9);
    vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, p.queries,
                         ordinal * 9);
  }
  for (uint32_t operation = 0; operation < 6; ++operation) {
    if(operation==4) {
      if(p.queries)vkCmdWriteTimestamp2(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,p.queries,ordinal*9+7);
      if(p.options.currentDemand) {
        barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT);
        vkCmdFillBuffer(cmd,p.arena->handle,0,4,0);
        barrier(cmd,VK_PIPELINE_STAGE_2_TRANSFER_BIT,VK_ACCESS_2_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        const VkDescriptorSet demandSets[]{sets[0],surface.descriptors};
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandLayout,0,1,demandSets,0,nullptr);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandLayout,4,1,demandSets+1,0,nullptr);
        vkCmdPushConstants(cmd,p.demandLayout,VK_SHADER_STAGE_COMPUTE_BIT,0,64,surface.camera.data());
        const uint32_t geometry[]{0,surface.vertexCount,uint32_t(surface.splitVertices),0};
        vkCmdPushConstants(cmd,p.demandLayout,VK_SHADER_STAGE_COMPUTE_BIT,64,sizeof(geometry),geometry);
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandPipeline);
        vkCmdDispatch(cmd,(surface.width+7)/8,(surface.height+7)/8,1);
        barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
        // The distinct push ranges make layouts incompatible; restore all
        // descriptors needed by the ordinary validation/sampling pipelines.
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.layout,0,2,sets.data(),0,nullptr);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.layout,3,1,&sets[2],0,nullptr);
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.pipelines[6]);
        vkCmdDispatch(cmd,1,1,1);
        barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandLayout,0,1,demandSets,0,nullptr);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandLayout,4,1,demandSets+1,0,nullptr);
        const uint32_t retry=1;
        vkCmdPushConstants(cmd,p.demandLayout,VK_SHADER_STAGE_COMPUTE_BIT,76,4,&retry);
        vkCmdBindPipeline(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.demandPipeline);
        vkCmdDispatchIndirect(cmd,p.arena->handle,4);
        barrier(cmd,VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT|VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT|VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT|VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.layout,0,2,sets.data(),0,nullptr);
        vkCmdBindDescriptorSets(cmd,VK_PIPELINE_BIND_POINT_COMPUTE,p.layout,3,1,&sets[2],0,nullptr);
      }
      if(p.queries)vkCmdWriteTimestamp2(cmd,VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,p.queries,ordinal*9+8);
    }
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                      p.pipelines[operation]);
    if (operation == 1)
      vkCmdDispatchIndirect(cmd, p.arena->handle, 20 * 4);
    else if (operation == 3 || operation == 5)
      vkCmdDispatchIndirect(cmd, p.arena->handle, 4);
    else
      vkCmdDispatch(
          cmd,
          operation == 0
              ? std::max(1u,
                         (std::max(params.scene[0], params.scene[2]) + 63) / 64)
              : 1,
          1, 1);
    barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT,
            VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
    if (p.queries)
      vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, p.queries,
                           ordinal * 9 + operation + 1);
  }
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
              VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
  slot.recorded = p.recorded = true;
}
void AreaVisibilityCache::capture(VkCommandBuffer cmd, uint32_t ordinal) {
  auto &p = *impl_;
  auto &slot = p.slots.at(ordinal);
  if (!p.options.profile || !slot.recorded)
    return;
  barrier(cmd,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
          VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
  const VkBufferCopy copy{0, 0, 144};
  vkCmdCopyBuffer(cmd, slot.arena->handle, slot.snapshot->handle, 1, &copy);
  slot.captured = true;
  barrier(cmd, VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
  // The next frame's fill and maintenance also publish an explicit dependency.
}
void AreaVisibilityCache::submitted() {
  auto &p = *impl_;
  if (p.recorded) {
    p.reset = false;
    if (++p.sequence == 0) {
      p.sequence = 1;
      p.reset = true;
    }
  }
}
std::array<uint32_t, 16>
AreaVisibilityCache::statistics(uint32_t ordinal) const {
  const auto &p = *impl_;
  const auto &slot = p.slots.at(ordinal);
  std::array<uint32_t, 16> result{};
  if (!slot.captured)
    return result;
  if (!p.options.profile)
    throw std::logic_error("Area visibility profiling disabled");
  std::memcpy(result.data(), slot.snapshot->mapped, 64);
  return result;
}
std::array<uint32_t, 5>
AreaVisibilityCache::connectionStatistics(uint32_t ordinal) const {
  const auto &p = *impl_;
  const auto &slot = p.slots.at(ordinal);
  std::array<uint32_t, 5> result{};
  if (!slot.captured)
    return result;
  if (!p.options.profile)
    throw std::logic_error("Area visibility profiling disabled");
  std::memcpy(result.data(),
              static_cast<const uint32_t *>(slot.snapshot->mapped) + 23,
              sizeof(result));
  return result;
}
std::array<uint32_t, 6>
AreaVisibilityCache::revalidationStatistics(uint32_t ordinal) const {
  const auto &p = *impl_;
  const auto &slot = p.slots.at(ordinal);
  std::array<uint32_t, 6> result{};
  if (!slot.captured)
    return result;
  if (!p.options.profile)
    throw std::logic_error("Area visibility profiling disabled");
  const auto *snapshot = static_cast<const uint32_t *>(slot.snapshot->mapped);
  std::copy_n(snapshot + 28, 4, result.begin());
  result[4] = snapshot[17];
  result[5] = snapshot[32];
  return result;
}
std::array<uint32_t,3> AreaVisibilityCache::demandStatistics(uint32_t ordinal) const {
  const auto &slot=impl_->slots.at(ordinal);std::array<uint32_t,3> result{};
  if(slot.captured)std::copy_n(static_cast<const uint32_t*>(slot.snapshot->mapped)+33,3,result.begin());
  return result;
}
std::array<uint64_t, 9>
AreaVisibilityCache::stageTimestamps(uint32_t ordinal) const {
  const auto &p = *impl_;
  const auto &slot = p.slots.at(ordinal);
  if (!p.options.profile)
    throw std::logic_error("Area visibility profiling disabled");
  std::array<uint64_t, 9> result{};
  if (slot.captured)
    check(vkGetQueryPoolResults(p.device, p.queries, ordinal * 9, 9,
                                sizeof(result), result.data(), sizeof(uint64_t),
                                VK_QUERY_RESULT_64_BIT));
  return result;
}
} // namespace ovr::detail
