// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "software_scene.h"

#include "geometry/software_scene_records.h"
#include "software_scene_build_comp.h"
#include <algorithm>
#include <bit>
#include <compare>
#include <cstring>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <vector>
#include <string>

namespace ovr::detail {
namespace {
void check(VkResult result) {
  if (result != VK_SUCCESS)
    throw std::runtime_error("Software scene Vulkan error " +
                             std::to_string(result));
}
void barrier(VkCommandBuffer cmd, VkPipelineStageFlags2 source,
             VkAccessFlags2 sourceAccess, VkPipelineStageFlags2 destination,
             VkAccessFlags2 destinationAccess) {
  VkMemoryBarrier2 memory{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
  memory.srcStageMask = source;
  memory.srcAccessMask = sourceAccess;
  memory.dstStageMask = destination;
  memory.dstAccessMask = destinationAccess;
  VkDependencyInfo dependency{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
  dependency.memoryBarrierCount = 1;
  dependency.pMemoryBarriers = &memory;
  vkCmdPipelineBarrier2(cmd, &dependency);
}
static_assert(sizeof(Instance) == 208);
} // namespace

struct SoftwareScene::Impl {
  VkDevice device{};
  VkPhysicalDeviceMemoryProperties memory{};
  VkPhysicalDeviceLimits limits{};
  VkDescriptorSetLayout layout{};
  VkDescriptorPool pool{};
  VkPipelineLayout pipelineLayout{};
  VkPipeline pipeline{};
  struct Buffer {
    VkDevice device{};
    VkBuffer handle{};
    VkDeviceMemory memory{};
    VkDeviceSize size{};
    void *mapped{};
    ~Buffer() {
      if (mapped)
        vkUnmapMemory(device, memory);
      if (handle)
        vkDestroyBuffer(device, handle, nullptr);
      if (memory)
        vkFreeMemory(device, memory, nullptr);
    }
  };
  // A geometry layout (detail::SoftwareSceneRecords) and its GPU arena.
  struct Geometry {
    std::shared_ptr<const SoftwareGeometry> layout;
    std::unique_ptr<Buffer> upload, arena;
    bool submitted{};
    // The arena holds the previous upload's hierarchies over the same layout: refit them, no sort.
    bool refit{};
  };
  struct Slot {
    VkDescriptorSet descriptors{};
    std::shared_ptr<Geometry> geometry;
    std::unique_ptr<Buffer> upload, arena;
    std::vector<SoftwareObject> objects;
    uint32_t leaves{};
    bool submitted{};
  };
  std::unique_ptr<Buffer> empty;
  std::shared_ptr<Geometry> geometry;
  // The last geometry, kept across a re-upload (reset) for a refit unless OVR_RAY_REFIT=0.
  std::shared_ptr<Geometry> retained;
  const bool refit = [] {
    const char *value = std::getenv("OVR_RAY_REFIT");
    return !value || std::strcmp(value, "0") != 0;
  }();
  std::vector<Slot> slots;
  SoftwareSceneRecords records;
  void emptyDescriptors(Slot &slot) {
    const VkDescriptorBufferInfo info{empty->handle, 0, empty->size};
    std::array<VkWriteDescriptorSet, 5> writes{};
    for (uint32_t i = 0; i < writes.size(); ++i) {
      writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
      writes[i].dstSet = slot.descriptors;
      writes[i].dstBinding = i;
      writes[i].descriptorCount = 1;
      writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
      writes[i].pBufferInfo = &info;
    }
    vkUpdateDescriptorSets(device, uint32_t(writes.size()), writes.data(), 0,
                           nullptr);
  }

  ~Impl() {
    slots.clear();
    geometry.reset();
    if (pipeline)
      vkDestroyPipeline(device, pipeline, nullptr);
    if (pipelineLayout)
      vkDestroyPipelineLayout(device, pipelineLayout, nullptr);
    if (pool)
      vkDestroyDescriptorPool(device, pool, nullptr);
    if (layout)
      vkDestroyDescriptorSetLayout(device, layout, nullptr);
  }
  std::unique_ptr<Buffer> buffer(uint64_t bytes, bool host,
                                 VkBufferUsageFlags extra = 0) {
    if (bytes > limits.maxStorageBufferRange)
      throw std::runtime_error("Software scene exceeds device storage range");
    auto result = std::make_unique<Buffer>();
    result->device = device;
    result->size = std::max<uint64_t>(bytes, 16);
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = result->size;
    info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | extra;
    check(vkCreateBuffer(device, &info, nullptr, &result->handle));
    VkMemoryRequirements required;
    vkGetBufferMemoryRequirements(device, result->handle, &required);
    const VkMemoryPropertyFlags properties =
        host ? VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                   VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
             : VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    uint32_t type = 0;
    while (
        type < memory.memoryTypeCount &&
        (!(required.memoryTypeBits & (1u << type)) ||
         (memory.memoryTypes[type].propertyFlags & properties) != properties))
      ++type;
    if (type == memory.memoryTypeCount)
      throw std::runtime_error("Software scene memory type unavailable");
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = required.size;
    allocation.memoryTypeIndex = type;
    check(vkAllocateMemory(device, &allocation, nullptr, &result->memory));
    check(vkBindBufferMemory(device, result->handle, result->memory, 0));
    if (host)
      check(vkMapMemory(device, result->memory, 0, VK_WHOLE_SIZE, 0,
                        &result->mapped));
    return result;
  }
  std::shared_ptr<Geometry> prepareGeometry(std::shared_ptr<const SoftwareGeometry> layout) {
    if (geometry && geometry->layout == layout) return geometry;
    auto next = std::make_shared<Geometry>();
    next->layout = layout;
    // A re-upload of the same layout (new vertex data): take over the previous arena and refit it.
    // The caller waited for the device before reset(), so nothing still reads it.
    if (retained && retained->submitted && retained->arena &&
        retained->layout->ranges == layout->ranges && retained->layout->ids == layout->ids &&
        retained->layout->metadata == layout->metadata &&
        retained->layout->count == layout->count && retained->layout->maximum == layout->maximum) {
      next->arena = std::move(retained->arena);
      next->upload = std::move(retained->upload);
      next->refit = true;
      retained.reset();
      geometry = next;
      return next;
    }
    retained.reset();
    next->upload = buffer(layout->metadata.size() * 4ull, true, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
    std::memcpy(next->upload->mapped, layout->metadata.data(), layout->metadata.size() * 4);
    next->arena = buffer(layout->arenaBytes, false, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    geometry = next;
    return next;
  }
  void dispatch(VkCommandBuffer cmd, SoftwareBuild job) {
    if (!job.count)
      return;
    const uint32_t groups = (job.count + 63ull) / 64;
    const uint32_t x = std::min(groups, limits.maxComputeWorkGroupCount[0]);
    const uint32_t y = (groups + uint64_t(x) - 1) / x;
    if (y > limits.maxComputeWorkGroupCount[1])
      throw std::runtime_error(
          "Software scene exceeds compute dispatch limits");
    vkCmdPushConstants(cmd, pipelineLayout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(job), &job);
    vkCmdDispatch(cmd, x, y, 1);
    barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_WRITE_BIT,
            VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
            VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  }
  void run(VkCommandBuffer cmd, const std::vector<SoftwareBuild> &jobs) {
    for (const auto &job : jobs) dispatch(cmd, job);
  }
};

SoftwareScene::SoftwareScene(VkPhysicalDevice physical, VkDevice device,
                             uint32_t frames, bool includeOpacityTextures,
                             bool trackMembership,
                             VkPipelineCache pipelineCache)
    : impl(std::make_unique<Impl>()) {
  auto &p = *impl;
  p.records = SoftwareSceneRecords(trackMembership);
  p.device = device;
  vkGetPhysicalDeviceMemoryProperties(physical, &p.memory);
  VkPhysicalDeviceProperties properties;
  vkGetPhysicalDeviceProperties(physical, &properties);
  p.limits = properties.limits;
  if (p.limits.maxPerStageDescriptorStorageBuffers < 5 ||
      p.limits.maxDescriptorSetStorageBuffers < 5)
    throw std::runtime_error(
        "Software visibility requires five storage-buffer bindings");
  p.empty = p.buffer(256, true);
  std::memset(p.empty->mapped, 0, p.empty->size);
  std::array<VkDescriptorSetLayoutBinding, 5> bindings{};
  for (uint32_t i = 0; i < bindings.size(); ++i)
    bindings[i] = {i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                   VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                   nullptr};
  VkDescriptorSetLayoutCreateInfo layout{
      VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
  layout.bindingCount = bindings.size();
  layout.pBindings = bindings.data();
  check(vkCreateDescriptorSetLayout(device, &layout, nullptr, &p.layout));
  VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, frames * 5};
  VkDescriptorPoolCreateInfo pool{
      VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
  pool.maxSets = frames;
  pool.poolSizeCount = 1;
  pool.pPoolSizes = &size;
  check(vkCreateDescriptorPool(device, &pool, nullptr, &p.pool));
  p.slots.resize(frames);
  for (auto &slot : p.slots) {
    VkDescriptorSetAllocateInfo allocate{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocate.descriptorPool = p.pool;
    allocate.descriptorSetCount = 1;
    allocate.pSetLayouts = &p.layout;
    check(vkAllocateDescriptorSets(device, &allocate, &slot.descriptors));
    p.emptyDescriptors(slot);
  }
  VkPushConstantRange push{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(SoftwareBuild)};
  VkPipelineLayoutCreateInfo pipelineLayout{
      VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
  pipelineLayout.setLayoutCount = 1;
  pipelineLayout.pSetLayouts = &p.layout;
  pipelineLayout.pushConstantRangeCount = 1;
  pipelineLayout.pPushConstantRanges = &push;
  check(vkCreatePipelineLayout(device, &pipelineLayout, nullptr,
                               &p.pipelineLayout));
  VkShaderModuleCreateInfo moduleInfo{
      VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
  moduleInfo.codeSize = sizeof(software_scene_build_comp_spv);
  moduleInfo.pCode = software_scene_build_comp_spv;
  VkShaderModule module{};
  check(vkCreateShaderModule(device, &moduleInfo, nullptr, &module));
  VkComputePipelineCreateInfo pipeline{
      VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
  pipeline.layout = p.pipelineLayout;
  pipeline.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
  pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  pipeline.stage.module = module;
  pipeline.stage.pName = "main";
  const VkBool32 coverageTextures = includeOpacityTextures;
  const VkSpecializationMapEntry coverageEntry{52, 0, sizeof(coverageTextures)};
  const VkSpecializationInfo coverageSpecialization{
      1, &coverageEntry, sizeof(coverageTextures), &coverageTextures};
  pipeline.stage.pSpecializationInfo = &coverageSpecialization;
  const auto result = vkCreateComputePipelines(device, pipelineCache, 1,
                                               &pipeline, nullptr, &p.pipeline);
  vkDestroyShaderModule(device, module, nullptr);
  check(result);
}
SoftwareScene::~SoftwareScene() = default;
VkDescriptorSetLayout SoftwareScene::layout() const { return impl->layout; }
VkDescriptorSet SoftwareScene::descriptors(uint32_t slot) const {
  return impl->slots.at(slot).descriptors;
}
uint32_t SoftwareScene::objectCount(uint32_t slot) const {
  return uint32_t(impl->slots.at(slot).objects.size());
}
uint64_t SoftwareScene::membershipGeneration() const {
  return impl->records.membershipGeneration();
}
void SoftwareScene::reset() {
  for (auto &slot : impl->slots) {
    impl->emptyDescriptors(slot);
    slot.geometry.reset();
    slot.objects.clear();
    slot.submitted = false;
  }
  if (impl->refit && impl->geometry) impl->retained = impl->geometry;
  impl->geometry.reset();
  impl->records.reset();
}
void SoftwareScene::prepare(uint32_t ordinal, VkBuffer vertices,
                            VkBuffer indices, VkBuffer inputInstances,
                            uint32_t vertexCount, uint32_t indexCount,
                            bool split, std::span<const Draw> draws,
                            uint32_t instanceCount,
                            const std::array<float, 4> &origin,
                            std::span<const uint32_t> commonKinds,
                            std::span<const uint8_t> materialBlending) {
  auto &p = *impl;
  auto &slot = p.slots.at(ordinal);
  const SoftwareGeometryKey key{uint64_t(vertices), uint64_t(indices), vertexCount, indexCount,
                                split};
  auto layout = p.records.prepare(key, draws, instanceCount, commonKinds, materialBlending);
  const auto previous = slot.geometry;
  slot.geometry = p.prepareGeometry(std::move(layout));
  if (previous != slot.geometry || slot.objects != p.records.objects()) slot.submitted = false;
  slot.objects = p.records.objects();
  const auto scene = softwareSceneLayout(uint32_t(slot.objects.size()), instanceCount, origin);
  slot.leaves = scene.leaves;
  if (!slot.arena || slot.arena->size < scene.arenaBytes) {
    slot.arena = p.buffer(scene.arenaBytes, false, VK_BUFFER_USAGE_TRANSFER_DST_BIT);
    slot.submitted = false;
  }
  if (!slot.upload || slot.upload->size < scene.uploadBytes)
    slot.upload = p.buffer(scene.uploadBytes, true, VK_BUFFER_USAGE_TRANSFER_SRC_BIT);
  std::memcpy(slot.upload->mapped, scene.header.data(), sizeof(scene.header));
  if (!slot.submitted && !slot.objects.empty())
    std::memcpy(static_cast<char *>(slot.upload->mapped) + sizeof(scene.header),
                slot.objects.data(), slot.objects.size() * sizeof(SoftwareObject));
  VkDescriptorBufferInfo buffers[]{
      {slot.geometry->arena->handle, 0, slot.geometry->arena->size},
      {slot.arena->handle, 0, slot.arena->size},
      {vertices ? vertices : p.empty->handle, 0,
       vertices ? uint64_t(std::max(1u, vertexCount)) * sizeof(Vertex) : 256},
      {indices ? indices : p.empty->handle, 0,
       indices ? uint64_t(std::max(1u, indexCount)) * 4 : 256},
      {inputInstances ? inputInstances : p.empty->handle, 0,
       inputInstances ? uint64_t(std::max(1u, instanceCount)) * sizeof(Instance)
                      : 256}};
  std::array<VkWriteDescriptorSet, 5> writes{};
  for (uint32_t i = 0; i < writes.size(); ++i) {
    if (buffers[i].range > p.limits.maxStorageBufferRange)
      throw std::runtime_error(
          "Software visibility input exceeds device storage range");
    writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    writes[i].dstSet = slot.descriptors;
    writes[i].dstBinding = i;
    writes[i].descriptorCount = 1;
    writes[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[i].pBufferInfo = &buffers[i];
  }
  vkUpdateDescriptorSets(p.device, writes.size(), writes.data(), 0, nullptr);
}
void SoftwareScene::record(VkCommandBuffer cmd, uint32_t ordinal) {
  auto &p = *impl;
  auto &slot = p.slots.at(ordinal);
  barrier(cmd,
          VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_2_HOST_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT |
              VK_ACCESS_2_HOST_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COPY_BIT,
          VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_TRANSFER_READ_BIT);
  if (!slot.geometry->submitted && !slot.geometry->refit) {
    VkBufferCopy copy{0, 0, slot.geometry->upload->size};
    vkCmdCopyBuffer(cmd, slot.geometry->upload->handle,
                    slot.geometry->arena->handle, 1, &copy);
  }
  std::array<VkBufferCopy, 2> copies{
      {{0, 0, 64},
       {64, (16ull + (uint64_t(slot.leaves) * 2 - 1) * 8 + slot.objects.size() * 16) * 4,
        slot.objects.size() * sizeof(SoftwareObject)}}};
  const uint32_t copyCount = !slot.submitted && !slot.objects.empty() ? 2 : 1;
  vkCmdCopyBuffer(cmd, slot.upload->handle, slot.arena->handle, copyCount,
                  copies.data());
  barrier(cmd,
          VK_PIPELINE_STAGE_2_COPY_BIT | VK_PIPELINE_STAGE_2_HOST_BIT |
              VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
          VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_HOST_WRITE_BIT |
              VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT | VK_ACCESS_2_SHADER_WRITE_BIT);
  vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.pipeline);
  vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, p.pipelineLayout,
                          0, 1, &slot.descriptors, 0, nullptr);
  std::vector<SoftwareBuild> jobs;
  if (!slot.geometry->submitted && slot.geometry->layout->count) {
    if (slot.geometry->refit)
      softwareRefitGeometry(jobs, slot.geometry->layout->count, slot.geometry->layout->maximum);
    else
      softwareConstruct(jobs, 0, slot.geometry->layout->count, slot.geometry->layout->maximum);
  }
  if (!slot.submitted)
    softwareConstruct(jobs, 1, slot.leaves, slot.leaves);
  else
    softwareRefit(jobs, slot.leaves);
  p.run(cmd, jobs);
  barrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
          VK_ACCESS_2_SHADER_WRITE_BIT,
          VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT |
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
          VK_ACCESS_2_SHADER_READ_BIT);
}
void SoftwareScene::submitted(uint32_t ordinal) {
  auto &slot = impl->slots.at(ordinal);
  slot.geometry->submitted = true;
  slot.submitted = true;
}
} // namespace ovr::detail
